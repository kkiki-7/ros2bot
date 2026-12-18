#
# Copyright (C) 2025 合肥幻刃科技有限责任公司 (Hefei Huanren Technology Co., Ltd.)
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.
#
# Project: 鱼香ROS机器人 (Yuxiang ROS Robot)
# Website: fishros.org.cn | fishros.com

import math
import struct

import numpy as np
from sensor_msgs.msg import LaserScan

from ydlidar.x2k_stream import X2KStreamFramer
from .base import BaseLidarParser


class _PointBuffer(list):
    """X2K 点缓冲：每个包存一个 (FirstSampleAngle, IntervalSampleAngle, 距离原始字节) 片段，
    并累计点数。一圈结束时再整圈向量化计算角度（小包上逐包调用 numpy 反而更慢）。"""

    def __init__(self):
        super().__init__()
        self.points = 0

    def append(self, fragment):
        super().append(fragment)
        self.points += len(fragment[2]) // 2

    def clear(self):
        super().clear()
        self.points = 0


_X2K_CORRECT_LUT = None


def _x2k_correct_lut():
    """distance_raw(0~65535) -> correctAngle(1/64度，int)。

    逐项用旧版的 math.atan 与 int() 向零截断公式生成，保证与逐点算法逐位一致
    （numpy 的 arctan 可能与 libm 差 1 ulp，截断边界上会出错）。"""
    global _X2K_CORRECT_LUT
    if _X2K_CORRECT_LUT is None:
        lut = np.zeros(65536, dtype=np.int32)
        k = 180.0 / math.pi
        for raw in range(1, 65536):
            dist_mm = raw / 4.0
            offset = (21.8 * (155.3 - dist_mm)) / 155.3
            lut[raw] = int(math.atan(offset / dist_mm) * k * 64)
        _X2K_CORRECT_LUT = lut
    return _X2K_CORRECT_LUT


class LidarX2KParser(BaseLidarParser):
    GRID_POINTS = 720      # 固定输出 720 格（0.5 度）
    MIN_SCAN_POINTS = 50   # 一圈少于此点数不发布
    NOMINAL_PERIOD = 0.086  # 标称周期先验（秒），尚无实测 T 时用于 scan_time
    PERIOD_MIN = 0.05       # 建立周期时接受的 dt 范围（秒）
    PERIOD_MAX = 0.5
    REINIT_STREAK = 5       # 连续这么多次 dt 超窗，认为转速真的变了

    def __init__(self):
        super().__init__()
        self.scan_data_buffer = _PointBuffer()
        self.packet_time_ns = None  # 本批数据到达时刻（ns），由节点在喂帧前设置
        self.stamp_latency = 0.02   # 到达延迟补偿（秒），节点参数 stamp_latency
        self.period = None          # 估计的一圈周期 T（秒）
        self._last_hdr = None       # 上一个起始包到达时刻（秒）
        self._end_est = None        # 平滑后的上一圈结束时刻（秒）
        self._synced = False        # 是否已见到第一个起始包（之前的残缺圈丢弃）
        self._out_streak = 0        # 连续 dt 超窗次数
        self._first_dt = None       # 初始周期候选（需两次一致才采纳）
        self._last_stamp_ns = None  # 上一帧时间戳（ns），保证严格递增

    def put_raw_frame(self, frame, trusted=False):
        """trusted=True 表示该包已由 X2KStreamFramer 校验过，不再重复校验。"""
        if not self._has_complete_samples(frame):
            return
        if not trusted and not X2KStreamFramer.valid_packet(frame):
            return
        if self.check_is_header_frame(frame):
            # 起始包到达 = 上一圈刚结束，先更新周期/结束时刻估计，再输出上一圈
            publish = self._synced  # 第一个起始包之前的残缺圈一律丢弃
            if self.packet_time_ns is not None:
                publish = self._observe_rev_end(self.packet_time_ns / 1e9) and publish
            if publish:
                self.frame_data_to_scan()
            self.scan_data_buffer.clear()
            self._synced = True
        self.add_frame_data(frame, trusted=True)

    def reset_timing(self):
        """连接重置后清除周期、锁相与同步状态。"""
        self.period = None
        self._last_hdr = None
        self._end_est = None
        self._synced = False
        self._out_streak = 0
        self._first_dt = None

    def _smooth_end(self, arrival):
        """圈结束时刻小锁相环：网络抖动只会让到达变晚，故不超过 arrival；
        同时不得早于上一圈结束 + T/2，保证同批多个起始包时时间戳仍前进。"""
        period = self.period
        pred = self._end_est + period
        if abs(arrival - pred) > 0.3:
            return arrival
        end = min(arrival, 0.8 * pred + 0.2 * arrival)
        # 2026-12-10 QA-S2：下限也必须封顶到 arrival——一圈不可能在它的起始包到达之后才结束，
        # 否则首个 dt 被污染时 _end_est 每圈多走 0.5T，时间戳会持续超前真实时间。
        return min(arrival, max(end, self._end_est + 0.5 * period))

    def _observe_rev_end(self, arrival):
        """用起始包到达时刻（秒）更新周期 T 与圈结束时刻。
        返回 False 表示刚结束的这一圈不可信（缓冲里混了两圈或周期未知），不应发布。"""
        last, self._last_hdr = self._last_hdr, arrival
        if last is None:
            self._end_est = arrival
            return True
        dt = arrival - last
        sane = self.PERIOD_MIN <= dt <= self.PERIOD_MAX
        if self.period is None:
            # 初始 T 需要连续两个相差 30% 以内的合理 dt 才采纳（2026-12-10 QA-S2：
            # 单个 dt 可能被启动停顿污染）；采纳前的圈不发布。
            self._end_est = arrival
            cand, self._first_dt = self._first_dt, (dt if sane else None)
            if sane and cand is not None and 0.7 <= dt / cand <= 1.3:
                self.period = 0.5 * (cand + dt)
                self._first_dt = None
                return True
            return False
        ratio = dt / self.period
        if 0.7 <= ratio <= 1.3:
            self._out_streak = 0
            end = self._smooth_end(arrival)
            self.period = 0.9 * self.period + 0.1 * dt
            self._end_est = end
            return True
        self._out_streak += 1
        if self._out_streak >= self.REINIT_STREAK and sane:
            # 连续超窗：转速真的变了，用最新 dt 重新初始化
            self._out_streak = 0
            self.period = dt
            self._end_est = arrival
            return True
        if 1.7 <= ratio <= 2.3:
            # 丢了一个起始包：这一圈混了两圈数据，不发布
            self._end_est = arrival
            return False
        # 其他超窗值（含同批重复起始包 dt≈0）：不更新周期
        self._end_est = self._smooth_end(arrival)
        return True

    def add_frame_data(self, frame, trusted=False):
        """解析单包点云并写入缓冲（numpy 整包向量化，与旧版逐点算法逐位一致）。

        前置条件：trusted=True 仅用于已由 put_raw_frame 或 X2KStreamFramer 校验过的完整帧。
        """
        if not trusted and (not self._has_complete_samples(frame) or not X2KStreamFramer.valid_packet(frame)):
            return
        if self.scan_data_buffer.points + frame[3] > 4096:
            # Missing revolution marker: discard the partial scan, not memory.
            self.scan_data_buffer.clear()
        lsn = frame[3]
        if frame[2] & 0x01 == 0x00:
            pass  # 普通点云包
        elif frame[2] & 0x01 == 0x01 and frame[3] == 0x01:
            pass  # 头包
        else:
            return  # 其他包，扔掉

        # 解析起始角度和结束角度（单位：1/64度，带校验位），右移1位去除校验位
        fsa, lsa = struct.unpack_from('<HH', frame, 4)
        FirstSampleAngle = fsa >> 1
        LastSampleAngle = lsa >> 1

        # 角度间隔 IntervalSampleAngle（单位：1/64度）
        if lsn == 1:
            IntervalSampleAngle = 0.0
        else:
            if LastSampleAngle < FirstSampleAngle:
                if (FirstSampleAngle > 270 * 64) and (LastSampleAngle < 90 * 64):
                    # 真的跨0度
                    IntervalSampleAngle = float((360 * 64 + LastSampleAngle - FirstSampleAngle) / (lsn - 1))
                else:
                    IntervalSampleAngle = float((LastSampleAngle - FirstSampleAngle) / (lsn - 1))
            else:
                IntervalSampleAngle = float((LastSampleAngle - FirstSampleAngle) / (lsn - 1))

        self.scan_data_buffer.append((FirstSampleAngle, IntervalSampleAngle, bytes(frame[10:10 + 2 * lsn])))

    def buffered_points(self):
        """整圈向量化展开缓冲，返回 (angle[度], distance[m]) 两个 float64 数组，
        与旧版逐点算法逐位一致（求和顺序、取整/回绕规则均相同）。"""
        fragments = self.scan_data_buffer
        raw = np.frombuffer(b''.join([f[2] for f in fragments]), dtype='<u2')
        counts = np.fromiter((len(f[2]) // 2 for f in fragments), dtype=np.int64, count=len(fragments))
        first = np.repeat(np.fromiter((f[0] for f in fragments), dtype=np.float64, count=len(fragments)), counts)
        interval = np.repeat(np.fromiter((f[1] for f in fragments), dtype=np.float64, count=len(fragments)), counts)
        starts = np.cumsum(counts) - counts
        index = (np.arange(len(raw)) - np.repeat(starts, counts)).astype(np.float64)
        # totalAngle = FirstSampleAngle + sampleAngle + correctAngle（求和顺序与旧版相同）
        total = (first + interval * index) + _x2k_correct_lut()[raw]
        # 角度边界 0 ~ 23040（恰等于 23040 不变）
        total = np.where(total < 0, total + 23040, np.where(total > 23040, total - 23040, total))
        return total / 64.0, raw / 4000.0

    def frame_data_to_scan(self):
        """一圈结束时输出固定 720 格（0.5 度）的 LaserScan，已按最终角度顺序填好，无需再倒序。"""
        fragments = self.scan_data_buffer
        if fragments.points < self.MIN_SCAN_POINTS:
            return  # 点数太少（如开机后第一圈不完整），不发布

        n = self.GRID_POINTS
        angles, dists = self.buffered_points()
        # 先滤无效点，避免它覆盖同格有效点
        keep = (dists >= self.range_min) & (dists <= self.range_max)
        angles = angles[keep]
        dists = dists[keep]
        # 几何与旧版"倒序后"等价：消息角度 theta = pi - a_raw，
        # 格索引 j = round(720 - a_deg*2) % 720，j=0 对应 theta=-pi
        x = n - angles * n / 360.0
        jj = np.floor(x + 0.5)
        err = np.abs(x - jj)
        jj = jj.astype(np.int64) % n
        # 每格保留离格中心最近的点；lexsort 稳定，同误差保留先到的点
        order = np.lexsort((err, jj))
        js = jj[order]
        first = np.empty(len(js), dtype=bool)
        first[:1] = True
        first[1:] = js[1:] != js[:-1]
        sel = order[first]
        ranges_arr = np.full(n, np.inf)
        ranges_arr[jj[sel]] = dists[sel]
        ranges = ranges_arr.tolist()

        period = self.period
        scan_time = period if period else self.NOMINAL_PERIOD
        scan_msg = LaserScan()
        scan_msg.header.frame_id = self.frame_id
        if self.packet_time_ns is not None and self._end_est is not None:
            # 时间戳取一圈中点 = 圈结束时刻 - T/2 - 传输延迟
            stamp_ns = int(round((self._end_est - scan_time / 2.0 - self.stamp_latency) * 1e9))
            if self._last_stamp_ns is not None and stamp_ns <= self._last_stamp_ns:
                # 严格递增只补 1 ms（2026-12-10 QA-S2：补一个周期会把偶发超前永久保持下去）
                stamp_ns = self._last_stamp_ns + 1000000
            self._last_stamp_ns = stamp_ns
            scan_msg.header.stamp.sec = stamp_ns // 1000000000
            scan_msg.header.stamp.nanosec = stamp_ns % 1000000000
        elif self.get_time_stamp is not None:
            scan_msg.header.stamp = self.get_time_stamp()  # 没有到达时间时退回 now()
        scan_msg.range_min = float(self.range_min)
        scan_msg.range_max = float(self.range_max)
        inc = 2.0 * math.pi / n
        scan_msg.angle_min = -math.pi
        scan_msg.angle_increment = inc
        scan_msg.angle_max = -math.pi + (n - 1) * inc
        # 时间戳取的是一圈中点，各点相对中点前后对称，故 time_increment 置 0
        scan_msg.time_increment = 0.0
        scan_msg.scan_time = float(scan_time)
        scan_msg.ranges = ranges
        scan_msg.intensities = [0.0] * n

        if self.scan_callback is not None:
            self.scan_callback(scan_msg)
