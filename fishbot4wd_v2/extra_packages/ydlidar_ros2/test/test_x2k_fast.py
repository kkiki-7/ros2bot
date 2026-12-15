"""X2K 向量化解析/分桶/校验的等价性测试：与 git HEAD 旧版逐点算法逐位比较。

RefX2KParser 的 add_frame_data / frame_data_to_scan 原样拷贝自旧版（仅把校验改为旧版逐字循环），
时间戳/周期估计沿用新类（那部分代码一行未改）。
"""
import math
import random
import struct

import pytest

pytest.importorskip('rclpy')  # ydlidar_node 顶层 import rclpy

from sensor_msgs.msg import LaserScan  # noqa: E402
from ydlidar.x2k_stream import X2KStreamFramer  # noqa: E402
from ydlidar.ydlidar_node import LidarX2KParser, ScanData, _x2k_correct_lut  # noqa: E402


def old_valid_packet(packet):
    """旧版 X2KStreamFramer.valid_packet（逐字 struct 循环）。"""
    if len(packet) < 12 or packet[:2] != X2KStreamFramer.HEADER:
        return False
    count = packet[3]
    if count == 0 or len(packet) != 10 + count * 2:
        return False
    if packet[2] & 1 and count != 1:
        return False
    checksum = 0
    for offset in range(0, len(packet), 2):
        if offset != 8:
            checksum ^= struct.unpack_from("<H", packet, offset)[0]
    return checksum == struct.unpack_from("<H", packet, 8)[0]


class OldFramer(X2KStreamFramer):
    """使用旧版校验的分帧器（基准用）。"""
    valid_packet = staticmethod(old_valid_packet)


class RefX2KParser(LidarX2KParser):
    """旧版逐点实现（git HEAD）。scan_data_buffer 为 ScanData 列表。"""

    def __init__(self):
        super().__init__()
        self.scan_data_buffer = []

    def put_raw_frame(self, frame, trusted=False):
        if not old_valid_packet(frame):
            return
        if self.check_is_header_frame(frame):
            publish = self._synced
            if self.packet_time_ns is not None:
                publish = self._observe_rev_end(self.packet_time_ns / 1e9) and publish
            if publish:
                self.frame_data_to_scan()
            self.scan_data_buffer.clear()
            self._synced = True
        self.add_frame_data(frame)

    def add_frame_data(self, frame, trusted=False):
        # self.data_buffer.extend(frame)
        # print(f"frame:{frame.hex()}")
        if not old_valid_packet(frame):
            return
        if len(self.scan_data_buffer) + frame[3] > 4096:
            # Missing revolution marker: discard the partial scan, not memory.
            self.scan_data_buffer.clear()
        lsn = frame[3]
        if frame[2]&0x01==0x00:
            # print("这是普通点云包")
            pass
        elif frame[2]&0x01==0x01 and frame[3]==0x01:
            # print("这是头包")
            pass
        else:
            # print(f'这是其他包，扔掉')
            return
           
        # 解析起始角度和结束角度（单位：1/64度，带校验位）
        fsa = struct.unpack('<H', frame[4:6])[0]
        lsa = struct.unpack('<H', frame[6:8])[0]
        
        # 右移1位去除校验位，得到实际角度值（单位：1/64度）
        FirstSampleAngle = fsa >> 1
        LastSampleAngle = lsa >> 1
        
        # 计算角度间隔 IntervalSampleAngle（单位：1/64度）
        # 根据文档：IntervalSampleAngle = (LastSampleAngle - FirstSampleAngle) / (点数 - 1)
        if lsn == 1:
            IntervalSampleAngle = 0.0
        else:
            if LastSampleAngle < FirstSampleAngle:
                # 跨0度情况（如从350度到10度）
                if (FirstSampleAngle > 270 * 64) and (LastSampleAngle < 90 * 64):
                    # 真的跨0度
                    IntervalSampleAngle = float((360 * 64 + LastSampleAngle - FirstSampleAngle) / (lsn - 1))
                else:
                    # 使用上一包的间隔值（这里简化处理，使用当前计算值）
                    IntervalSampleAngle = float((LastSampleAngle - FirstSampleAngle) / (lsn - 1))
            else:
                # 正常情况
                IntervalSampleAngle = float((LastSampleAngle - FirstSampleAngle) / (lsn - 1))
        
        # print(f"点云数量:{lsn}, 起始角度:{FirstSampleAngle}(1/64度), 结束角度:{LastSampleAngle}(1/64度), 角度间隔:{IntervalSampleAngle}")
        
        # 遍历每个采样点（nodeIndex 从 0 开始）
        for nodeIndex in range(lsn):
            # 计算采样角度（单位：1/64度）
            sampleAngle = IntervalSampleAngle * nodeIndex
            
            # 读取距离原始值（2字节，小端序）
            start_index = 10 + nodeIndex * 2
            end_index = start_index + 2
            distance_raw = struct.unpack('<H', frame[start_index:end_index])[0]
            
            # 提取质量信息（低2位）
            # 根据文档：qual = ((0xfc | (distance_raw & 0x0003)) << 2)
            qual = 0
            
            # 距离单位转换：原始值除以 4000 转换为米
            # 根据文档：实际距离(米) = 原始距离值 / 4000
            distance = distance_raw / 4000.0
            
            # 计算角度修正（三角测距几何修正）
            # 根据文档公式：correctAngle = atan(((21.8 * (155.3 - dist_mm)) / 155.3) / dist_mm) * 180.0 / π * 64
            # 其中 dist_mm = dist_raw / 4.0
            if distance_raw == 0:
                correctAngle = 0
            else:
                dist_mm = distance_raw / 4.0  # 转换为毫米
                # 计算角度修正（单位：1/64度）
                # 公式：atan((21.8 * (155.3 - dist_mm)) / (155.3 * dist_mm)) * 180.0 / π * 64
                # 等价于：atan(((21.8 * (155.3 - dist_mm)) / 155.3) / dist_mm) * 180.0 / π * 64
                if dist_mm > 0:
                    offset = (21.8 * (155.3 - dist_mm)) / 155.3
                    angle_correction_rad = math.atan(offset / dist_mm)
                    correctAngle = int(angle_correction_rad * (180.0 / math.pi) * 64)
                else:
                    correctAngle = 0
            
            # 计算总角度（单位：1/64度）
            # 根据文档：totalAngle = FirstSampleAngle + sampleAngle + correctAngle
            totalAngle = FirstSampleAngle + sampleAngle + correctAngle
            
            # 处理角度边界（范围：0 ~ 23040，对应 0° ~ 360°）
            if totalAngle < 0:
                totalAngle += 23040  # 23040 = 360 * 64
            elif totalAngle > 23040:
                totalAngle -= 23040
            
            # 转换为度：角度(度) = totalAngle / 64.0
            angle = totalAngle / 64.0
            
            # print(f"点{nodeIndex+1}: 角度={angle:.2f}°, 距离={distance:.3f}m, 原始距离={distance_raw}, 质量={qual}, 总角度={totalAngle}(1/64度)")
            
            intensity = qual
            self.scan_data_buffer.append(ScanData(angle, distance, intensity))
        
        # print(f"修正后：点云数量:{lsn}, 起始角度:{FirstSampleAngle/64.0}°, 结束角度:{LastSampleAngle/64.0}°")

    def frame_data_to_scan(self):
        """一圈结束时输出固定 720 格（0.5 度）的 LaserScan，已按最终角度顺序填好，无需再倒序。"""
        points = self.scan_data_buffer
        if len(points) < self.MIN_SCAN_POINTS:
            return  # 点数太少（如开机后第一圈不完整），不发布

        n = self.GRID_POINTS
        # 几何与旧版"倒序后"等价：消息角度 theta = pi - a_raw，
        # 格索引 j = round(720 - a_deg*2) % 720，j=0 对应 theta=-pi
        best = [None] * n  # 每格保留离格中心最近的有效点: (偏差, 距离)
        for p in points:
            if not (self.range_min <= p.distance <= self.range_max):
                continue  # 先滤无效点，避免它覆盖同格有效点
            x = n - p.angle * n / 360.0
            j = int(math.floor(x + 0.5))
            err = abs(x - j)
            j %= n
            if best[j] is None or err < best[j][0]:
                best[j] = (err, p.distance)
        ranges = [float('inf')] * n
        for j, cell in enumerate(best):
            if cell is not None:
                ranges[j] = float(cell[1])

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


# ---------------------------------------------------------------- 合成数据

def make_packet(fsa_units, lsa_units, dists, header=False):
    """fsa/lsa_units 为 1/64 度整数（不含校验位）；dists 为 distance_raw 列表。"""
    data = bytearray(struct.pack("<2sBBHHH", b"\xaa\x55", 1 if header else 0, len(dists),
                                 (fsa_units << 1) | 1, (lsa_units << 1) | 1, 0))
    data.extend(struct.pack("<%dH" % len(dists), *dists))
    checksum = 0
    for i in range(0, len(data), 2):
        if i != 8:
            checksum ^= struct.unpack_from("<H", data, i)[0]
    struct.pack_into("<H", data, 8, checksum)
    return bytes(data)


def random_dist(rng):
    r = rng.random()
    if r < 0.1:
        return 0
    if r < 0.2:
        return rng.randint(1, 40)  # 极小值，修正角很大
    if r < 0.3:
        return rng.randint(0, 65535)
    return rng.randint(400, 34000)  # 0.1 ~ 8.5 m


def random_packet(rng):
    lsn = rng.randint(1, 40)
    fsa = rng.randint(0, 23039)
    mode = rng.random()
    if mode < 0.3:
        lsa = (fsa + rng.randint(0, 600)) % 23040  # 小跨度，可能跨 0 度
    elif mode < 0.4:
        lsa = rng.randint(0, 32767)  # 含越界值
    else:
        lsa = rng.randint(0, 23039)
    header = lsn == 1 and rng.random() < 0.5
    return make_packet(fsa, lsa, [random_dist(rng) for _ in range(lsn)], header)


def ref_points(parser):
    return [(p.angle, p.distance) for p in parser.scan_data_buffer]


def new_points(parser):
    if not len(parser.scan_data_buffer):
        return []
    ang, dist = parser.buffered_points()
    return list(zip(ang.tolist(), dist.tolist()))


def make_pair():
    ref, new = RefX2KParser(), LidarX2KParser()
    out = ([], [])
    for parser, scans in zip((ref, new), out):
        parser.set_scan_params('laser_frame', 0.01, 8.0, None)
        parser.add_scan_callback(scans.append)
    return ref, new, out[0], out[1]


# ---------------------------------------------------------------- 测试

def test_valid_packet_matches_old_on_good_and_corrupted():
    rng = random.Random(7)
    for _ in range(500):
        pkt = random_packet(rng)
        assert X2KStreamFramer.valid_packet(pkt) and old_valid_packet(pkt)
        bad = bytearray(pkt)
        bad[rng.randrange(2, len(bad))] ^= 1 << rng.randrange(8)
        bad = bytes(bad)
        assert X2KStreamFramer.valid_packet(bad) == old_valid_packet(bad)
        assert X2KStreamFramer.valid_packet(pkt[:-2]) == old_valid_packet(pkt[:-2])


def test_points_identical_to_old_per_packet():
    rng = random.Random(20261215)
    for _ in range(2500):
        pkt = random_packet(rng)
        ref, new = RefX2KParser(), LidarX2KParser()
        ref.add_frame_data(pkt)
        new.add_frame_data(pkt)
        assert new_points(new) == ref_points(ref)  # 逐点 (angle, distance) 完全相等


def test_put_raw_frame_rejects_bad_packet_by_default_and_trusted_skips_check():
    rng = random.Random(3)
    pkt = bytearray(random_packet(rng))
    pkt[-1] ^= 0xFF
    pkt = bytes(pkt)
    new = LidarX2KParser()
    new.put_raw_frame(pkt)
    new.add_frame_data(pkt)
    assert new.scan_data_buffer.points == 0
    new.add_frame_data(pkt, trusted=True)  # 受信包不再校验
    assert new.scan_data_buffer.points == pkt[3]


def test_buffer_limit_clears_when_header_missing():
    new = LidarX2KParser()
    pkt = make_packet(100, 200, [8000] * 40)
    for _ in range(102):
        new.add_frame_data(pkt, trusted=True)
    assert new.scan_data_buffer.points == 102 * 40
    new.add_frame_data(pkt, trusted=True)  # 4080 + 40 > 4096：先清空再追加
    assert new.scan_data_buffer.points == 40


def run_stream(parser, packets, period=0.1):
    """packets 为按圈分组的包列表；每圈前有一个起始包，到达时刻按 period 递增。"""
    t = 100.0
    for rev in packets:
        parser.packet_time_ns = int(round(t * 1e9))
        parser.put_raw_frame(make_packet(0, 0, [8000], header=True))
        for pkt in rev:
            parser.put_raw_frame(pkt)
        t += period


def random_revolutions(rng, count):
    revs = []
    for _ in range(count):
        pkts = []
        a = rng.randint(0, 23039)
        for _ in range(rng.randint(5, 30)):
            lsn = rng.randint(1, 40)
            step = rng.randint(0, 60)
            fsa = a % 23040
            lsa = (a + step * (lsn - 1)) % 23040
            a += step * lsn
            pkts.append(make_packet(fsa, lsa, [random_dist(rng) for _ in range(lsn)]))
        revs.append(pkts)
    return revs


def test_scan_ranges_identical_to_old_over_many_revolutions():
    rng = random.Random(99)
    ref, new, ref_scans, new_scans = make_pair()
    revs = random_revolutions(rng, 120)
    run_stream(ref, revs)
    run_stream(new, revs)
    assert len(ref_scans) == len(new_scans) > 50
    for r, n in zip(ref_scans, new_scans):
        assert len(n.ranges) == 720
        assert list(n.ranges) == list(r.ranges)
        assert n.header.stamp == r.header.stamp
        assert n.scan_time == r.scan_time
        assert list(n.intensities) == list(r.intensities)


def test_full_revolution_dense_points_identical():
    """每圈约 300+ 点、覆盖整圈（含大量同格竞争），逐圈比较。"""
    rng = random.Random(5)
    revs = []
    for _ in range(40):
        pkts = []
        for k in range(16):
            fsa = (k * 1440 + rng.randint(0, 5)) % 23040
            lsa = (fsa + 1400) % 23040
            pkts.append(make_packet(fsa, lsa, [rng.randint(500, 30000) for _ in range(20)]))
        revs.append(pkts)
    ref, new, ref_scans, new_scans = make_pair()
    run_stream(ref, revs)
    run_stream(new, revs)
    assert len(ref_scans) == len(new_scans) > 20
    for r, n in zip(ref_scans, new_scans):
        assert list(n.ranges) == list(r.ranges)
        assert sum(1 for v in n.ranges if v != math.inf) > 200


def test_tie_keeps_first_arrived_point():
    """同一角度（同格同误差）的两个点：保留先到的（旧版 err < best 严格小于）。"""
    lut = _x2k_correct_lut()

    def at_angle(raw):  # 反推 fsa，使修正后总角度恰为 1000 (1/64 度)
        fsa = 1000 - int(lut[raw])
        return make_packet(fsa, fsa, [raw])

    pkts = [at_angle(4000), at_angle(8000), at_angle(12000)] * 20  # 60 点 >= MIN_SCAN_POINTS
    ref, new, ref_scans, new_scans = make_pair()
    run_stream(ref, [pkts] * 4)
    run_stream(new, [pkts] * 4)
    assert ref_scans and len(ref_scans) == len(new_scans)
    for r, n in zip(ref_scans, new_scans):
        assert list(n.ranges) == list(r.ranges)
        # 角度 1000/64 度 -> x=688.75 -> 格 689；先到的是 4000/4000.0=1.0 m（另一个有限值是起始包的点）
        assert n.ranges[689] == 1.0


def test_min_points_and_invalid_range_filtering():
    ref, new, ref_scans, new_scans = make_pair()
    few = [make_packet(0, 100, [8000] * 10)]  # 10 点 < MIN_SCAN_POINTS，不发布
    far = [make_packet(0, 3000, [40000] * 40)] * 3  # 10 m > range_max=8，全部无效
    run_stream(ref, [few, few, few, few])
    run_stream(new, [few, few, few, few])
    assert not ref_scans and not new_scans
    run_stream(ref, [far, far, far, far])
    run_stream(new, [far, far, far, far])
    assert len(ref_scans) == len(new_scans)
    for r, n in zip(ref_scans, new_scans):
        assert list(n.ranges) == list(r.ranges)


def test_framer_feed_with_numpy_checksum_matches_old_framer():
    rng = random.Random(11)
    stream = b"".join(random_packet(rng) for _ in range(300))
    junk = bytearray(stream)
    for _ in range(40):
        junk[rng.randrange(len(junk))] ^= 0x5A
    for data in (stream, bytes(junk)):
        old, new = OldFramer(), X2KStreamFramer()
        out_old, out_new = [], []
        for i in range(0, len(data), 1460):
            out_old += old.feed(data[i:i + 1460])
            out_new += new.feed(data[i:i + 1460])
        assert out_old == out_new
