"""X2K 固定 720 格输出与中点时间戳的回归测试（不启动 rclpy 节点）。"""
import math
import struct

import pytest

pytest.importorskip('rclpy')  # ydlidar_node 顶层 import rclpy

from ydlidar.ydlidar_node import LidarX2KParser  # noqa: E402

DIST_RAW = 8000  # 2.0 m
INC = 2 * math.pi / 720


def _correct(dist_raw):
    """与解析器一致的三角测距角度修正（单位 1/64 度）。"""
    if dist_raw == 0:
        return 0
    dist_mm = dist_raw / 4.0
    off = 21.8 * (155.3 - dist_mm) / 155.3
    return int(math.atan(off / dist_mm) * (180.0 / math.pi) * 64)


def packet(angle_deg, header=False, dist_raw=DIST_RAW):
    """单点包。fsa/lsa=(角度*64)<<1|1，已预补偿修正量使最终角度恰为 angle_deg。"""
    units = int(round(angle_deg * 64)) - _correct(dist_raw)
    units %= 23040
    field = (units << 1) | 1
    ct = 1 if header else 0
    data = bytearray(struct.pack("<2sBBHHH", b"\xaa\x55", ct, 1, field, field, 0))
    data.extend(struct.pack("<H", dist_raw))
    checksum = 0
    for i in range(0, len(data), 2):
        if i != 8:
            checksum ^= struct.unpack_from("<H", data, i)[0]
    struct.pack_into("<H", data, 8, checksum)
    return bytes(data)


def make_parser():
    parser = LidarX2KParser()
    parser.set_scan_params('laser_frame', 0.01, 16.0, None)
    scans = []
    parser.add_scan_callback(scans.append)
    return parser, scans


def feed_rev(parser, t_header_s, angles):
    """在 t_header_s 时刻到达起始包（上一圈结束），随后喂入本圈数据点。"""
    parser.packet_time_ns = int(round(t_header_s * 1e9))
    parser.put_raw_frame(packet(0.0, header=True))
    for a in angles:
        parser.put_raw_frame(packet(a))


def warm(parser, t0, period=0.14):
    """初始周期需两次一致的 dt 才采纳（QA-S2）：在 t0 之前喂两个空起始包完成预热，
    之后 t0 处的起始包即确立周期，测试按原时间线进行。"""
    feed_rev(parser, t0 - 2 * period, [])
    feed_rev(parser, t0 - period, [])


def test_fixed_720_cells_for_different_point_counts():
    parser, scans = make_parser()
    t0 = 1000.0
    warm(parser, t0)
    feed_rev(parser, t0, [i * 360.0 / 430 for i in range(430)])
    feed_rev(parser, t0 + 0.14, [i * 360.0 / 415 for i in range(415)])
    feed_rev(parser, t0 + 0.28, [i * 360.0 / 440 for i in range(440)])
    assert len(scans) == 2
    for msg in scans:
        assert len(msg.ranges) == 720
        assert len(msg.intensities) == 720
        assert msg.angle_min == pytest.approx(-math.pi)
        assert msg.angle_increment == pytest.approx(INC)
        assert msg.angle_max == pytest.approx(-math.pi + 719 * INC)
        assert msg.time_increment == 0.0
        assert all(v == 0.0 for v in msg.intensities)


def test_angle_mapping_matches_legacy_reversed_geometry():
    parser, scans = make_parser()
    t0 = 1000.0
    warm(parser, t0)
    # 起始包本身（0 度）也会进入下一圈，所以 0 度点落 j=0，90 度点落 j=540
    feed_rev(parser, t0, [0.0] + [10.0 + i for i in range(80)] + [90.0] + [200.0 + i for i in range(10)])
    feed_rev(parser, t0 + 0.14, [])
    msg = scans[0]
    assert msg.ranges[0] == pytest.approx(2.0)
    assert -math.pi + 0 * INC == pytest.approx(-math.pi)
    assert msg.ranges[540] == pytest.approx(2.0)
    assert -math.pi + 540 * INC == pytest.approx(math.pi / 2)
    # 10 度 -> theta = pi - 10deg -> j = 720 - 20 = 700
    assert msg.ranges[700] == pytest.approx(2.0)
    # 没有数据的格为 inf
    assert math.isinf(msg.ranges[100])


def test_out_of_range_is_inf_and_nearest_point_wins():
    parser, scans = make_parser()
    t0 = 1000.0
    warm(parser, t0)
    angles = [i * 360.0 / 430 for i in range(430)]
    feed_rev(parser, t0, angles)
    # 同一格 j=540 内两个点：90.2 度（偏差 0.4 格）与 90.05 度（偏差 0.1 格，更近）
    parser.packet_time_ns = int((t0 + 0.14) * 1e9)
    parser.put_raw_frame(packet(0.0, header=True))
    for a in angles:
        if 89.5 < a < 90.5 or 179.5 < a < 180.5:
            continue
        parser.put_raw_frame(packet(a))
    parser.put_raw_frame(packet(90.2, dist_raw=4000))   # 1.0 m
    parser.put_raw_frame(packet(90.05, dist_raw=12000))  # 3.0 m
    parser.put_raw_frame(packet(270.0, dist_raw=100))    # 0.025 m 合法
    parser.put_raw_frame(packet(180.0, dist_raw=0))      # 距离 0 < range_min -> inf
    feed_rev(parser, t0 + 0.28, [])
    msg = scans[-1]
    assert msg.ranges[540] == pytest.approx(3.0)
    assert math.isinf(msg.ranges[360])  # 180 度


def test_timestamp_is_midpoint_minus_latency():
    parser, scans = make_parser()
    parser.stamp_latency = 0.02
    t0, period = 1000.0, 0.14
    warm(parser, t0)
    angles = [i * 360.0 / 430 for i in range(430)]
    for k in range(5):
        feed_rev(parser, t0 + k * period, angles)
    assert len(scans) == 4
    for k, msg in enumerate(scans, start=1):
        end = t0 + k * period
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        assert stamp == pytest.approx(end - period / 2 - 0.02, abs=1e-3)
        assert msg.scan_time == pytest.approx(period, abs=1e-3)
    assert parser.period == pytest.approx(period, abs=1e-6)


def test_late_arrival_does_not_push_end_estimate_forward():
    parser, scans = make_parser()
    t0, period = 1000.0, 0.14
    angles = [i * 360.0 / 430 for i in range(430)]
    for k in range(4):
        feed_rev(parser, t0 + k * period, angles)
    feed_rev(parser, t0 + 4 * period + 0.03, angles)  # 网络抖动，晚到 30 ms（dt 仍在 0.7~1.3T 窗内）
    msg = scans[-1]
    end = t0 + 4 * period
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    # 用消息自带的 scan_time（已含 10% EMA）还原结束时刻
    end_est = stamp + msg.scan_time / 2 + 0.02
    assert end_est < end + 0.03
    # 预测 = 上一圈结束 + 旧 T -> end；0.8*0 + 0.2*0.03 = 0.006
    assert end_est == pytest.approx(end + 0.006, abs=1e-3)


def test_short_revolution_is_not_published():
    parser, scans = make_parser()
    t0 = 1000.0
    feed_rev(parser, t0, [i * 360.0 / 49 for i in range(48)])  # 1 起始 + 48 = 49 点
    feed_rev(parser, t0 + 0.14, [])
    assert scans == []
    # 恰好 50 点才发布
    feed_rev(parser, t0 + 0.28, [i * 360.0 / 50 for i in range(49)])
    feed_rev(parser, t0 + 0.42, [])
    assert len(scans) == 1
    assert len(scans[0].ranges) == 720


def test_partial_first_revolution_is_dropped():
    parser, scans = make_parser()
    t0 = 1000.0
    parser.packet_time_ns = int(t0 * 1e9)
    for i in range(200):  # 还没见到起始包就来了 200 个点（开机/重连后的残缺圈）
        parser.put_raw_frame(packet(i * 1.5))
    feed_rev(parser, t0, [i * 360.0 / 430 for i in range(430)])  # 第一个起始包：丢弃残缺圈
    assert scans == []
    feed_rev(parser, t0 + 0.14, [i * 360.0 / 430 for i in range(430)])
    assert scans == []  # 初始周期尚需第二个一致的 dt
    feed_rev(parser, t0 + 0.28, [])
    assert len(scans) == 1
    # reset_timing 之后同样要先丢弃残缺圈
    parser.reset_timing()
    parser.packet_time_ns = int((t0 + 1.0) * 1e9)
    for i in range(200):
        parser.put_raw_frame(packet(i * 1.5))
    feed_rev(parser, t0 + 1.0, [])
    feed_rev(parser, t0 + 1.14, [])
    assert len(scans) == 1


def test_two_headers_in_one_batch_keep_stamps_strictly_increasing():
    parser, scans = make_parser()
    t0 = 1000.0
    angles = [i * 360.0 / 430 for i in range(430)]
    feed_rev(parser, t0, angles)
    feed_rev(parser, t0 + 0.14, angles)
    parser.packet_time_ns = int((t0 + 0.28) * 1e9)  # 同一批数据里两个起始包，到达时间相同
    parser.put_raw_frame(packet(0.0, header=True))
    for a in angles[:60]:
        parser.put_raw_frame(packet(a))
    parser.put_raw_frame(packet(0.0, header=True))
    for a in angles[:60]:
        parser.put_raw_frame(packet(a))
    feed_rev(parser, t0 + 0.42, [])
    stamps = [m.header.stamp.sec * 10**9 + m.header.stamp.nanosec for m in scans]
    assert len(stamps) >= 3
    assert all(b > a for a, b in zip(stamps, stamps[1:]))


def test_missing_header_revolution_is_not_published():
    parser, scans = make_parser()
    t0, period = 1000.0, 0.14
    warm(parser, t0)
    angles = [i * 360.0 / 430 for i in range(430)]
    for k in range(3):
        feed_rev(parser, t0 + k * period, angles)
    assert len(scans) == 2
    # 丢了 t0+3p 的起始包：t0+4p 的起始包到达时 dt = 2T，缓冲里混了两圈
    feed_rev(parser, t0 + 4 * period, angles + angles)
    assert len(scans) == 2
    feed_rev(parser, t0 + 5 * period, angles)
    assert len(scans) == 3
    assert parser.period == pytest.approx(period, abs=1e-6)


def test_period_reinitialised_after_five_out_of_window_intervals():
    parser, scans = make_parser()
    t0 = 1000.0
    angles = [i * 360.0 / 430 for i in range(430)]
    for k in range(3):
        feed_rev(parser, t0 + k * 0.14, angles)
    base = t0 + 2 * 0.14
    for k in range(1, 7):  # 转速变慢：间隔 0.2 s（1.43T，超窗但不是丢包）
        feed_rev(parser, base + k * 0.2, angles)
    assert parser.period == pytest.approx(0.2, abs=1e-3)


def test_invalid_point_does_not_overwrite_valid_one_in_cell():
    parser, scans = make_parser()
    t0 = 1000.0
    warm(parser, t0)
    parser.packet_time_ns = int(t0 * 1e9)
    parser.put_raw_frame(packet(0.0, header=True))
    for i in range(100):
        a = 100.0 + i
        parser.put_raw_frame(packet(a))
    parser.put_raw_frame(packet(90.2, dist_raw=4000))  # 有效，离格中心 0.4 格
    parser.put_raw_frame(packet(90.05, dist_raw=0))    # 无效(0 m)，更近但不得覆盖
    parser.put_raw_frame(packet(90.0, dist_raw=65000)) # 超过 range_max(16 m)，同样无效
    feed_rev(parser, t0 + 0.14, [])
    assert scans[0].ranges[540] == pytest.approx(1.0)


def test_polluted_first_interval_does_not_lead_real_time():
    """QA-S2：启动时停顿 0.30 s 后转为 0.086 s 正常周期，时间戳不得超前到达时刻。"""
    parser, scans = make_parser()
    parser.stamp_latency = 0.02
    angles = [i * 360.0 / 300 for i in range(300)]
    t = 1000.0
    arrivals = [t, t + 0.30]
    for _ in range(60):
        arrivals.append(arrivals[-1] + 0.086)
    for a in arrivals:
        feed_rev(parser, a, angles)
        if scans:
            stamp = scans[-1].header.stamp.sec + scans[-1].header.stamp.nanosec * 1e-9
            assert stamp <= a  # 时间戳永远不晚于观测到的到达时刻
    assert parser.period == pytest.approx(0.086, abs=1e-3)
    last = scans[-1].header.stamp.sec + scans[-1].header.stamp.nanosec * 1e-9
    assert last == pytest.approx(arrivals[-1] - 0.043 - 0.02, abs=2e-3)
