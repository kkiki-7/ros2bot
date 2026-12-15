#!/usr/bin/env python3
"""X2K 雷达解析 CPU 基准：旧版逐点实现 vs numpy 向量化实现。

合成 10 s、约 3000 点/s 的 X2K 包流（每圈 1 个起始包 + 15 个 20 点包，10 圈/s），
经 X2KStreamFramer.feed（1460 字节分片）-> put_raw_frame -> 发布回调，
打印每秒数据耗用的 CPU 毫秒数（process_time）。

用法（需先 source ROS 环境）：
  python3 bench_lidar_parse.py [ydlidar_ros2 包目录]
"""
import importlib.util
import os
import random
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, '..', '..', 'extra_packages', 'ydlidar_ros2')
PKG = os.path.abspath(PKG)
sys.path.insert(0, PKG)

# 复用测试里的旧版参考实现与数据生成器
spec = importlib.util.spec_from_file_location('test_x2k_fast', os.path.join(PKG, 'test', 'test_x2k_fast.py'))
fast = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fast)

from ydlidar.x2k_stream import X2KStreamFramer  # noqa: E402
from ydlidar.ydlidar_node import LidarX2KParser  # noqa: E402

SECONDS = 10
REVS_PER_S = 10
PKTS_PER_REV = 15
POINTS_PER_PKT = 20


def synth_stream():
    rng = random.Random(1)
    revs = []
    for _ in range(SECONDS * REVS_PER_S):
        packets = [fast.make_packet(0, 0, [8000], header=True)]
        for k in range(PKTS_PER_REV):
            fsa = (k * 1536 + rng.randint(0, 5)) % 23040
            lsa = (fsa + 1500) % 23040
            packets.append(fast.make_packet(fsa, lsa, [rng.randint(500, 30000) for _ in range(POINTS_PER_PKT)]))
        revs.append(b''.join(packets))
    return revs


def run(parser, framer, trusted, revs):
    scans = []
    parser.set_scan_params('laser_frame', 0.01, 8.0, None)
    parser.add_scan_callback(scans.append)
    t = 100.0
    t0 = time.process_time()
    for rev in revs:
        parser.packet_time_ns = int(round(t * 1e9))
        t += 1.0 / REVS_PER_S
        for i in range(0, len(rev), 1460):
            for frame in framer.feed(rev[i:i + 1460]):
                parser.put_raw_frame(frame, trusted=trusted)
    return time.process_time() - t0, scans


def main():
    revs = synth_stream()
    total_points = sum((len(r) // (10 + 2 * POINTS_PER_PKT)) * POINTS_PER_PKT for r in revs)
    print('stream: %d s, %d bytes, ~%d points/s' % (SECONDS, sum(map(len, revs)), total_points // SECONDS))
    LidarX2KParser()  # 预热查表，避免计入基准
    LidarX2KParser().add_frame_data(fast.make_packet(0, 10, [8000] * 3))
    results = {}
    for name in ('old', 'new'):
        best = None
        for _ in range(3):  # 取 3 次最小值，抑制噪声
            if name == 'old':
                cpu, scans = run(fast.RefX2KParser(), fast.OldFramer(), False, revs)
            else:
                cpu, scans = run(LidarX2KParser(), X2KStreamFramer(), True, revs)
            best = cpu if best is None else min(best, cpu)
        results[name] = (best, scans)
        print('%s: %d scans published, CPU %.1f ms per stream-second' % (name, len(scans), best * 1000.0 / SECONDS))
    same = all(list(a.ranges) == list(b.ranges) for a, b in zip(results['old'][1], results['new'][1]))
    print('ranges identical: %s; speedup x%.1f' % (same, results['old'][0] / results['new'][0]))


if __name__ == '__main__':
    main()
