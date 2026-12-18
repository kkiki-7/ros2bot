"""Unit tests for ydlidar thread safety, destroy_node cleanup, and short-packet guards.

Compatible with both full ROS 2 environments (pytest / colcon test) and
minimal host environments without rclpy / sensor_msgs / pyserial.
"""

from contextlib import contextmanager
import importlib
import math
import socket
import struct
import sys
import threading
import time
import types


def _ensure_stubs():
    """Install lightweight stubs only when ROS 2 / pyserial modules are absent."""
    if 'rclpy' not in sys.modules:
        try:
            importlib.import_module('rclpy')
        except ImportError:
            rclpy_mod = types.ModuleType('rclpy')
            rclpy_exec_mod = types.ModuleType('rclpy.executors')
            rclpy_node_mod = types.ModuleType('rclpy.node')
            rclpy_qos_mod = types.ModuleType('rclpy.qos')

            class _ExternalShutdownException(Exception):
                pass

            rclpy_exec_mod.ExternalShutdownException = _ExternalShutdownException

            class _Stamp:
                def __init__(self, sec=0, nanosec=0):
                    self.sec = sec
                    self.nanosec = nanosec

                def __eq__(self, other):
                    return (
                        isinstance(other, _Stamp)
                        and self.sec == other.sec
                        and self.nanosec == other.nanosec
                    )

            class _Duration:
                def __init__(self, nanoseconds):
                    self.nanoseconds = nanoseconds

            class _Time:
                def __init__(self, nanoseconds):
                    self.nanoseconds = nanoseconds

                def __sub__(self, other):
                    return _Duration(self.nanoseconds - other.nanoseconds)

                def to_msg(self):
                    return _Stamp(self.nanoseconds // 10**9, self.nanoseconds % 10**9)

            class _Clock:
                def now(self):
                    return _Time(time.time_ns())

            class _Logger:
                def info(self, msg, *args, **kwargs):
                    pass

                def warning(self, msg, *args, **kwargs):
                    pass

                def error(self, msg, *args, **kwargs):
                    pass

            class _Param:
                def __init__(self, value):
                    self.value = value

            class _Timer:
                def __init__(self, period, cb):
                    self.period = period
                    self.cb = cb
                    self.canceled = False

                def cancel(self):
                    self.canceled = True

                def reset(self):
                    self.canceled = False

            class _Publisher:
                def __init__(self):
                    self.published = []

                def publish(self, msg):
                    self.published.append(msg)

            class _Node:
                def __init__(self, name):
                    self._name = name
                    self._params = {}
                    self._clock = _Clock()
                    self._logger = _Logger()
                    self.timers = []
                    self.super_destroy_calls = 0

                def declare_parameter(self, name, value):
                    self._params[name] = value

                def get_parameter(self, name):
                    return _Param(self._params[name])

                def create_publisher(self, msg_type, topic, qos):
                    return _Publisher()

                def create_timer(self, period, cb):
                    timer = _Timer(period, cb)
                    self.timers.append(timer)
                    return timer

                def get_clock(self):
                    return self._clock

                def get_logger(self):
                    return self._logger

                def destroy_node(self):
                    self.super_destroy_calls += 1
                    return True

            rclpy_node_mod.Node = _Node
            rclpy_qos_mod.qos_profile_sensor_data = object()
            rclpy_mod.executors = rclpy_exec_mod
            rclpy_mod.node = rclpy_node_mod
            rclpy_mod.qos = rclpy_qos_mod
            rclpy_mod.init = lambda args=None: None
            rclpy_mod.ok = lambda: True
            rclpy_mod.spin = lambda node: None
            rclpy_mod.shutdown = lambda: None
            rclpy_mod.try_shutdown = lambda: None
            sys.modules['rclpy'] = rclpy_mod
            sys.modules['rclpy.executors'] = rclpy_exec_mod
            sys.modules['rclpy.node'] = rclpy_node_mod
            sys.modules['rclpy.qos'] = rclpy_qos_mod

    if 'sensor_msgs.msg' not in sys.modules:
        try:
            importlib.import_module('sensor_msgs.msg')
        except ImportError:
            sensor_msgs_mod = types.ModuleType('sensor_msgs')
            sensor_msgs_msg_mod = types.ModuleType('sensor_msgs.msg')

            class _MsgStamp:
                def __init__(self):
                    self.sec = 0
                    self.nanosec = 0

                def __eq__(self, other):
                    return (
                        isinstance(other, _MsgStamp)
                        and self.sec == other.sec
                        and self.nanosec == other.nanosec
                    )

            class _Header:
                def __init__(self):
                    self.frame_id = ''
                    self.stamp = _MsgStamp()

            class _LaserScan:
                def __init__(self):
                    self.header = _Header()
                    self.angle_min = 0.0
                    self.angle_max = 0.0
                    self.angle_increment = 0.0
                    self.time_increment = 0.0
                    self.scan_time = 0.0
                    self.range_min = 0.0
                    self.range_max = 0.0
                    self.ranges = []
                    self.intensities = []

            sensor_msgs_msg_mod.LaserScan = _LaserScan
            sensor_msgs_mod.msg = sensor_msgs_msg_mod
            sys.modules['sensor_msgs'] = sensor_msgs_mod
            sys.modules['sensor_msgs.msg'] = sensor_msgs_msg_mod

    if 'serial' not in sys.modules:
        try:
            importlib.import_module('serial')
        except ImportError:
            serial_mod = types.ModuleType('serial')
            serial_mod.PARITY_NONE = 'N'
            serial_mod.STOPBITS_ONE = 1

            class _DummySerial:
                def __init__(self, **kwargs):
                    self.name = kwargs.get('port', '/dev/null')
                    self.closed = False
                    self.close_calls = 0
                    self.written = bytearray()

                def write(self, data):
                    self.written.extend(data)

                def read(self, n=1):
                    return b''

                def close(self):
                    self.closed = True
                    self.close_calls += 1

            serial_mod.Serial = _DummySerial
            sys.modules['serial'] = serial_mod


_ensure_stubs()

import rclpy  # noqa: E402
from ydlidar.parsers import (  # noqa: E402
    LidarM1C1Parser,
    LidarX2KParser,
    LidarX2NParser,
    LidarX2Parser,
)
from ydlidar import ydlidar_node as ydlidar_node_mod  # noqa: E402
from ydlidar.ydlidar_node import FishBotLaserDriverNode  # noqa: E402


def _compute_xor_checksum(frame):
    check_data = frame[0:8] + frame[10:]
    if len(check_data) % 2 != 0:
        check_data += b'\x00'
    cs = 0
    for i in range(0, len(check_data), 2):
        cs ^= struct.unpack('<H', check_data[i:i + 2])[0]
    return cs


def _build_frame(ct, lsn, fsa_deg, lsa_deg, sample_words, force_lsn=None):
    actual_lsn = lsn if force_lsn is None else force_lsn
    fsa = (int(round(fsa_deg * 64)) << 1) | 1
    lsa = (int(round(lsa_deg * 64)) << 1) | 1
    buf = bytearray(struct.pack('<2sBBHHH', b'\xaa\x55', ct, actual_lsn, fsa, lsa, 0))
    for w in sample_words:
        buf.extend(struct.pack('<H', w))
    cs = _compute_xor_checksum(buf)
    struct.pack_into('<H', buf, 8, cs)
    return bytes(buf)


@contextmanager
def _driver_node(protocol='net', socket_port=0):
    """Create and clean up FishBotLaserDriverNode (works with real or stub rclpy)."""
    inited = False
    if hasattr(rclpy, 'ok') and not rclpy.ok():
        rclpy.init(args=[])
        inited = True

    orig_declare = FishBotLaserDriverNode.declare_parameter
    overrides = {'protocol': protocol, 'socket_port': socket_port, 'host': '127.0.0.1'}

    def _patched_declare(self, name, *args, **kwargs):
        if args:
            return orig_declare(self, name, overrides.get(name, args[0]), *args[1:], **kwargs)
        if 'value' in kwargs:
            kwargs['value'] = overrides.get(name, kwargs['value'])
        return orig_declare(self, name, *args, **kwargs)

    FishBotLaserDriverNode.declare_parameter = _patched_declare
    node = None
    try:
        node = FishBotLaserDriverNode()
    finally:
        FishBotLaserDriverNode.declare_parameter = orig_declare

    try:
        yield node
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        if inited and hasattr(rclpy, 'ok') and rclpy.ok():
            rclpy.shutdown()


def test_legacy_and_x2k_parsers_survive_short_empty_and_truncated_packets():
    """4c: 残包/空包/截断包（含伪造通过校验和的短包）均安全丢弃，不抛越界异常。"""
    truncated_with_valid_cs = _build_frame(0x00, 10, 0.0, 10.0, [4000, 8000], force_lsn=10)
    odd_truncated_cs = bytearray(truncated_with_valid_cs + b'\x01')
    struct.pack_into('<H', odd_truncated_cs, 8, _compute_xor_checksum(odd_truncated_cs))
    zero_lsn_cs = _build_frame(0x00, 0, 0.0, 0.0, [], force_lsn=0)
    huge_lsn_cs = _build_frame(0x00, 255, 0.0, 10.0, [4000], force_lsn=255)
    header_truncated_cs = _build_frame(0x01, 1, 0.0, 0.0, [], force_lsn=1)

    bad_frames = [
        None,
        b'',
        b'\xaa',
        b'\xaa\x55',
        b'\xaa\x55\x01',
        b'\xaa\x55\x01\x01',
        b'\xaa\x55\x00\x05\x00\x00\x00\x00\x00',  # 9 bytes
        truncated_with_valid_cs,
        bytes(odd_truncated_cs),
        zero_lsn_cs,
        huge_lsn_cs,
        header_truncated_cs,
    ]

    for parser_cls in (LidarM1C1Parser, LidarX2Parser, LidarX2NParser, LidarX2KParser):
        parser = parser_cls()
        scans = []
        parser.add_scan_callback(scans.append)
        for frame in bad_frames:
            parser.check_frame_checksum(frame)
            parser.check_is_header_frame(frame)
            parser.put_raw_frame(frame)
            parser.add_frame_data(frame)
            if parser_cls is LidarX2KParser:
                parser.put_raw_frame(frame, trusted=True)
        assert len(parser.scan_data_buffer) == 0
        assert scans == []


def test_legacy_parsers_parse_valid_frames_and_emit_scan():
    """重构后的 M1C1 / X2 / X2N 正常包仍可产出合法 LaserScan。"""
    for parser_cls in (LidarM1C1Parser, LidarX2Parser, LidarX2NParser):
        parser = parser_cls()
        scans = []
        parser.add_scan_callback(scans.append)
        hdr = _build_frame(0x01, 1, 0.0, 0.0, [8000])
        body = _build_frame(0x00, 4, 10.0, 40.0, [4000, 8000, 12000, 16000])
        parser.put_raw_frame(hdr)
        parser.put_raw_frame(body)
        parser.put_raw_frame(hdr)  # 下一圈头包触发上一圈发布
        assert len(scans) == 1
        assert any(math.isfinite(r) for r in scans[0].ranges)


def test_destroy_node_closes_all_network_resources_and_is_idempotent():
    """4b: destroy_node 停止线程、关闭 tcp_sock/udp_sock/conn 并置 None，重复调用幂等。"""
    client = None
    with _driver_node(protocol='net', socket_port=0) as node:
        try:
            tcp_sock = node.tcp_sock
            udp_sock = node.udp_sock
            assert tcp_sock is not None and udp_sock is not None
            assert node._rx_thread is not None and node._rx_thread.is_alive()

            port = tcp_sock.getsockname()[1]
            client = socket.create_connection(('127.0.0.1', port), timeout=1.0)
            deadline = time.monotonic() + 2.0
            while node.conn is None and time.monotonic() < deadline:
                time.sleep(0.01)
            conn = node.conn
            assert conn is not None

            rx_thread = node._rx_thread
            node.destroy_node()

            assert node._rx_stop.is_set()
            assert not rx_thread.is_alive()
            assert node._rx_thread is None
            assert node.conn is None
            assert node.tcp_sock is None
            assert node.udp_sock is None
            assert node.ser is None
            assert node.protocol_mode is None
            assert conn.fileno() == -1
            assert tcp_sock.fileno() == -1
            assert udp_sock.fileno() == -1

            # 重复调用不报错，且不重复销毁基类节点
            node.destroy_node()
            node.destroy_node()
            if hasattr(node, 'super_destroy_calls'):
                assert node.super_destroy_calls == 1
        finally:
            if client is not None:
                client.close()


def test_destroy_node_closes_serial_and_handles_join_error():
    """4b: 串口模式关闭 ser 并置 None；即便 join 抛异常 finally 仍关闭全部资源。"""
    class _FakeSerial:
        def __init__(self):
            self.closed = False
            self.close_calls = 0

        def close(self):
            self.closed = True
            self.close_calls += 1

    class _FailingThread:
        def join(self, timeout=None):
            raise RuntimeError('join boom')

    with _driver_node(protocol='net', socket_port=0) as node:
        # 先正常停止真实接收线程，再注入故障线程对象和虚拟串口测试 finally 分支
        node._rx_stop.set()
        node._rx_thread.join(timeout=2.0)
        fake_ser = _FakeSerial()
        node.ser = fake_ser
        node._rx_thread = _FailingThread()
        tcp_sock = node.tcp_sock
        udp_sock = node.udp_sock

        try:
            node.destroy_node()
        except RuntimeError:
            pass

        assert fake_ser.closed and fake_ser.close_calls == 1
        assert node.ser is None
        assert node.tcp_sock is None
        assert node.udp_sock is None
        assert node.conn is None
        assert tcp_sock.fileno() == -1
        assert udp_sock.fileno() == -1
        # 再次调用幂等
        node.destroy_node()
        assert fake_ser.close_calls == 1


def test_concurrent_rx_loop_and_timer_callbacks_are_thread_safe():
    """4a: _rx_loop 与 report_transport/process_data/_accept_connection 并发访问不抛异常、不持锁阻塞 select。"""
    client = None
    errors = []
    stop_workers = threading.Event()
    with _driver_node(protocol='net', socket_port=0) as node:
        try:
            # 在 _rx_loop 阻塞在 select(0.2s) 期间，主线程获取 _rx_lock 必须立即可得（未在锁内 select）
            time.sleep(0.03)
            t0 = time.monotonic()
            acquired = node._rx_lock.acquire(timeout=0.05)
            elapsed = time.monotonic() - t0
            assert acquired, '_rx_lock 被 _rx_loop 阻塞持有'
            node._rx_lock.release()
            assert elapsed < 0.05

            port = node.tcp_sock.getsockname()[1]
            client = socket.create_connection(('127.0.0.1', port), timeout=1.0)

            def _timer_worker():
                while not stop_workers.is_set():
                    try:
                        node.report_transport()
                        node._accept_connection()
                        node.process_data()
                    except Exception as exc:
                        errors.append(exc)
                        return

            workers = [threading.Thread(target=_timer_worker) for _ in range(3)]
            for w in workers:
                w.start()

            pkt = _build_frame(0x00, 4, 0.0, 20.0, [4000, 8000, 12000, 16000])
            for _ in range(40):
                client.sendall(pkt[:7])
                client.sendall(pkt[7:])
                time.sleep(0.002)

            stop_workers.set()
            for w in workers:
                w.join(timeout=2.0)

            assert errors == []
            with node._rx_lock:
                assert node.network_bytes >= 0
                assert node.valid_packets >= 0
        finally:
            stop_workers.set()
            if client is not None:
                client.close()


def test_main_calls_destroy_node_and_try_shutdown_on_exit():
    """main() 在正常退出、KeyboardInterrupt 与异常退出时都必须调用 destroy_node 和 try_shutdown。"""
    for exc_to_raise in (None, KeyboardInterrupt(), RuntimeError('boom')):
        events = []

        class _FakeNode:
            def destroy_node(self):
                events.append('destroy_node')

        orig_init = ydlidar_node_mod.rclpy.init
        orig_spin = ydlidar_node_mod.rclpy.spin
        orig_try_shutdown = ydlidar_node_mod.rclpy.try_shutdown
        orig_cls = ydlidar_node_mod.FishBotLaserDriverNode

        def _fake_spin(node, _exc=exc_to_raise):
            events.append('spin')
            if _exc is not None:
                raise _exc

        ydlidar_node_mod.rclpy.init = lambda args=None: events.append('init')
        ydlidar_node_mod.rclpy.spin = _fake_spin
        ydlidar_node_mod.rclpy.try_shutdown = lambda: events.append('try_shutdown')
        ydlidar_node_mod.FishBotLaserDriverNode = _FakeNode
        try:
            if isinstance(exc_to_raise, RuntimeError):
                raised = False
                try:
                    ydlidar_node_mod.main(args=[])
                except RuntimeError:
                    raised = True
                assert raised
            else:
                ydlidar_node_mod.main(args=[])
        finally:
            ydlidar_node_mod.rclpy.init = orig_init
            ydlidar_node_mod.rclpy.spin = orig_spin
            ydlidar_node_mod.rclpy.try_shutdown = orig_try_shutdown
            ydlidar_node_mod.FishBotLaserDriverNode = orig_cls

        assert events == ['init', 'spin', 'destroy_node', 'try_shutdown'], events


def test_destroy_node_warns_when_rx_thread_join_times_out():
    """接收线程 join 超时未退出时，destroy_node 必须打出 warning。"""
    warnings = []

    class _HungThread:
        def join(self, timeout=None):
            pass

        def is_alive(self):
            return True

    class _CaptureLogger:
        def warning(self, msg, *args, **kwargs):
            warnings.append(str(msg))

    with _driver_node(protocol='net', socket_port=0) as node:
        orig_thread = node._rx_thread
        if orig_thread is not None:
            node._rx_stop.set()
            orig_thread.join(timeout=2.0)
        node._rx_thread = _HungThread()
        orig_get_logger = node.get_logger
        node.get_logger = lambda: _CaptureLogger()
        try:
            node.destroy_node()
        finally:
            node.get_logger = orig_get_logger

    assert len(warnings) == 1 and '未按时退出' in warnings[0], warnings


if __name__ == '__main__':
    for _fn in (
        test_legacy_and_x2k_parsers_survive_short_empty_and_truncated_packets,
        test_legacy_parsers_parse_valid_frames_and_emit_scan,
        test_destroy_node_closes_all_network_resources_and_is_idempotent,
        test_destroy_node_closes_serial_and_handles_join_error,
        test_concurrent_rx_loop_and_timer_callbacks_are_thread_safe,
        test_main_calls_destroy_node_and_try_shutdown_on_exit,
        test_destroy_node_warns_when_rx_thread_join_times_out,
    ):
        _fn()
        print(f'PASS: {_fn.__name__}')
