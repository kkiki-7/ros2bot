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

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
import struct
import socket
import select
import threading
import time
import serial

from enum import Enum
from ydlidar.parsers import (
    BaseLidarParser,
    LidarM1C1Parser,
    LidarX2KParser,
    LidarX2NParser,
    LidarX2Parser,
    ScanData,
    _PointBuffer,
    _x2k_correct_lut,
)
from ydlidar.x2k_stream import X2KStreamFramer

__all__ = [
    'LidarType',
    'BaseLidarParser',
    'ScanData',
    'LidarM1C1Parser',
    'LidarX2Parser',
    'LidarX2NParser',
    'LidarX2KParser',
    '_PointBuffer',
    '_x2k_correct_lut',
    'FishBotLaserDriverNode',
    'main',
]


class LidarType(Enum):
    LIDAR_TYPE_UNKNOWN = 0
    LIDAR_TYPE_X2 = 1
    LIDAR_TYPE_X2K = 2
    LIDAR_TYPE_X2N = 3
    LIDAR_TYPE_T4B = 4
    LIDAR_TYPE_M1C1 = 5
    LIDAR_TYPE_F2 = 6
    LIDAR_TYPE_MAX = 7


class FishBotLaserDriverNode(Node):
    def __init__(self):
        super().__init__('fishbot_laser_driver_node')
        self._rx_lock = threading.RLock()   # 保护连接状态与接收缓冲（接收线程 / 定时器共用）
        self._rx_stop = threading.Event()
        self._rx_thread = None
        self.declare_parameter('host', '0.0.0.0')  # Listen on all interfaces
        self.declare_parameter('socket_port', 8889)
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('protocol', 'net') # serial: 串口模式, net: 网络模式
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('frame_id', 'laser_frame')
        self.declare_parameter('angle_min', -180.0)
        self.declare_parameter('max_range', 8.0)
        self.declare_parameter('min_range', 0.01)
        # 注意：参数服务器只支持声明数值等基本类型，不能用枚举类型作为默认值
        self.declare_parameter('laser_type', int(LidarType.LIDAR_TYPE_X2K.value))
        # X2K 时间戳补偿：数据经 Wi-Fi/TCP 到达 VM 前的估计延迟（秒）
        self.declare_parameter('stamp_latency', 0.02)
        self.data_buffer = bytearray()
        self.x2k_stream = X2KStreamFramer()
        self.max_buffer_size = 4096  # 最大缓冲区大小，防止无限增长
        self.protocol_mode = None  # None: 未确定, 'tcp': TCP模式, 'udp': UDP模式
        self.tcp_sock = None
        self.udp_sock = None
        self.conn = None
        self.ser = None
        self._node_destroyed = False
        self.driver_type = self.get_parameter('protocol').value
        if self.driver_type == 'serial':
            self._init_serial()
        elif self.driver_type == 'net':
            self._init_udp()
            self._init_tcp()
        self.publisher = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.scan_msg = LaserScan()
        self.scan_msg.header.frame_id = self.get_parameter('frame_id').value
        self.scan_msg.range_min = self.get_parameter('min_range').value
        self.scan_msg.range_max = self.get_parameter('max_range').value
        self.current_angle = 0.0
        self.offset_angle = 0.0
        self.rate = 0.0
        self.scan_count = 0
        self.last_report_time = self.get_clock().now()
        self.last_report_count = 0

        self.lidar_type = 0
        self.full_scan_buffer = []
        self.current_angle = 0.0
        self.is_new_scan = True

        self.count = 0

        # serial / udp 仍由定时器轮询；net 模式下 TCP 由后台接收线程负责，
        # 定时器先取消，仅在检测到 UDP 数据时（_accept_connection）才重新启用。
        self.data_timer = self.create_timer(0.005, self.process_data)
        if self.driver_type == 'net':
            self.data_timer.cancel()
        self.laser_type = LidarType(self.get_parameter('laser_type').value)
        self.last_connection_time = time.time()
        self.is_receive_laser_type = self.laser_type != LidarType.LIDAR_TYPE_UNKNOWN
        self.last_data_time = time.monotonic()
        self.network_bytes = 0
        self.valid_packets = 0
        self.max_receive_gap = 0.0
        self.create_timer(3.0, self.report_transport)
        self.connection_timer = None
        if self.driver_type == 'net':
            self.connection_timer = self.create_timer(0.1, self._accept_connection)

        self.laser_x2_parser = LidarX2Parser()
        self.laser_m1c1_parser = LidarM1C1Parser()
        self.laser_x2n_parser = LidarX2NParser()
        self.laser_x2k_parser = LidarX2KParser()
        _x2k_correct_lut()  # 2026-12-15 QA L4：启动时预建查表，避免第一圈卡住接收线程
        
        # 设置 M1C1 解析器的参数和回调函数
        frame_id = self.get_parameter('frame_id').value
        range_min = self.get_parameter('min_range').value
        range_max = self.get_parameter('max_range').value
        for parser in (self.laser_m1c1_parser, self.laser_x2_parser,
                       self.laser_x2n_parser, self.laser_x2k_parser):
            parser.set_scan_params(frame_id, range_min, range_max,
                                   lambda: self.get_clock().now().to_msg())
        # X2K 的时间戳取一圈中点，需要从到达时刻到消息时间的固定延迟补偿（秒）
        self.laser_x2k_parser.stamp_latency = float(self.get_parameter('stamp_latency').value)
        self.laser_m1c1_parser.add_scan_callback(self._handle_m1c1_scan)
        self.laser_x2_parser.add_scan_callback(self._handle_m1c1_scan)
        self.laser_x2n_parser.add_scan_callback(self._handle_m1c1_scan)
        self.laser_x2k_parser.add_scan_callback(self._handle_x2k_scan)
        if self.driver_type == 'net':
            self._rx_thread = threading.Thread(
                target=self._rx_loop, name='ydlidar_tcp_rx', daemon=True)
            self._rx_thread.start()

    def _close_resource(self, attr_name):
        res = getattr(self, attr_name, None)
        if res is not None:
            try:
                res.close()
            except Exception:
                pass
            setattr(self, attr_name, None)

    def destroy_node(self):
        """停止接收线程、关闭全部网络/串口资源并销毁节点（可重复调用）。"""
        result = True
        try:
            self._rx_stop.set()
            thread = self._rx_thread
            self._rx_thread = None
            if thread is not None and thread is not threading.current_thread():
                thread.join(timeout=2.0)
                if thread.is_alive():
                    self.get_logger().warning('ydlidar 接收线程在 2.0 s 内未按时退出，继续关闭资源')
        finally:
            with self._rx_lock:
                self._close_resource('conn')
                self._close_resource('tcp_sock')
                self._close_resource('udp_sock')
                self._close_resource('ser')
                self.protocol_mode = None
            if not getattr(self, '_node_destroyed', False):
                self._node_destroyed = True
                result = super().destroy_node()
        return result

    def _rx_loop(self):
        """TCP 接收线程：select 等监听/连接 socket（0.2 s 超时），accept、recv、解析、发布都在此完成。"""
        while not self._rx_stop.is_set():
            try:
                with self._rx_lock:
                    socks = []
                    if self.conn is not None:
                        socks.append(self.conn)
                    elif self.protocol_mode is None and self.tcp_sock is not None:
                        socks.append(self.tcp_sock)
                if not socks:
                    # 已确定为 UDP/其他模式或资源已关闭：本线程无事可做
                    self._rx_stop.wait(0.2)
                    continue
                readable, _, _ = select.select(socks, [], [], 0.2)
                if self._rx_stop.is_set():
                    break
                with self._rx_lock:
                    if self.conn is None:
                        if readable and self.protocol_mode is None:
                            self._accept_connection_locked()
                    else:
                        # 可读（含对端关闭）或超时（用于 5 s 无数据检测）都走同一处理
                        self._process_data_locked()
            except (OSError, ValueError):
                # socket 已被关闭/重置：稍等再重试，避免空转
                self._rx_stop.wait(0.05)
            except Exception as exc:  # 防止线程意外退出导致雷达永久断流
                try:
                    self.get_logger().error(f'接收线程异常: {exc!r}')
                except Exception:
                    pass
                self._rx_stop.wait(0.1)

    def _init_udp(self):
        host = self.get_parameter('host').value
        port = self.get_parameter('socket_port').value
        self.udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_sock.bind((host, port))
        self.udp_sock.setblocking(False)
        self.get_logger().info(f"等待激光雷达UDP数据: {host}:{port}")

    def _init_tcp(self):
        host = self.get_parameter('host').value
        port = self.get_parameter('socket_port').value
        self.tcp_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.tcp_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.tcp_sock.bind((host, port))
        self.tcp_sock.listen(1)
        self.tcp_sock.setblocking(False)
        self.conn = None
        self.get_logger().info(f"等待激光雷达TCP连接: {host}:{port}")


    def _init_serial(self):
        try:
            self.ser = serial.Serial(
                port=self.get_parameter('port').value,
                baudrate=self.get_parameter('baudrate').value,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.1
            )
            self.get_logger().info(f"成功打开串口设备: {self.ser.name}")
            self.protocol_mode = 'serial'
            # 发送 t4b_fire_command 到串口
            t4b_fire_command = bytes([0xAA, 0x55, 0xF0, 0x0F])
            self.ser.write(t4b_fire_command)
            self.last_connection_time = time.time()
        except Exception as e:
            self.get_logger().error(f"串口初始化失败: {str(e)}")
            raise

    def _accept_connection(self):
        with self._rx_lock:
            self._accept_connection_locked()

    def _accept_connection_locked(self):
        # 如果已经确定了协议模式，不再检查
        if self.protocol_mode is not None:
            return
        
        # 检查是否有 TCP 连接
        if self.conn is None and self.tcp_sock is not None:
            try:
                self.conn, addr = self.tcp_sock.accept()
                self.conn.setblocking(False)
                self.protocol_mode = 'tcp'
                self.get_logger().info(f"检测到TCP连接，使用TCP协议: {addr}")
                self.last_connection_time = time.time()
                self.last_data_time = time.monotonic()
                return
            except BlockingIOError:
                pass

        # 检查是否有 UDP 数据
        if self.udp_sock is not None:
            try:
                data, addr = self.udp_sock.recvfrom(4096)
                if data:
                    self.protocol_mode = 'udp'
                    self.get_logger().info(f"检测到UDP数据，使用UDP协议: {addr}")
                    self.last_connection_time = time.time()
                    # 将数据添加到缓冲区
                    self.data_buffer += data
                    self.data_timer.reset()  # UDP 由定时器轮询接收
                    return
            except BlockingIOError:
                pass
        
        # A single timer is created in __init__; never create one per poll.

    def _reset_tcp_connection(self):
        with self._rx_lock:
            self._reset_tcp_connection_locked()

    def _reset_tcp_connection_locked(self):
        if self.conn is not None:
            # The ESP is a send-only client. Reset a stalled stream explicitly;
            # a FIN can leave it unaware of the loss until its TCP timeout.
            try:
                self.conn.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack('ii', 1, 0))
            except OSError:
                pass  # 连接已失效，直接关闭
            try:
                self.conn.close()
            except OSError:
                pass
        self.conn = None
        self.protocol_mode = None
        self.data_buffer.clear()
        self.x2k_stream = X2KStreamFramer()
        self.laser_x2k_parser.scan_data_buffer.clear()
        self.laser_x2k_parser.reset_timing()
        self.get_logger().warning('TCP disconnected; waiting for laser board reconnect')

    def report_transport(self):
        with self._rx_lock:
            mode = self.protocol_mode
            nbytes = self.network_bytes
            packets = self.valid_packets
            age = time.monotonic() - self.last_data_time
            max_gap = self.max_receive_gap
            self.network_bytes = self.valid_packets = 0
            self.max_receive_gap = 0.0
        self.get_logger().info(
            f'transport={mode} bytes/3s={nbytes} '
            f'packets/3s={packets} '
            f'last_data_age={age:.3f}s '
            f'max_receive_gap={max_gap:.3f}s')

    def process_data(self):
        with self._rx_lock:
            self._process_data_locked()

    def _process_data_locked(self):
        arrival_ns = None  # TCP 数据到达时刻：recv 返回后立刻取
        # print(f"[INFO] 协议模式: {self.protocol_mode}")
        if self.protocol_mode is None:
            return
        
        # 串口模式
        if self.protocol_mode == 'serial':
            # print(f"[INFO] 串口模式")
            if not self.ser:
                return
            try:
                data = self.ser.read(256)
                # print(f"[INFO] 收到串口数据: {data}")
                if data:
                    self.data_buffer += data
            except BlockingIOError:
                pass
        else: 
            # TCP 模式
            if self.protocol_mode == 'tcp':
                if not self.conn:
                    return
                try:
                    for _ in range(16):
                        try:
                            data = self.conn.recv(4096)
                        except BlockingIOError:
                            break
                        if not data:
                            self._reset_tcp_connection()
                            return
                        arrival_ns = self.get_clock().now().nanoseconds
                        now = time.monotonic()
                        self.max_receive_gap = max(self.max_receive_gap, now-self.last_data_time)
                        self.last_data_time = now
                        self.network_bytes += len(data)
                        self.data_buffer += data
                    if time.monotonic() - self.last_data_time > 5.0:
                        self._reset_tcp_connection()
                        return
                except BlockingIOError:
                    if time.monotonic() - self.last_data_time > 5.0:
                        self._reset_tcp_connection()
                    return
                except OSError:
                    self._reset_tcp_connection()
                    return
            
            # UDP 模式
            elif self.protocol_mode == 'udp':
                if not self.udp_sock:
                    return
                try:
                    # 循环接收 UDP 数据，直到没有数据可接收
                    for _ in range(16):
                        data, addr = self.udp_sock.recvfrom(4096)
                        if data:
                            self.data_buffer += data
                except BlockingIOError:
                    pass

        if self.laser_type == LidarType.LIDAR_TYPE_X2K:
            # 以数据到达时刻作为这批包的观测时间（用于圈结束时刻估计）
            if arrival_ns is None:
                arrival_ns = self.get_clock().now().nanoseconds
            self.laser_x2k_parser.packet_time_ns = arrival_ns
            frames = self.x2k_stream.feed(self.data_buffer)
            self.valid_packets += len(frames)
            for frame in frames:
                self.laser_x2k_parser.put_raw_frame(frame, trusted=True)  # framer 已校验
            self.data_buffer.clear()
            return

        while True:
            header_pos = self.data_buffer.find(b'\xAA\x55')
            if header_pos == -1:
                # 没有包头，可能是数据还没接收完整，保留数据等待更多数据
                # 但如果缓冲区过大，可能是异常情况，丢弃部分数据
                if len(self.data_buffer) > self.max_buffer_size:
                    self.data_buffer = bytearray()
                break
            if header_pos > 0:
                # 丢弃包头前的数据
                self.data_buffer = self.data_buffer[header_pos:]
            # 再查找下一个包头
            next_header_pos = self.data_buffer.find(b'\xAA\x55', 2)
            if next_header_pos == -1:
                # 没有找到下一个包头，等待更多数据
                break
            frame = self.data_buffer[:next_header_pos]
            # 分帧出来的frame处理
            self.parse_frame(frame)
            # 移除已处理的数据
            self.data_buffer = self.data_buffer[next_header_pos:]


    def parse_frame(self, frame):
        with self._rx_lock:
            self._parse_frame_locked(frame)

    def _parse_frame_locked(self, frame):
        if len(frame) < 4:
            return
        # 连接成功后5s内应该收到雷达类型信息
        if time.time() - self.last_connection_time < 5 and not self.is_receive_laser_type:
            self.get_logger().info(
                f"正在探测雷达型号，耗时:{time.time() - self.last_connection_time:.2f}s",
                throttle_duration_sec=1.0,
            )
            if frame[2] == 0x99:
                self.laser_type = LidarType(frame[3])
                self.get_logger().info(f"雷达型号: {self.laser_type}")
                self.is_receive_laser_type = True
        elif time.time() - self.last_connection_time > 5 and not self.is_receive_laser_type:
            self.get_logger().info(
                f"正在探测雷达型号，耗时:{time.time() - self.last_connection_time:.2f}s",
                throttle_duration_sec=1.0,
            )
            if (frame[2]&0x01 == 0x01) and (frame[3]&0x01 == 0x01): # X2雷达
                if (len(frame)-10) == 3:
                    self.laser_type = LidarType.LIDAR_TYPE_F2
                    self.get_logger().info(f"雷达型号: {self.laser_type}")
                    self.is_receive_laser_type = True
                elif (len(frame)-10) == 2:
                    self.laser_type = LidarType.LIDAR_TYPE_X2K
                    self.get_logger().info(f"雷达型号: {self.laser_type}")
                    self.is_receive_laser_type = True
        else:
            if self.laser_type == LidarType.LIDAR_TYPE_X2:
                self.laser_x2_parser.put_raw_frame(frame)
            elif self.laser_type == LidarType.LIDAR_TYPE_M1C1:
                self.laser_m1c1_parser.put_raw_frame(frame)
            elif self.laser_type == LidarType.LIDAR_TYPE_X2N:
                self.laser_x2n_parser.put_raw_frame(frame)
            elif self.laser_type == LidarType.LIDAR_TYPE_X2K:
                self.laser_x2k_parser.put_raw_frame(frame)

    def _handle_x2k_scan(self, scan_msg):
        """X2K 回调：解析器已输出固定 720 格、顺序正确、带中点时间戳的扫描，直接发布。"""
        self.publisher.publish(scan_msg)

        # 统计发布速率（3 s 一行），附带估计周期 T 与点数
        self.scan_count += 1
        current_time = self.get_clock().now()
        time_diff = (current_time - self.last_report_time).nanoseconds / 1e9
        if time_diff >= 3.0:
            self.rate = (self.scan_count - self.last_report_count) / time_diff
            period = self.laser_x2k_parser.period
            period_text = f"{period:.4f}s" if period else "n/a"
            self.get_logger().info(
                f"/scan话题平均发布速率: {self.rate:.2f} Hz, 估计周期T={period_text}, "
                f"点数={len(scan_msg.ranges)}")
            self.last_report_time = current_time
            self.last_report_count = self.scan_count

    def _handle_m1c1_scan(self, scan_msg):
        """处理 M1C1 雷达的 LaserScan 消息回调"""
        if scan_msg is None or len(scan_msg.ranges) <= 10:
            return
        

        scan_msg.ranges = scan_msg.ranges[::-1]
        scan_msg.intensities = scan_msg.intensities[::-1]

        # 不再重新设置时间戳，保持使用扫描开始时间
        # 这样可以避免TCP传输延迟导致的时间戳不准确问题
        # scan_msg.header.stamp 已经在解析器中设置为扫描开始时间
        
        # 根据Hz频率自动计算 time_increment
        
        if self.rate == 0.0:
            self.rate = 10.0
        else:
            scan_msg.scan_time = 1/self.rate
        
        # 如果时间戳还没有设置，使用当前时间作为后备
        # if scan_msg.header.stamp.sec == 0 and scan_msg.header.stamp.nanosec == 0:
        scan_msg.header.stamp = self.get_clock().now().to_msg()
        
        scan_msg.time_increment = scan_msg.scan_time / len(scan_msg.ranges)
        # 直接发布 LaserScan 消息
        self.publisher.publish(scan_msg)
        
        # 统计发布速率
        self.scan_count += 1
        current_time = self.get_clock().now()
        time_diff = (current_time - self.last_report_time).nanoseconds / 1e9
        
        if time_diff >= 3.0:
            scan_diff = self.scan_count - self.last_report_count
            self.rate = scan_diff / time_diff
            self.get_logger().info(f"/scan话题平均发布速率: {self.rate:.2f} Hz")
            self.last_report_time = current_time
            self.last_report_count = self.scan_count

def main(args=None):
    rclpy.init(args=args)
    node = FishBotLaserDriverNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
