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

from sensor_msgs.msg import LaserScan


class ScanData:
    def __init__(self, angle, distance, intensity):
        self.angle = angle
        self.distance = distance
        self.intensity = intensity
        self.is_valid = True


class BaseLidarParser:
    """M1C1 / X2 / X2N / X2K 雷达解析器公共基类。"""

    def __init__(self):
        self.data_buffer = bytearray()
        self.scan_callback = None
        self.scan_data_buffer = []
        self.frame_id = 'laser_frame'
        self.angle_offset = -math.pi
        self.range_min = 0.01
        self.range_max = 16.0
        self.get_time_stamp = None  # 用于获取时间戳的函数

    @staticmethod
    def _has_complete_samples(frame):
        """检查帧头与采样区长度是否足够，防止残包/短包越界。"""
        if not frame or len(frame) < 10:
            return False
        lsn = frame[3]
        return lsn > 0 and len(frame) >= 10 + lsn * 2

    def check_frame_checksum(self, frame):
        if not frame or len(frame) < 10:
            return False
        check_data = frame[0:8] + frame[10:]
        if len(check_data) % 2 != 0:
            check_data += b'\x00'

        checksum = 0
        for i in range(0, len(check_data), 2):
            word = struct.unpack('<H', check_data[i:i + 2])[0]
            checksum ^= word

        return checksum == struct.unpack('<H', frame[8:10])[0]

    def check_is_header_frame(self, frame):
        if not frame or len(frame) < 4:
            return False
        return (frame[2] & 0x01) == 0x01 and frame[3] == 0x01

    def put_raw_frame(self, frame):
        if not self._has_complete_samples(frame):
            return
        if not self.check_frame_checksum(frame):
            return
        if self.check_is_header_frame(frame):
            self.frame_data_to_scan()
            self.scan_data_buffer.clear()
        self.add_frame_data(frame)

    def add_frame_data(self, frame):
        raise NotImplementedError

    def frame_data_to_scan(self):
        if len(self.scan_data_buffer) == 0:
            return

        scan_msg = LaserScan()
        scan_msg.header.frame_id = self.frame_id
        if self.get_time_stamp is not None:
            scan_msg.header.stamp = self.get_time_stamp()
        scan_msg.range_min = float(self.range_min)
        scan_msg.range_max = float(self.range_max)

        sorted_data = sorted(self.scan_data_buffer, key=lambda x: x.angle)
        angles_rad = [math.radians(point.angle) for point in sorted_data]
        if len(angles_rad) == 0:
            return

        angle_min = min(angles_rad)
        angle_max = max(angles_rad)
        angle_span = angle_max - angle_min

        if len(angles_rad) > 1:
            angle_diffs = []
            for i in range(len(angles_rad) - 1):
                diff = angles_rad[i + 1] - angles_rad[i]
                if diff < 0:
                    diff += 2 * math.pi
                if diff > 0:
                    angle_diffs.append(diff)

            if len(angle_diffs) > 0:
                angle_diffs.sort()
                median_diff = angle_diffs[len(angle_diffs) // 2]
                if angle_span > math.pi:
                    angle_increment = min(median_diff, math.radians(0.5))
                else:
                    angle_increment = median_diff
            else:
                if angle_span > 0:
                    angle_increment = angle_span / max(1, len(angles_rad) - 1)
                else:
                    angle_increment = math.radians(0.25)
        else:
            angle_increment = math.radians(0.25)

        if angle_increment <= 0:
            angle_increment = math.radians(0.25)

        if angle_span > 0:
            num_points = int(angle_span / angle_increment) + 1
            if num_points > 10000:
                angle_increment = angle_span / 10000
                num_points = 10001
        else:
            num_points = 1

        index_to_data = {}
        for point in sorted_data:
            angle_rad = math.radians(point.angle)
            grid_index = int(round((angle_rad - angle_min) / angle_increment))
            grid_index = max(0, min(grid_index, num_points - 1))

            if grid_index not in index_to_data:
                index_to_data[grid_index] = {
                    'distance': point.distance,
                    'intensity': point.intensity,
                    'angle': angle_rad,
                }
            else:
                grid_angle = angle_min + grid_index * angle_increment
                existing_angle = index_to_data[grid_index]['angle']
                if abs(angle_rad - grid_angle) < abs(existing_angle - grid_angle):
                    index_to_data[grid_index] = {
                        'distance': point.distance,
                        'intensity': point.intensity,
                        'angle': angle_rad,
                    }

        ranges = []
        intensities = []
        for i in range(num_points):
            if i in index_to_data:
                data = index_to_data[i]
                distance = data['distance']
                if self.range_min <= distance <= self.range_max:
                    ranges.append(float(distance))
                else:
                    ranges.append(float('inf'))
                intensities.append(float(data['intensity']))
            else:
                ranges.append(float('inf'))
                intensities.append(0.0)

        scan_msg.angle_min = angle_min + self.angle_offset
        scan_msg.angle_max = angle_min + (num_points - 1) * angle_increment + self.angle_offset
        scan_msg.angle_increment = angle_increment
        scan_msg.time_increment = 0.0
        scan_msg.scan_time = 0.1
        scan_msg.ranges = ranges
        scan_msg.intensities = intensities

        if self.scan_callback is not None:
            self.scan_callback(scan_msg)

    def add_scan_callback(self, callback):
        self.scan_callback = callback

    def set_scan_params(self, frame_id, range_min, range_max, get_time_stamp):
        """设置 LaserScan 消息的参数"""
        self.frame_id = frame_id
        self.range_min = range_min
        self.range_max = range_max
        self.get_time_stamp = get_time_stamp
