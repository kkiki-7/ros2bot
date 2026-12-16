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
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
import struct
import socket
import select
import threading
import math
import numpy as np
from functools import reduce
import time
import serial

from enum import Enum
from ydlidar.x2k_stream import X2KStreamFramer

class LidarType(Enum):
    LIDAR_TYPE_UNKNOWN = 0
    LIDAR_TYPE_X2 = 1
    LIDAR_TYPE_X2K = 2
    LIDAR_TYPE_X2N = 3
    LIDAR_TYPE_T4B = 4
    LIDAR_TYPE_M1C1 = 5
    LIDAR_TYPE_F2 = 6
    LIDAR_TYPE_MAX = 7


class ScanData:
    def __init__(self, angle, distance, intensity):
        self.angle = angle
        self.distance = distance
        self.intensity = intensity
        self.is_valid = True

class LidarM1C1Parser:
    def __init__(self):
        self.data_buffer = bytearray()
        self.scan_callback = None
        self.scan_data_buffer = []
        self.frame_id = 'laser_frame'
        self.angle_offset = -math.pi
        self.range_min = 0.01
        self.range_max = 16.0
        self.get_time_stamp = None  # 用于获取时间戳的函数
        self.scan_start_time = None  # 扫描开始时间戳

    def check_frame_checksum(self, frame):
        if(len(frame) < 10):
            return False
        check_data = frame[0:8] + frame[10:]
        if len(check_data) % 2 != 0:
            check_data += b'\x00'
                
        checksum = 0
        for i in range(0, len(check_data), 2):
            word = struct.unpack('<H', check_data[i:i+2])[0]
            checksum ^= word
            
        return checksum == struct.unpack('<H', frame[8:10])[0]

    def check_is_header_frame(self, frame):
        if frame[2:4]==b'\x01\x01':
            return True
        else:
            return False

    def put_raw_frame(self, frame):
        if not self.check_frame_checksum(frame):
            return
        if self.check_is_header_frame(frame):
            self.frame_data_to_scan()
            self.scan_data_buffer.clear()
        self.add_frame_data(frame)
    

    def add_frame_data(self, frame):
        # self.data_buffer.extend(frame)
        lsn = frame[3]
        fsa = struct.unpack('<H', frame[4:6])[0]
        lsa = struct.unpack('<H', frame[6:8])[0]
        start_angle = (fsa >> 1) / 64.0
        end_angle = (lsa >> 1) / 64.0
        # print(f"点云数量:{lsn}, 起始角度:{start_angle}, 结束角度:{end_angle}")
        for i in range(1,lsn+1):
            if lsn==1:
                angle = start_angle
            else:
                angle = (end_angle-start_angle)/(lsn-1)*(i-1) + start_angle
            start_index = 8+i*2
            end_index = start_index + 2
            distance_raw =  struct.unpack('<H', frame[start_index:end_index])[0]
            distance = distance_raw/4/1000.0
            if distance ==0:
                angle_correct = 0
            else:
                angle_correct = math.atan(19.16*(distance_raw-90.0)/(90.15*distance_raw))
            angle = angle - angle_correct
            if i==1:
                start_angle = angle
            if i==lsn:
                end_angle = angle
            # print(f"角度{i}:{angle}, 距离:{distance}, 起始索引:{start_index}, 结束索引:{end_index},数据:{frame[start_index:end_index].hex()}")
            # intensity = angle
            self.scan_data_buffer.append(ScanData(angle, distance, 0))
        # print(f"修正后：点云数量:{lsn}, 起始角度:{start_angle}, 结束角度:{end_angle}")

    def frame_data_to_scan(self):
        # print(f"点云数量:{len(self.scan_data_buffer)}")
        if len(self.scan_data_buffer) == 0:
            return
        
        # 创建 LaserScan 消息
        scan_msg = LaserScan()
        scan_msg.header.frame_id = self.frame_id
        if self.get_time_stamp is not None:
            scan_msg.header.stamp = self.get_time_stamp()
        scan_msg.range_min = float(self.range_min)
        scan_msg.range_max = float(self.range_max)
        
        # 按角度排序数据
        sorted_data = sorted(self.scan_data_buffer, key=lambda x: x.angle)
        
        # 提取角度（转换为弧度）
        angles_rad = [math.radians(point.angle) for point in sorted_data]
        
        if len(angles_rad) == 0:
            return
        
        # 计算角度范围
        angle_min = min(angles_rad)
        angle_max = max(angles_rad)
        angle_span = angle_max - angle_min
        
        # 计算期望的角度增量
        # 如果数据点足够多，使用实际数据点的平均间隔
        # 否则使用一个合理的默认值（例如 0.25 度）
        if len(angles_rad) > 1:
            # 计算相邻角度差的平均值
            angle_diffs = []
            for i in range(len(angles_rad) - 1):
                diff = angles_rad[i + 1] - angles_rad[i]
                # 处理角度跨越 0 度的情况（例如从 359 度到 1 度）
                if diff < 0:
                    diff += 2 * math.pi
                if diff > 0:  # 忽略重复的角度
                    angle_diffs.append(diff)
            
            if len(angle_diffs) > 0:
                # 使用中位数作为角度增量，更抗异常值
                angle_diffs.sort()
                median_diff = angle_diffs[len(angle_diffs) // 2]
                # 如果角度跨度很大（接近 2π），使用更小的增量以获得更好的分辨率
                if angle_span > math.pi:
                    angle_increment = min(median_diff, math.radians(0.5))  # 最多 0.5 度
                else:
                    angle_increment = median_diff
            else:
                # 如果无法计算增量（所有角度相同），使用角度跨度除以点数
                if angle_span > 0:
                    angle_increment = angle_span / max(1, len(angles_rad) - 1)
                else:
                    # 所有角度相同，使用默认值
                    angle_increment = math.radians(0.25)  # 默认 0.25 度
        else:
            angle_increment = math.radians(0.25)  # 默认 0.25 度
        
        # 确保 angle_increment 不为 0，防止除零错误
        if angle_increment <= 0:
            angle_increment = math.radians(0.25)  # 默认 0.25 度
        
        # 创建均匀的角度网格
        # 计算需要的点数
        if angle_span > 0:
            num_points = int(angle_span / angle_increment) + 1
            if num_points > 10000:  # 限制最大点数，防止内存问题
                angle_increment = angle_span / 10000
                num_points = 10001
        else:
            # 所有角度相同，只有一个点
            num_points = 1
        
        # 创建索引到数据的映射（使用索引避免浮点数精度问题）
        index_to_data = {}
        for point in sorted_data:
            angle_rad = math.radians(point.angle)
            # 将角度映射到最近的网格点索引
            grid_index = int(round((angle_rad - angle_min) / angle_increment))
            # 确保索引在有效范围内
            grid_index = max(0, min(grid_index, num_points - 1))
            
            # 如果该网格点还没有数据，或者当前数据更接近，则更新
            if grid_index not in index_to_data:
                index_to_data[grid_index] = {
                    'distance': point.distance,
                    'intensity': point.intensity,
                    'angle': angle_rad
                }
            else:
                # 如果已有数据，选择更接近网格点的数据
                grid_angle = angle_min + grid_index * angle_increment
                existing_angle = index_to_data[grid_index]['angle']
                if abs(angle_rad - grid_angle) < abs(existing_angle - grid_angle):
                    index_to_data[grid_index] = {
                        'distance': point.distance,
                        'intensity': point.intensity,
                        'angle': angle_rad
                    }
        
        # 填充 ranges 和 intensities 数组
        ranges = []
        intensities = []
        for i in range(num_points):
            if i in index_to_data:
                data = index_to_data[i]
                distance = data['distance']
                # 检查距离是否在有效范围内
                if self.range_min <= distance <= self.range_max:
                    ranges.append(float(distance))
                else:
                    ranges.append(float('inf'))  # 无效距离
                intensities.append(float(data['intensity']))
            else:
                # 缺失的角度，使用 inf 表示无效数据
                ranges.append(float('inf'))
                intensities.append(0.0)
        
        # 设置角度参数
        scan_msg.angle_min = angle_min+self.angle_offset
        scan_msg.angle_max = angle_min + (num_points - 1) * angle_increment+self.angle_offset
        scan_msg.angle_increment = angle_increment
        scan_msg.time_increment = 0.0
        scan_msg.scan_time = 0.1
        scan_msg.ranges = ranges
        scan_msg.intensities = intensities
        
        # 如果有回调函数，调用它传递 LaserScan 消息
        if self.scan_callback is not None:
            self.scan_callback(scan_msg)
        return

    def add_scan_callback(self, callback):
        self.scan_callback = callback
    
    def set_scan_params(self, frame_id, range_min, range_max, get_time_stamp):
        """设置 LaserScan 消息的参数"""
        self.frame_id = frame_id
        self.range_min = range_min
        self.range_max = range_max
        self.get_time_stamp = get_time_stamp

class LidarX2Parser:
    def __init__(self):
        self.data_buffer = bytearray()
        self.scan_callback = None
        self.scan_data_buffer = []
        self.frame_id = 'laser_frame'
        self.angle_offset = -math.pi
        self.range_min = 0.01
        self.range_max = 16.0
        self.get_time_stamp = None  # 用于获取时间戳的函数

    def check_frame_checksum(self, frame):
        if(len(frame) < 10):
            return False
        check_data = frame[0:8] + frame[10:]
        if len(check_data) % 2 != 0:
            check_data += b'\x00'
                
        checksum = 0
        for i in range(0, len(check_data), 2):
            word = struct.unpack('<H', check_data[i:i+2])[0]
            checksum ^= word
            
        return checksum == struct.unpack('<H', frame[8:10])[0]

    def check_is_header_frame(self, frame):
        if frame[2]&0x01==0x01 and frame[3]==0x01:
            return True
        else:
            return False

    def put_raw_frame(self, frame):
        # print(frame.hex())
        if not self.check_frame_checksum(frame):
            return
        if self.check_is_header_frame(frame):
            self.frame_data_to_scan()
            self.scan_data_buffer.clear()
        self.add_frame_data(frame)
    

    def add_frame_data(self, frame):
        # self.data_buffer.extend(frame)
        lsn = frame[3]
        fsa = struct.unpack('<H', frame[4:6])[0]
        lsa = struct.unpack('<H', frame[6:8])[0]
        start_angle = (fsa >> 1) / 64.0
        end_angle = (lsa >> 1) / 64.0
        # print(f"点云数量:{lsn}, 起始角度:{start_angle}, 结束角度:{end_angle}")
        for i in range(1,lsn+1):
            if lsn==1:
                angle = start_angle
            else:
                angle = (end_angle-start_angle)/(lsn-1)*(i-1) + start_angle
            start_index = 8+i*2
            end_index = start_index + 2
            distance_raw =  struct.unpack('<H', frame[start_index:end_index])[0]
            distance = distance_raw/4/1000.0
            if distance ==0:
                angle_correct = 0
            else:
                angle_correct = math.atan(21.8*(-distance_raw+155.3)/(155.3*distance_raw))
            angle = angle + angle_correct
            if i==1:
                start_angle = angle
            if i==lsn:
                end_angle = angle
            # print(f"角度{i}:{angle}, 距离:{distance}, 起始索引:{start_index}, 结束索引:{end_index},数据:{frame[start_index:end_index].hex()}")
            intensity = 0
            self.scan_data_buffer.append(ScanData(angle, distance, intensity))
        # print(f"修正后：点云数量:{lsn}, 起始角度:{start_angle}, 结束角度:{end_angle}")

    def frame_data_to_scan(self):
        # print(f"点云数量:{len(self.scan_data_buffer)}")
        if len(self.scan_data_buffer) == 0:
            return
        
        # 创建 LaserScan 消息
        scan_msg = LaserScan()
        scan_msg.header.frame_id = self.frame_id
        if self.get_time_stamp is not None:
            scan_msg.header.stamp = self.get_time_stamp()
        scan_msg.range_min = float(self.range_min)
        scan_msg.range_max = float(self.range_max)
        
        # 按角度排序数据
        sorted_data = sorted(self.scan_data_buffer, key=lambda x: x.angle)
        
        # 提取角度（转换为弧度）
        angles_rad = [math.radians(point.angle) for point in sorted_data]
        
        if len(angles_rad) == 0:
            return
        
        # 计算角度范围
        angle_min = min(angles_rad)
        angle_max = max(angles_rad)
        angle_span = angle_max - angle_min
        
        # 计算期望的角度增量
        # 如果数据点足够多，使用实际数据点的平均间隔
        # 否则使用一个合理的默认值（例如 0.25 度）
        if len(angles_rad) > 1:
            # 计算相邻角度差的平均值
            angle_diffs = []
            for i in range(len(angles_rad) - 1):
                diff = angles_rad[i + 1] - angles_rad[i]
                # 处理角度跨越 0 度的情况（例如从 359 度到 1 度）
                if diff < 0:
                    diff += 2 * math.pi
                if diff > 0:  # 忽略重复的角度
                    angle_diffs.append(diff)
            
            if len(angle_diffs) > 0:
                # 使用中位数作为角度增量，更抗异常值
                angle_diffs.sort()
                median_diff = angle_diffs[len(angle_diffs) // 2]
                # 如果角度跨度很大（接近 2π），使用更小的增量以获得更好的分辨率
                if angle_span > math.pi:
                    angle_increment = min(median_diff, math.radians(0.5))  # 最多 0.5 度
                else:
                    angle_increment = median_diff
            else:
                # 如果无法计算增量（所有角度相同），使用角度跨度除以点数
                if angle_span > 0:
                    angle_increment = angle_span / max(1, len(angles_rad) - 1)
                else:
                    # 所有角度相同，使用默认值
                    angle_increment = math.radians(0.25)  # 默认 0.25 度
        else:
            angle_increment = math.radians(0.25)  # 默认 0.25 度
        
        # 确保 angle_increment 不为 0，防止除零错误
        if angle_increment <= 0:
            angle_increment = math.radians(0.25)  # 默认 0.25 度
        
        # 创建均匀的角度网格
        # 计算需要的点数
        if angle_span > 0:
            num_points = int(angle_span / angle_increment) + 1
            if num_points > 10000:  # 限制最大点数，防止内存问题
                angle_increment = angle_span / 10000
                num_points = 10001
        else:
            # 所有角度相同，只有一个点
            num_points = 1
        
        # 创建索引到数据的映射（使用索引避免浮点数精度问题）
        index_to_data = {}
        for point in sorted_data:
            angle_rad = math.radians(point.angle)
            # 将角度映射到最近的网格点索引
            grid_index = int(round((angle_rad - angle_min) / angle_increment))
            # 确保索引在有效范围内
            grid_index = max(0, min(grid_index, num_points - 1))
            
            # 如果该网格点还没有数据，或者当前数据更接近，则更新
            if grid_index not in index_to_data:
                index_to_data[grid_index] = {
                    'distance': point.distance,
                    'intensity': point.intensity,
                    'angle': angle_rad
                }
            else:
                # 如果已有数据，选择更接近网格点的数据
                grid_angle = angle_min + grid_index * angle_increment
                existing_angle = index_to_data[grid_index]['angle']
                if abs(angle_rad - grid_angle) < abs(existing_angle - grid_angle):
                    index_to_data[grid_index] = {
                        'distance': point.distance,
                        'intensity': point.intensity,
                        'angle': angle_rad
                    }
        
        # 填充 ranges 和 intensities 数组
        ranges = []
        intensities = []
        for i in range(num_points):
            if i in index_to_data:
                data = index_to_data[i]
                distance = data['distance']
                # 检查距离是否在有效范围内
                if self.range_min <= distance <= self.range_max:
                    ranges.append(float(distance))
                else:
                    ranges.append(float('inf'))  # 无效距离
                intensities.append(float(data['intensity']))
            else:
                # 缺失的角度，使用 inf 表示无效数据
                ranges.append(float('inf'))
                intensities.append(0.0)
        
        # 设置角度参数
        scan_msg.angle_min = angle_min+self.angle_offset
        scan_msg.angle_max = angle_min + (num_points - 1) * angle_increment+self.angle_offset
        scan_msg.angle_increment = angle_increment
        scan_msg.time_increment = 0.0
        scan_msg.scan_time = 0.1
        scan_msg.ranges = ranges
        scan_msg.intensities = intensities
        
        # 如果有回调函数，调用它传递 LaserScan 消息
        if self.scan_callback is not None:
            self.scan_callback(scan_msg)
        return

    def add_scan_callback(self, callback):
        self.scan_callback = callback
    
    def set_scan_params(self, frame_id, range_min, range_max, get_time_stamp):
        """设置 LaserScan 消息的参数"""
        self.frame_id = frame_id
        self.range_min = range_min
        self.range_max = range_max
        self.get_time_stamp = get_time_stamp




class LidarX2NParser:
    def __init__(self):
        self.data_buffer = bytearray()
        self.scan_callback = None
        self.scan_data_buffer = []
        self.frame_id = 'laser_frame'
        self.angle_offset = -math.pi
        self.range_min = 0.01
        self.range_max = 16.0
        self.get_time_stamp = None  # 用于获取时间戳的函数

    def check_frame_checksum(self, frame):
        if(len(frame) < 10):
            return False
        check_data = frame[0:8] + frame[10:]
        if len(check_data) % 2 != 0:
            check_data += b'\x00'
                
        checksum = 0
        for i in range(0, len(check_data), 2):
            word = struct.unpack('<H', check_data[i:i+2])[0]
            checksum ^= word
            
        return checksum == struct.unpack('<H', frame[8:10])[0]

    def check_is_header_frame(self, frame):
        if frame[2]&0x01==0x01 and frame[3]==0x01:
            return True
        else:
            return False

    def put_raw_frame(self, frame):
        if not self.check_frame_checksum(frame):
            return
        if self.check_is_header_frame(frame):
            self.frame_data_to_scan()
            self.scan_data_buffer.clear()
        self.add_frame_data(frame)
    

    def add_frame_data(self, frame):
        # self.data_buffer.extend(frame)
        # print(f"frame:{frame.hex()}")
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
            qual = ((0xfc | (distance_raw & 0x0003)) << 2)
            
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
        # print(f"点云数量:{len(self.scan_data_buffer)}")
        # for idx, data in enumerate(self.scan_data_buffer):
        #     print(f"索引{idx}: 角度:{data.angle}, 距离:{data.distance}, 强度:{data.intensity}")
            
        if len(self.scan_data_buffer) == 0:
            return
        
        # 创建 LaserScan 消息
        scan_msg = LaserScan()
        scan_msg.header.frame_id = self.frame_id
        if self.get_time_stamp is not None:
            scan_msg.header.stamp = self.get_time_stamp()
        scan_msg.range_min = float(self.range_min)
        scan_msg.range_max = float(self.range_max)
        
        # 按角度排序数据
        sorted_data = sorted(self.scan_data_buffer, key=lambda x: x.angle)
        
        # 提取角度（转换为弧度）
        angles_rad = [math.radians(point.angle) for point in sorted_data]
        
        if len(angles_rad) == 0:
            return
        
        # 计算角度范围
        angle_min = min(angles_rad)
        angle_max = max(angles_rad)
        angle_span = angle_max - angle_min
        
        # 计算期望的角度增量
        # 如果数据点足够多，使用实际数据点的平均间隔
        # 否则使用一个合理的默认值（例如 0.25 度）
        if len(angles_rad) > 1:
            # 计算相邻角度差的平均值
            angle_diffs = []
            for i in range(len(angles_rad) - 1):
                diff = angles_rad[i + 1] - angles_rad[i]
                # 处理角度跨越 0 度的情况（例如从 359 度到 1 度）
                if diff < 0:
                    diff += 2 * math.pi
                if diff > 0:  # 忽略重复的角度
                    angle_diffs.append(diff)
            
            if len(angle_diffs) > 0:
                # 使用中位数作为角度增量，更抗异常值
                angle_diffs.sort()
                median_diff = angle_diffs[len(angle_diffs) // 2]
                # 如果角度跨度很大（接近 2π），使用更小的增量以获得更好的分辨率
                if angle_span > math.pi:
                    angle_increment = min(median_diff, math.radians(0.5))  # 最多 0.5 度
                else:
                    angle_increment = median_diff
            else:
                # 如果无法计算增量（所有角度相同），使用角度跨度除以点数
                if angle_span > 0:
                    angle_increment = angle_span / max(1, len(angles_rad) - 1)
                else:
                    # 所有角度相同，使用默认值
                    angle_increment = math.radians(0.25)  # 默认 0.25 度
        else:
            angle_increment = math.radians(0.25)  # 默认 0.25 度
        
        # 确保 angle_increment 不为 0，防止除零错误
        if angle_increment <= 0:
            angle_increment = math.radians(0.25)  # 默认 0.25 度
        
        # 创建均匀的角度网格
        # 计算需要的点数
        if angle_span > 0:
            num_points = int(angle_span / angle_increment) + 1
            if num_points > 10000:  # 限制最大点数，防止内存问题
                angle_increment = angle_span / 10000
                num_points = 10001
        else:
            # 所有角度相同，只有一个点
            num_points = 1
        
        # 创建索引到数据的映射（使用索引避免浮点数精度问题）
        index_to_data = {}
        for point in sorted_data:
            # print(f"角度:{point.angle}, 距离:{point.distance}, 强度:{point.intensity}")
            angle_rad = math.radians(point.angle)
            # 将角度映射到最近的网格点索引
            grid_index = int(round((angle_rad - angle_min) / angle_increment))
            # 确保索引在有效范围内
            grid_index = max(0, min(grid_index, num_points - 1))
            
            # 如果该网格点还没有数据，或者当前数据更接近，则更新
            if grid_index not in index_to_data:
                index_to_data[grid_index] = {
                    'distance': point.distance,
                    'intensity': point.intensity,
                    'angle': angle_rad
                }
            else:
                # 如果已有数据，选择更接近网格点的数据
                grid_angle = angle_min + grid_index * angle_increment
                existing_angle = index_to_data[grid_index]['angle']
                if abs(angle_rad - grid_angle) < abs(existing_angle - grid_angle):
                    index_to_data[grid_index] = {
                        'distance': point.distance,
                        'intensity': point.intensity,
                        'angle': angle_rad
                    }
        
        # 填充 ranges 和 intensities 数组
        ranges = []
        intensities = []
        for i in range(num_points):
            if i in index_to_data:
                data = index_to_data[i]
                distance = data['distance']
                # 检查距离是否在有效范围内
                if self.range_min <= distance <= self.range_max:
                    ranges.append(float(distance))
                else:
                    ranges.append(float('inf'))  # 无效距离
                intensities.append(float(data['intensity']))
            else:
                # 缺失的角度，使用 inf 表示无效数据
                ranges.append(float('inf'))
                intensities.append(0.0)
        
        # 设置角度参数
        scan_msg.angle_min = angle_min + self.angle_offset
        scan_msg.angle_max = angle_min + (num_points - 1) * angle_increment + self.angle_offset
        scan_msg.angle_increment = angle_increment
        scan_msg.time_increment = 0.0
        scan_msg.scan_time = 0.1
        scan_msg.ranges = ranges
        scan_msg.intensities = intensities
        
        # 如果有回调函数，调用它传递 LaserScan 消息
        if self.scan_callback is not None:
            self.scan_callback(scan_msg)
        return

    def add_scan_callback(self, callback):
        self.scan_callback = callback
    
    def set_scan_params(self, frame_id, range_min, range_max, get_time_stamp):
        """设置 LaserScan 消息的参数"""
        self.frame_id = frame_id
        self.range_min = range_min
        self.range_max = range_max
        self.get_time_stamp = get_time_stamp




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


class LidarX2KParser:
    GRID_POINTS = 720      # 固定输出 720 格（0.5 度）
    MIN_SCAN_POINTS = 50   # 一圈少于此点数不发布
    NOMINAL_PERIOD = 0.086  # 标称周期先验（秒），尚无实测 T 时用于 scan_time
    PERIOD_MIN = 0.05       # 建立周期时接受的 dt 范围（秒）
    PERIOD_MAX = 0.5
    REINIT_STREAK = 5       # 连续这么多次 dt 超窗，认为转速真的变了

    def __init__(self):
        self.data_buffer = bytearray()
        self.scan_callback = None
        self.scan_data_buffer = _PointBuffer()
        self.frame_id = 'laser_frame'
        self.angle_offset = -math.pi
        self.range_min = 0.01
        self.range_max = 16.0
        self.get_time_stamp = None  # 用于获取时间戳的函数
        self.packet_time_ns = None  # 本批数据到达时刻（ns），由节点在喂帧前设置
        self.stamp_latency = 0.02   # 到达延迟补偿（秒），节点参数 stamp_latency
        self.period = None          # 估计的一圈周期 T（秒）
        self._last_hdr = None       # 上一个起始包到达时刻（秒）
        self._end_est = None        # 平滑后的上一圈结束时刻（秒）
        self._synced = False        # 是否已见到第一个起始包（之前的残缺圈丢弃）
        self._out_streak = 0        # 连续 dt 超窗次数
        self._first_dt = None       # 初始周期候选（需两次一致才采纳）
        self._last_stamp_ns = None  # 上一帧时间戳（ns），保证严格递增

    def check_frame_checksum(self, frame):
        if(len(frame) < 10):
            return False
        check_data = frame[0:8] + frame[10:]
        if len(check_data) % 2 != 0:
            check_data += b'\x00'
                
        checksum = 0
        for i in range(0, len(check_data), 2):
            word = struct.unpack('<H', check_data[i:i+2])[0]
            checksum ^= word
            
        return checksum == struct.unpack('<H', frame[8:10])[0]

    def check_is_header_frame(self, frame):
        if frame[2]&0x01==0x01 and frame[3]==0x01:
            return True
        else:
            return False

    def put_raw_frame(self, frame, trusted=False):
        """trusted=True 表示该包已由 X2KStreamFramer 校验过，不再重复校验。"""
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
        # numpy 整包向量化，结果与旧版逐点算法逐位一致
        if not trusted and not X2KStreamFramer.valid_packet(frame):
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

    def add_scan_callback(self, callback):
        self.scan_callback = callback
    
    def set_scan_params(self, frame_id, range_min, range_max, get_time_stamp):
        """设置 LaserScan 消息的参数"""
        self.frame_id = frame_id
        self.range_min = range_min
        self.range_max = range_max
        self.get_time_stamp = get_time_stamp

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

    def destroy_node(self):
        """先让接收线程退出，再销毁节点。"""
        self._rx_stop.set()
        thread = self._rx_thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2.0)
        self._rx_thread = None
        return super().destroy_node()

    def _rx_loop(self):
        """TCP 接收线程：select 等监听/连接 socket（0.2 s 超时），accept、recv、解析、发布都在此完成。"""
        while not self._rx_stop.is_set():
            try:
                socks = []
                conn = self.conn
                if conn is not None:
                    socks.append(conn)
                elif self.protocol_mode is None:
                    socks.append(self.tcp_sock)
                if not socks:
                    # 已确定为 UDP/其他模式：本线程无事可做
                    self._rx_stop.wait(0.2)
                    continue
                readable, _, _ = select.select(socks, [], [], 0.2)
                with self._rx_lock:
                    if self.conn is None:
                        if readable and self.protocol_mode is None:
                            self._accept_connection()
                    else:
                        # 可读（含对端关闭）或超时（用于 5 s 无数据检测）都走同一处理
                        self.process_data()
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
        try:
            if self.conn is None:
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
            self.conn.close()
        self.conn = None
        self.protocol_mode = None
        self.data_buffer.clear()
        self.x2k_stream = X2KStreamFramer()
        self.laser_x2k_parser.scan_data_buffer.clear()
        self.laser_x2k_parser.reset_timing()
        self.get_logger().warning('TCP disconnected; waiting for laser board reconnect')

    def report_transport(self):
        self.get_logger().info(
            f'transport={self.protocol_mode} bytes/3s={self.network_bytes} '
            f'packets/3s={self.valid_packets} '
            f'last_data_age={time.monotonic()-self.last_data_time:.3f}s '
            f'max_receive_gap={self.max_receive_gap:.3f}s')
        self.network_bytes = self.valid_packets = 0
        self.max_receive_gap = 0.0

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


    def parse_frame(self,frame):
        if len(frame) < 4:
            return
        # 连接成功后5s内应该收到雷达类型信息
        if time.time() - self.last_connection_time < 5 and not self.is_receive_laser_type:
            print(f"\r[INFO] 正在探测雷达型号，耗时:{time.time() - self.last_connection_time:.2f}s", end="", flush=True)
            if frame[2] == 0x99:
                self.laser_type = LidarType(frame[3])
                print(f"\n[INFO] 雷达型号: {self.laser_type}")
                self.is_receive_laser_type = True
        elif time.time() - self.last_connection_time > 5 and not self.is_receive_laser_type:
            print(f"\r[INFO] 正在探测雷达型号，耗时:{time.time() - self.last_connection_time:.2f}s", end="", flush=True)
            if (frame[2]&0x01 == 0x01) and (frame[3]&0x01 == 0x01): # X2雷达
                if (len(frame)-10) == 3:
                    self.laser_type = LidarType.LIDAR_TYPE_F2
                    print(f"\n[INFO] 雷达型号: {self.laser_type}")
                    self.is_receive_laser_type = True
                elif (len(frame)-10) == 2:
                    self.laser_type = LidarType.LIDAR_TYPE_X2K
                    print(f"\n[INFO] 雷达型号: {self.laser_type}")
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
    rclpy.spin(node)
    # try:
    #     rclpy.spin(node)
    # except KeyboardInterrupt:
    #     node.get_logger().info("节点关闭")
    # finally:
    #     node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
