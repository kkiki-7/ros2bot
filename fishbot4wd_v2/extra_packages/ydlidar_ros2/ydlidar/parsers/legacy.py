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

from .base import BaseLidarParser, ScanData


class LidarM1C1Parser(BaseLidarParser):
    def __init__(self):
        super().__init__()
        self.scan_start_time = None  # 扫描开始时间戳

    def check_is_header_frame(self, frame):
        if not frame or len(frame) < 4:
            return False
        return frame[2:4] == b'\x01\x01'

    def add_frame_data(self, frame):
        if not self._has_complete_samples(frame):
            return
        lsn = frame[3]
        fsa = struct.unpack('<H', frame[4:6])[0]
        lsa = struct.unpack('<H', frame[6:8])[0]
        start_angle = (fsa >> 1) / 64.0
        end_angle = (lsa >> 1) / 64.0
        for i in range(1, lsn + 1):
            if lsn == 1:
                angle = start_angle
            else:
                angle = (end_angle - start_angle) / (lsn - 1) * (i - 1) + start_angle
            start_index = 8 + i * 2
            end_index = start_index + 2
            distance_raw = struct.unpack('<H', frame[start_index:end_index])[0]
            distance = distance_raw / 4 / 1000.0
            if distance == 0:
                angle_correct = 0
            else:
                angle_correct = math.atan(19.16 * (distance_raw - 90.0) / (90.15 * distance_raw))
            angle = angle - angle_correct
            if i == 1:
                start_angle = angle
            if i == lsn:
                end_angle = angle
            self.scan_data_buffer.append(ScanData(angle, distance, 0))


class LidarX2Parser(BaseLidarParser):
    def add_frame_data(self, frame):
        if not self._has_complete_samples(frame):
            return
        lsn = frame[3]
        fsa = struct.unpack('<H', frame[4:6])[0]
        lsa = struct.unpack('<H', frame[6:8])[0]
        start_angle = (fsa >> 1) / 64.0
        end_angle = (lsa >> 1) / 64.0
        for i in range(1, lsn + 1):
            if lsn == 1:
                angle = start_angle
            else:
                angle = (end_angle - start_angle) / (lsn - 1) * (i - 1) + start_angle
            start_index = 8 + i * 2
            end_index = start_index + 2
            distance_raw = struct.unpack('<H', frame[start_index:end_index])[0]
            distance = distance_raw / 4 / 1000.0
            if distance == 0:
                angle_correct = 0
            else:
                angle_correct = math.atan(21.8 * (-distance_raw + 155.3) / (155.3 * distance_raw))
            angle = angle + angle_correct
            if i == 1:
                start_angle = angle
            if i == lsn:
                end_angle = angle
            self.scan_data_buffer.append(ScanData(angle, distance, 0))


class LidarX2NParser(BaseLidarParser):
    def add_frame_data(self, frame):
        if not self._has_complete_samples(frame):
            return
        lsn = frame[3]
        if frame[2] & 0x01 == 0x00:
            pass  # 普通点云包
        elif frame[2] & 0x01 == 0x01 and frame[3] == 0x01:
            pass  # 头包
        else:
            return  # 其他包，扔掉

        fsa = struct.unpack('<H', frame[4:6])[0]
        lsa = struct.unpack('<H', frame[6:8])[0]
        FirstSampleAngle = fsa >> 1
        LastSampleAngle = lsa >> 1

        if lsn == 1:
            IntervalSampleAngle = 0.0
        else:
            if LastSampleAngle < FirstSampleAngle:
                if (FirstSampleAngle > 270 * 64) and (LastSampleAngle < 90 * 64):
                    IntervalSampleAngle = float((360 * 64 + LastSampleAngle - FirstSampleAngle) / (lsn - 1))
                else:
                    IntervalSampleAngle = float((LastSampleAngle - FirstSampleAngle) / (lsn - 1))
            else:
                IntervalSampleAngle = float((LastSampleAngle - FirstSampleAngle) / (lsn - 1))

        for nodeIndex in range(lsn):
            sampleAngle = IntervalSampleAngle * nodeIndex
            start_index = 10 + nodeIndex * 2
            end_index = start_index + 2
            distance_raw = struct.unpack('<H', frame[start_index:end_index])[0]
            qual = ((0xfc | (distance_raw & 0x0003)) << 2)
            distance = distance_raw / 4000.0

            if distance_raw == 0:
                correctAngle = 0
            else:
                dist_mm = distance_raw / 4.0
                if dist_mm > 0:
                    offset = (21.8 * (155.3 - dist_mm)) / 155.3
                    angle_correction_rad = math.atan(offset / dist_mm)
                    correctAngle = int(angle_correction_rad * (180.0 / math.pi) * 64)
                else:
                    correctAngle = 0

            totalAngle = FirstSampleAngle + sampleAngle + correctAngle
            if totalAngle < 0:
                totalAngle += 23040
            elif totalAngle > 23040:
                totalAngle -= 23040

            angle = totalAngle / 64.0
            self.scan_data_buffer.append(ScanData(angle, distance, qual))
