"""Publish OccupancyGrid cells as an RGB PointCloud2 for RViz map rendering."""
import math
import struct

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2, PointField


class MapCloud(Node):
    def __init__(self):
        super().__init__("fishbot_map_cloud")
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(PointCloud2, "/map_cloud", qos)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, qos)

    def on_map(self, grid):
        width, height = grid.info.width, grid.info.height
        resolution = grid.info.resolution
        origin_x = grid.info.origin.position.x
        origin_y = grid.info.origin.position.y
        q = grid.info.origin.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(yaw), math.sin(yaw)
        data = bytearray()
        for index, occupancy in enumerate(grid.data):
            if occupancy < 0:
                continue
            row, col = divmod(index, width)
            mx, my = (col + 0.5) * resolution, (row + 0.5) * resolution
            x, y = origin_x + c * mx - s * my, origin_y + s * mx + c * my
            gray = 245 if occupancy <= 20 else max(15, 245 - round(occupancy * 2.3))
            rgb = (gray << 16) | (gray << 8) | gray
            data.extend(struct.pack("<fffI", x, y, 0.01, rgb))

        message = PointCloud2()
        message.header = grid.header
        message.header.frame_id = "map"
        message.height = 1
        message.width = len(data) // 16
        message.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="rgb", offset=12, datatype=PointField.UINT32, count=1),
        ]
        message.is_bigendian = False
        message.point_step = 16
        message.row_step = message.point_step * message.width
        message.data = data
        message.is_dense = True
        self.publisher.publish(message)


def main():
    rclpy.init()
    node = MapCloud()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
