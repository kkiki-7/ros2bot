"""Read-only inspection of reachable known space around the robot."""
import json
import math
import time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from tf2_ros import Buffer, TransformListener
from fishbot_autonomy.frontiers import inflate, find_frontiers

rclpy.init()
node = Node("fishbot_exploration_space_inspector")
maps=[]
buffer=Buffer()
listener=TransformListener(buffer,node)
node.create_subscription(OccupancyGrid,"/map",maps.append,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
end=time.monotonic()+4
while time.monotonic()<end:
    rclpy.spin_once(node,timeout_sec=.05)
grid=maps[-1]
tf=buffer.lookup_transform("map","base_footprint",rclpy.time.Time())
robot=(tf.transform.translation.x,tf.transform.translation.y)
q=grid.info.origin.orientation
yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
origin=(grid.info.origin.position.x,grid.info.origin.position.y,yaw)
data=np.asarray(grid.data).reshape(grid.info.height,grid.info.width)
free=(data>=0)&(data<=20)
safe=free & ~inflate(data>=50,.235/grid.info.resolution) & ~inflate(~free,.18/grid.info.resolution)
ys,xs=np.nonzero(safe)
coords=[(origin[0]+(x+.5)*grid.info.resolution,origin[1]+(y+.5)*grid.info.resolution) for y,x in zip(ys,xs)]
print(json.dumps(dict(robot=robot,origin=origin,safe_count=len(coords),
                     safe_cells=coords,goals=find_frontiers(grid.data,grid.info.width,grid.info.height,grid.info.resolution,origin,robot)),indent=2))
Path("/tmp/exploration_grid.json").write_text(json.dumps(dict(data=list(grid.data),width=grid.info.width,height=grid.info.height,resolution=grid.info.resolution,origin=origin,robot=robot)))
node.destroy_node()
rclpy.shutdown()
