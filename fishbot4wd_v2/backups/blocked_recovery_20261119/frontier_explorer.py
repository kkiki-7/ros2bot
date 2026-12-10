"""Select frontier goals; require an explicit service call before navigation."""
import json
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener, TransformException

from .frontiers import find_frontiers


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__("fishbot_frontier_explorer")
        self.declare_parameter("max_run_seconds", 20.0)
        self.declare_parameter("goal_timeout_seconds", 45.0)
        self.enabled = False
        self.grid = None
        self.map_time = 0
        self.started = 0
        self.goal_started = 0
        self.goal_handle = None
        self.cancel_pending = False
        self.cancel_started = 0.0
        self.pending = False
        self.start_pending = False
        self.blacklist = []
        self.current_goal = None
        self.candidates = []
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.action = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.gate = self.create_client(SetBool, "/autonomy/enable_motion")
        self.status_pub = self.create_publisher(String, "/autonomy/exploration_status", 10)
        self.create_subscription(OccupancyGrid, "/map", self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(SetBool, "/autonomy/explore", self.on_enable)
        self.create_timer(2.0, self.tick)

    def on_map(self, message):
        self.grid = message
        self.map_time = time.monotonic()

    def report(self, state, **kwargs):
        self.status_pub.publish(String(data=json.dumps({"state": state, "enabled": self.enabled,
                                                       "candidate_count": len(self.candidates), **kwargs})))

    def stop(self, reason):
        self.enabled = self.start_pending = False
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        if self.gate.service_is_ready():
            self.gate.call_async(SetBool.Request(data=False))
        self.report(reason)

    def on_enable(self, request, response):
        if not request.data:
            self.stop("stopped_by_user")
            response.success, response.message = True, "stopping exploration and motion"
            return response
        if self.enabled or self.start_pending or self.pending or self.goal_handle is not None:
            response.success, response.message = False, "already running or previous goal still cancelling"
            return response
        if self.grid is None or time.monotonic()-self.map_time > 5:
            response.success, response.message = False, "no fresh map"
            return response
        if not self.action.server_is_ready() or not self.gate.service_is_ready():
            response.success, response.message = False, "navigation or motion gate unavailable"
            return response
        self.start_pending = True
        future = self.gate.call_async(SetBool.Request(data=True))
        future.add_done_callback(self.gate_enabled)
        response.success, response.message = True, "start requested; check /autonomy/exploration_status"
        return response

    def gate_enabled(self, future):
        try:
            result = future.result()
            if self.start_pending and result.success:
                self.enabled = True
                self.started = time.monotonic()
                self.report("started")
            else:
                self.stop("motion_gate_refused_start")
        except Exception as exc:
            self.stop("motion_gate_error")
            self.get_logger().error(str(exc))
        finally:
            self.start_pending = False

    def pose(self):
        tf = self.buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
        return tf.transform.translation.x, tf.transform.translation.y

    def tick(self):
        if self.enabled and time.monotonic()-self.started > self.get_parameter("max_run_seconds").value:
            self.stop("time_budget_finished")
            return
        if self.grid is None or time.monotonic()-self.map_time > 5:
            if self.enabled:
                self.stop("map_stale")
            return
        if not self.enabled:
            self.report("ready_disabled", next_goal=self.candidates[0] if self.candidates else None)
            return
        try:
            position = self.pose()
        except TransformException as exc:
            self.get_logger().warning(f"Stopping exploration: map transform unavailable: {exc}")
            self.stop("map_tf_missing")
            return
        # Frontier selection is needed only between goals. Recomputing it while
        # Nav2 drives blocks this node's TF/action callbacks on larger maps.
        if self.enabled and (self.goal_handle is not None or self.pending):
            if time.monotonic()-self.goal_started > self.get_parameter("goal_timeout_seconds").value:
                if self.goal_handle is None:
                    self.stop("goal_response_timeout")
                elif not self.cancel_pending:
                    # Wait for the cancelled action's result before choosing
                    # another goal. The overall run timer keeps counting.
                    self.cancel_pending = True
                    self.cancel_started = time.monotonic()
                    self.goal_handle.cancel_goal_async()
                    self.report("goal_timeout_cancelling")
                elif time.monotonic()-self.cancel_started > 5.0:
                    self.stop("goal_cancel_timeout")
            return
        grid = self.grid
        q = grid.info.origin.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        self.candidates = find_frontiers(grid.data, grid.info.width, grid.info.height,
                                        grid.info.resolution,
                                        (grid.info.origin.position.x, grid.info.origin.position.y, yaw),
                                        position, self.blacklist)
        if not self.candidates:
            self.stop("no_reachable_frontiers")
            return
        self.current_goal = self.candidates[0]
        target = PoseStamped()
        target.header.frame_id = "map"
        target.header.stamp = self.get_clock().now().to_msg()
        target.pose.position.x = self.current_goal["x"]
        target.pose.position.y = self.current_goal["y"]
        target.pose.orientation.z = math.sin(self.current_goal["yaw"]/2)
        target.pose.orientation.w = math.cos(self.current_goal["yaw"]/2)
        self.pending = True
        self.goal_started = time.monotonic()
        self.action.send_goal_async(NavigateToPose.Goal(pose=target)).add_done_callback(self.goal_sent)
        self.report("navigating", goal=self.current_goal)

    def goal_sent(self, future):
        self.pending = False
        try:
            handle = future.result()
        except Exception as exc:
            self.stop("goal_send_error")
            self.get_logger().error(str(exc))
            return
        if not handle.accepted:
            self.blacklist.append((self.current_goal["x"],self.current_goal["y"]))
            self.report("goal_rejected")
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.goal_finished)
        if not self.enabled:
            handle.cancel_goal_async()

    def goal_finished(self, future):
        self.goal_handle = None
        self.cancel_pending = False
        try:
            status = future.result().status
        except Exception as exc:
            self.stop("goal_result_error")
            self.get_logger().error(str(exc))
            return
        if self.enabled and status != GoalStatus.STATUS_SUCCEEDED:
            self.blacklist.append((self.current_goal["x"],self.current_goal["y"]))
        self.report("goal_finished", result_status=status)


def main():
    rclpy.init()
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop("node_shutdown")
        deadline = time.monotonic()+0.5
        while time.monotonic()<deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_node()
        rclpy.shutdown()
