"""Send one open-space goal to Nav2 and relay its velocity while it owns motion."""

import math
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient


class Nav2Transit:
    def __init__(self, node):
        self.node = node
        self.client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
        self.subscription = node.create_subscription(Twist, '/nav2/cmd_vel', self.receive_velocity, 10)
        self.velocity = Twist()
        self.velocity_received = 0.0
        self.request = None
        self.goal = None
        self.result = None

    @property
    def active(self):
        return self.result is not None and not self.result.done()

    def receive_velocity(self, message):
        if self.active:
            self.velocity = message
            self.velocity_received = time.monotonic()

    def current_velocity(self):
        if self.active and time.monotonic() - self.velocity_received < 0.35:
            return self.velocity
        return Twist()

    def arrived(self, target):
        if self.request is None:
            if not self.client.server_is_ready():
                return False
            x, y, yaw = target
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'workcell'
            goal.pose.header.stamp = self.node.get_clock().now().to_msg()
            goal.pose.pose.position.x = float(x)
            goal.pose.pose.position.y = float(y)
            goal.pose.pose.orientation.z = math.sin(yaw / 2)
            goal.pose.pose.orientation.w = math.cos(yaw / 2)
            self.request = self.client.send_goal_async(goal)
            print('Nav2 goal:', target, flush=True)
        if self.goal is None:
            if not self.request.done():
                return False
            self.goal = self.request.result()
            if not self.goal.accepted:
                raise RuntimeError(f'Nav2 refused transit goal {target}')
            self.result = self.goal.get_result_async()
        if not self.result.done():
            return False
        reply = self.result.result()
        if reply.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'Nav2 transit failed: status={reply.status}, '
                               f'error={reply.result.error_code} {reply.result.error_msg}')
        return True

    def cancel(self):
        if self.active:
            self.goal.cancel_goal_async()
