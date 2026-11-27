"""Execute one transfer and require action results and plugin state transitions."""
from functools import partial
import sys
import time
from pathlib import Path
import yaml
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from trajectory_msgs.msg import JointTrajectoryPoint
from std_msgs.msg import Empty, String
from .kinematics import JOINTS, TOOL_Z0, b1_waypoints, solve, stow_joints
from .scene import suction_topic


class Transfer(Node):
    def __init__(self):
        super().__init__('ic_tray_pick_place')
        default = str(Path(get_package_share_directory('ic_tray_sim')) / 'config/task.yaml')
        self.declare_parameter('task_config', default)
        with open(self.get_parameter('task_config').value, encoding='utf-8') as f:
            self.cfg = yaml.safe_load(f)
        self.declare_parameter('tray_name', 'tray')
        self.declare_parameter('vision_pickup', False)
        self.declare_parameter('vision_output', '')
        topic = suction_topic(self.get_parameter('tray_name').value)
        self.client = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.attach = self.create_publisher(Empty, topic + '/attach', 10)
        self.detach = self.create_publisher(Empty, topic + '/detach', 10)
        self.state = None
        self.create_subscription(String, topic + '/state', self.on_state,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_state(self, msg):
        self.state = msg.data.lower()
        self.get_logger().info('Suction state: ' + msg.data)

    def wait_future(self, future, timeout):
        end = time.monotonic() + timeout
        while rclpy.ok() and not future.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not future.done():
            raise RuntimeError('Controller timed out')
        return future.result()

    def suction(self, attached):
        desired = 'attached' if attached else 'detached'
        pub = self.attach if attached else self.detach
        deadline = time.monotonic() + 8
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.1)
            if self.state == desired:
                return
            pub.publish(Empty())
        raise RuntimeError('No Gazebo suction state confirmation: ' + desired)

    def move(self, label, *positions):
        self.get_logger().info(label + ': ' + ', '.join(f'{v:.3f}' for v in positions[-1]))
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        goal.goal_tolerance = [JointTolerance(name=name, position=.002 if name == 'lift_joint' else .01) for name in JOINTS]
        goal.goal_time_tolerance.sec = 3
        for i, position in enumerate(positions):
            point = JointTrajectoryPoint(); point.positions = position
            elapsed_ns = (i + 1) * 5_000_000_000 // len(positions)
            point.time_from_start.sec, point.time_from_start.nanosec = divmod(elapsed_ns, 1_000_000_000)
            goal.trajectory.points.append(point)
        handle = self.wait_future(self.client.send_goal_async(goal), 10)
        if not handle or not handle.accepted:
            raise RuntimeError('Trajectory rejected: ' + label)
        result = self.wait_future(handle.get_result_async(), 20)
        if result.status != 4 or result.result.error_code != 0:
            raise RuntimeError(f'Trajectory failed: {label}, status={result.status}, error={result.result.error_code}')

    def place_b1(self, target):
        """Place an attached tray using tool coordinates in the arm frame."""
        station = self.cfg.get('station', 'B1')
        deadline = time.monotonic() + 8
        while self.state is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.1)
        if self.state != 'attached':
            raise RuntimeError(f'{station} requires an already attached tray')
        approach, insert, placement = b1_waypoints(self.cfg, target)
        travel_lift = self.cfg['travel_lift']
        unfold_angles = target.get('unfold_waypoints')
        if unfold_angles is None:
            legacy_unfold = target.get('unfold')
            unfold_angles = [legacy_unfold] if legacy_unfold is not None else []
        unfold = [[travel_lift, *angles] for angles in unfold_angles]
        release_lift = target.get('release_lift')
        for waypoint in unfold:
            self.move(f'{station} unfold', waypoint)
        if release_lift is not None:
            # The lower level needs the entire tray outside the rack before lowering.
            high_approach = [travel_lift, *approach[1:]]
            self.move(f'{station} approach high', high_approach)
        self.move(f'{station} approach', approach)
        self.move(f'{station} insert', *insert)
        if release_lift is None:
            self.move(f'{station} lower', placement)
        self.suction(False)
        if release_lift is None:
            self.move(f'{station} lift tool', insert[-1])
            self.move(f'{station} retreat', approach)
        else:
            raised = [[q[0] + release_lift, *q[1:]] for q in [approach, *insert]]
            self.move(f'{station} lift tool', raised[-1])
            self.move(f'{station} retreat', *reversed(raised[:-1]))
            self.move(f'{station} lift outside rack', high_approach)
        for waypoint in reversed(unfold):
            self.move(f'{station} fold', waypoint)
        if unfold:
            self.move(f'{station} stow empty', stow_joints(self.cfg))
        self.get_logger().info(f'{station} placement complete')

    def run(self):
        if not self.client.wait_for_server(timeout_sec=30):
            raise RuntimeError('Trajectory controller unavailable')
        c = self.cfg
        if c.get('mode') == 'b1_place':
            self.place_b1(c['placement'])
            return
        solve_task = partial(solve, elbow_sign=c.get('elbow_sign', 1))
        p = c['pickup']; t = c['tray']
        gap = c['suction_gap']; travel = TOOL_Z0 + c['travel_lift']
        pick_z = p['surface'] + t['size'][2] + gap
        use_vision = c.get('mode') == 'a_pickup' and self.get_parameter('vision_pickup').value
        if use_vision:
            from .pickup_vision import PickupVision
            self.get_logger().info('Locating A pickup tray from camera')
            vision = PickupVision(self)
            try:
                x, y, _, yaw = vision.locate(pick_z, self.get_parameter('vision_output').value)
            finally:
                vision.close()
        else:
            x, y, yaw = p['x'], p['y'], p.get('yaw', 0.0)
        pickup = solve_task(x, y, pick_z, yaw=yaw)
        pickup_approach = solve_task(x, y, travel, yaw=yaw)
        if c.get('mode') == 'a_pickup':
            stow = stow_joints(c)
        else:
            s = c['shelf']
            place_z = s['levels'][-1] + t['size'][2] + gap
            shelf_approach = solve_task(s['x'], s['y'], travel)
            placement = solve_task(s['x'], s['y'], place_z)
        self.get_logger().info('Release startup joint, then descend to pickup')
        self.suction(False)
        if use_vision or p.get('approach_from_stow', False):
            self.move('pickup approach', pickup_approach)
        self.move('pickup', pickup)
        self.suction(True)
        self.move('lift tray', pickup_approach)
        if c.get('mode') == 'a_pickup':
            self.move('stow with tray', stow)
            self.get_logger().info('A pickup complete: tray remains attached')
            return
        self.move('above upper middle shelf', shelf_approach)
        self.move('place tray', placement)
        self.suction(False)
        self.move('retreat', shelf_approach)
        self.get_logger().info('Transfer complete: trajectory actions and suction transitions confirmed')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Transfer(); node.run()
    except Exception as exc:
        print('Transfer failed:', exc, file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
    return 0
