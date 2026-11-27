"""Launch the mobile workcell and its ROS bridge without building a package."""

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

from launch import LaunchDescription, LaunchService
from launch.actions import EmitEvent, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node

from world import write_world
from pickup_camera import CAMERA_POSE, OPTICAL_FRAME, optical_quaternion


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runtime_dir", type=Path)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--integration", action="store_true")
    tray_options = parser.add_mutually_exclusive_group()
    tray_options.add_argument("--two-trays", action="store_true", help="Enable refill with a second tray in integration mode")
    tray_options.add_argument("--tray-count", type=int, default=None, help="Number of tray suction targets in integration mode")
    parser.add_argument("--initial-pose", type=float, nargs=3, metavar=("X", "Y", "YAW"),
                        help="Spawn the mobile base at a known alternate pose")
    parser.add_argument("--vision-pickup", action="store_true")
    parser.add_argument("--empty-pickup", action="store_true")
    parser.add_argument("--tray-offset", type=float, nargs=3, default=(0, 0, 0), metavar=("DX", "DY", "YAW"))
    args = parser.parse_args()
    if args.tray_count is not None and args.tray_count < 1:
        parser.error("--tray-count must be positive")
    if not args.integration and args.tray_count is not None:
        parser.error("--tray-count requires --integration")
    if not args.integration and (args.vision_pickup or args.empty_pickup or any(args.tray_offset)):
        parser.error("pickup options require --integration")
    if args.integration and args.initial_pose is not None:
        parser.error("--initial-pose is for the standalone mobile base")

    with TemporaryDirectory(prefix="run-", dir=args.runtime_dir) as run_dir:
        world = Path(run_dir) / "mobile_workcell.sdf"
        if args.integration:
            from integration import build
            from ic_tray_sim.launch_support import suction_bridge, arm_controllers, tray_after_controllers
            tray_count = 2 if args.two_trays else (args.tray_count or 1)
            tray_names = ('tray', *(f'tray_{i}' for i in range(2, tray_count + 1)))
            world, xml, tray_sdf, tray_xyz = build(run_dir, tray_names=tray_names, vision_pickup=args.vision_pickup, tray_offset=args.tray_offset)
        else:
            write_world(world, args.initial_pose)
        gz_args = ["gz", "sim", "-r", "-v", "3"]
        if args.headless:
            gz_args.extend(("-s", "--headless-rendering"))
        gazebo = ExecuteProcess(cmd=[*gz_args, str(world)], output="screen")

        service = LaunchService()
        actions = [
            RegisterEventHandler(
                OnProcessExit(
                    target_action=gazebo,
                    on_exit=[EmitEvent(event=Shutdown(reason="Gazebo closed"))],
                )
            ),
            gazebo,
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="mobile_workcell_bridge",
                parameters=[
                    {"config_file": str(Path(__file__).with_name("bridge.yaml").resolve())}
                ],
                output="screen",
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="mobile_laser_transform",
                arguments=[
                    "--x", "0.32", "--z", "0.34",
                    "--frame-id", "base_link", "--child-frame-id", "laser",
                ],
                output="screen",
            ),
        ]
        if args.integration:
            publisher = Node(
                package="robot_state_publisher", executable="robot_state_publisher",
                parameters=[{"robot_description": xml, "use_sim_time": True}],
                output="screen",
            )
            suction = suction_bridge(tray_names=tray_names)
            controllers = arm_controllers()
            tray_handler = tray_after_controllers(controllers, tray_sdf, tray_xyz, yaw=args.tray_offset[2] if args.tray_offset[2] else None)
            actions.extend([publisher, suction])
            if not args.empty_pickup:
                actions.append(tray_handler)
            actions.append(controllers)
            if args.vision_pickup:
                import yaml
                bridge_config = Path(run_dir) / 'camera_bridge.yaml'
                bridge_config.write_text(yaml.safe_dump([
                    {'ros_topic_name': topic, 'gz_topic_name': topic,
                     'ros_type_name': ros_type, 'gz_type_name': gz_type,
                     'direction': 'GZ_TO_ROS', 'qos_profile': 'SENSOR_DATA'}
                    for topic, ros_type, gz_type in [
                        ('/pickup_camera/image_raw', 'sensor_msgs/msg/Image', 'gz.msgs.Image'),
                        ('/pickup_camera/camera_info', 'sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo')]]))
                actions.extend([
                    Node(package='ros_gz_bridge', executable='parameter_bridge', name='pickup_camera_bridge',
                         parameters=[{'config_file': str(bridge_config), 'override_frame_id': OPTICAL_FRAME}], output='screen'),
                    Node(package='tf2_ros', executable='static_transform_publisher', name='pickup_camera_transform',
                         arguments=['--x', str(CAMERA_POSE[0]), '--y', str(CAMERA_POSE[1]), '--z', str(CAMERA_POSE[2]),
                                    *sum(([flag, str(value)] for flag, value in zip(('--qx', '--qy', '--qz', '--qw'), optical_quaternion())), []),
                                    '--frame-id', 'base_link', '--child-frame-id', OPTICAL_FRAME], output='screen'),
                ])
        service.include_launch_description(LaunchDescription(actions))
        return service.run()


if __name__ == "__main__":
    raise SystemExit(main())
