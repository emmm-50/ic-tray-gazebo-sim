"""Build the opt-in mobile manipulator world from the existing models."""
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import yaml
from ic_tray_sim.scene import robot_xml, tray_sdf, tray_position
from world import ARM_MOUNT, ROOT, write_world
from pickup_camera import add_camera, marked_tray


def pickup_config():
    return yaml.safe_load((ROOT / 'ic_tray_sim/config/a_pickup.yaml').read_text())


def build(run_dir, tray_names=('tray',), vision_pickup=False, tray_offset=(0, 0, 0)):
    run_dir = Path(run_dir)
    cfg = pickup_config()
    xml = ET.fromstring(robot_xml(ROOT / 'prrr_arm_description', ROOT / 'ic_tray_sim/config/controllers.yaml',
                                  cfg, tray_names=tray_names))
    if vision_pickup:
        from ic_tray_sim.kinematics import JOINTS, stow_joints
        for name, value in zip(JOINTS, stow_joints(cfg)):
            xml.find(f"ros2_control/joint[@name='{name}']/state_interface[@name='position']/param").text = str(value)
    # The arm URDF has its own base_link, distinct from the mobile chassis.
    for elem in xml.iter():
        for key, value in list(elem.attrib.items()):
            if value == 'base_link':
                elem.set(key, 'arm_base_link')
    xml.remove(xml.find("link[@name='world']"))
    chassis = ET.SubElement(xml, 'link', {'name': 'base_link'})
    # gz sdf -p needs valid inertia to retain the mount; this temporary link is discarded.
    inertial = ET.SubElement(chassis, 'inertial')
    ET.SubElement(inertial, 'mass', {'value': '20'})
    ET.SubElement(inertial, 'inertia', {'ixx': '1', 'iyy': '1', 'izz': '1', 'ixy': '0', 'ixz': '0', 'iyz': '0'})
    joint = xml.find("joint[@name='world_fixed']")
    joint.find('parent').set('link', 'base_link')
    joint.find('origin').set('xyz', ' '.join(map(str, ARM_MOUNT)))
    joint.find('origin').set('rpy', '0 0 0')
    # Preserve the chassis/arm fixed joint during conversion to flat SDF.
    gazebo = ET.SubElement(xml, 'gazebo', {'reference': 'world_fixed'})
    ET.SubElement(gazebo, 'preserveFixedJoint').text = 'true'
    urdf = run_dir / 'robot.urdf'
    urdf.write_text(ET.tostring(xml, encoding='unicode'))
    sdf = subprocess.run(['gz', 'sdf', '-p', str(urdf)], check=True, capture_output=True, text=True).stdout
    arm = ET.fromstring(sdf).find('model')
    # Discard the temporary converter chassis and retain the original mobile chassis.
    arm.remove(arm.find("link[@name='base_link']"))
    world_file = write_world(run_dir / 'mobile_workcell.sdf')
    tree = ET.parse(world_file)
    world = tree.getroot().find('world')
    world.find('physics/max_step_size').text = '0.001'
    ET.SubElement(world, 'plugin', {'filename': 'gz-sim-user-commands-system', 'name': 'gz::sim::systems::UserCommands'})
    for include in list(world.findall('include')):
        if include.findtext('name', '').startswith('mini_tray_'):
            world.remove(include)
    robot = world.find("model[@name='ic_tray_mobile']")
    for visual in list(robot.find("link[@name='base_link']").findall('visual')):
        if visual.get('name', '').startswith('arm_'):
            robot.find("link[@name='base_link']").remove(visual)
    if vision_pickup:
        add_camera(robot.find("link[@name='base_link']"))
    for child in list(arm):
        robot.append(child)
    ET.indent(tree, space='  ')
    tree.write(world_file, encoding='utf-8', xml_declaration=True)
    tray = tray_sdf(cfg)
    if vision_pickup:
        tray = marked_tray(tray, cfg['tray']['size'][2])
    xyz = tray_position(cfg)
    xyz = [xyz[0] + tray_offset[0], xyz[1] + tray_offset[1], xyz[2]]
    return world_file, urdf.read_text(), tray, xyz


def refill(name, vision_pickup=False, tray_offset=(0, 0, 0)):
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.transport13 import Node

    cfg = pickup_config()
    sdf = tray_sdf(cfg, name)
    if vision_pickup:
        sdf = marked_tray(sdf, cfg['tray']['size'][2])
    req = EntityFactory(name=name, sdf=sdf)
    req.pose.position.x, req.pose.position.y, req.pose.position.z = tray_position(cfg)
    import math
    req.pose.position.x += tray_offset[0]
    req.pose.position.y += tray_offset[1]
    req.pose.orientation.z = math.sin(tray_offset[2] / 2)
    req.pose.orientation.w = math.cos(tray_offset[2] / 2)
    node = Node()
    ok, reply = node.request('/world/ic_tray_mobile_workcell/create', req, EntityFactory, Boolean, 4000)
    if not ok or not reply.data:
        raise SystemExit(f'Failed to refill A with {name}')
    print(f'Refilled A with {name}')


if __name__ == '__main__':
    import argparse

    parser = argparse.ArgumentParser(description='Refill the Gazebo pickup fixture at A')
    parser.add_argument('tray')
    parser.add_argument('--vision-pickup', action='store_true')
    parser.add_argument('--tray-offset', type=float, nargs=3, default=(0, 0, 0), metavar=('DX', 'DY', 'YAW'))
    args = parser.parse_args()
    refill(args.tray, args.vision_pickup, args.tray_offset)
