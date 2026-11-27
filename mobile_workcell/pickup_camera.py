"""Camera and fiducial geometry shared by the mobile pickup scene and bridge."""
import math
import xml.etree.ElementTree as ET

# Gazebo camera looks along +X, with +Z up. ROS optical frame is +Z forward,
# +X right and +Y down.
CAMERA_POSE = (0.30, -0.20, 1.26, 0.0, 1.02, 0.57)
OPTICAL_FRAME = 'pickup_camera_optical_frame'


def optical_quaternion():
    def mul(a, b):
        x, y, z, w = a; X, Y, Z, W = b
        return (w*X+x*W+y*Z-z*Y, w*Y-x*Z+y*W+z*X,
                w*Z+x*Y-y*X+z*W, w*W-x*X-y*Y-z*Z)
    _, _, _, roll, pitch, yaw = CAMERA_POSE
    def axis(i, angle):
        q = [0., 0., 0., math.cos(angle / 2)]
        q[i] = math.sin(angle / 2)
        return q
    return mul(mul(mul(axis(2, yaw), axis(1, pitch)), axis(0, roll)),
               mul(axis(2, -math.pi/2), axis(0, -math.pi/2)))


def add_camera(link):
    sensor = ET.SubElement(link, 'sensor', {'name': 'pickup_camera', 'type': 'camera'})
    ET.SubElement(sensor, 'pose').text = ' '.join(map(str, CAMERA_POSE))
    ET.SubElement(sensor, 'always_on').text = 'true'
    ET.SubElement(sensor, 'update_rate').text = '15'
    ET.SubElement(sensor, 'topic').text = '/pickup_camera/image_raw'
    ET.SubElement(sensor, 'gz_frame_id').text = OPTICAL_FRAME
    camera = ET.SubElement(sensor, 'camera')
    ET.SubElement(camera, 'camera_info_topic').text = '/pickup_camera/camera_info'
    ET.SubElement(camera, 'optical_frame_id').text = OPTICAL_FRAME
    ET.SubElement(camera, 'horizontal_fov').text = '1.0471975512'
    image = ET.SubElement(camera, 'image')
    for key, value in [('width', '1280'), ('height', '720'), ('format', 'R8G8B8')]:
        ET.SubElement(image, key).text = value
    clip = ET.SubElement(camera, 'clip')
    ET.SubElement(clip, 'near').text = '0.05'
    ET.SubElement(clip, 'far').text = '10'


def marked_tray(sdf, thickness):
    # OpenCV DICT_4X4_50 ID 0, including its one-cell black border.
    bits = ('000000', '010110', '001010', '000110', '000100', '000000')
    root = ET.fromstring(sdf)
    link = root.find('model/link')
    def visual(name, x, y, z, sx, sy, color):
        v = ET.SubElement(link, 'visual', {'name': name})
        ET.SubElement(v, 'pose').text = f'{x} {y} {z} 0 0 0'
        geom = ET.SubElement(v, 'geometry')
        ET.SubElement(ET.SubElement(geom, 'box'), 'size').text = f'{sx} {sy} 0.00002'
        material = ET.SubElement(v, 'material')
        for tag in ('ambient', 'diffuse', 'emissive'):
            ET.SubElement(material, tag).text = f'{color} {color} {color} 1'
    top = thickness / 2
    visual('marker_quiet_zone', 0, 0, top + .00002, .106, .106, 1)
    visual('marker_black', 0, 0, top + .00005, .08, .08, 0)
    cell = .08 / 6
    for row, values in enumerate(bits):
        for col, white in enumerate(values):
            if white == '1':
                visual(f'marker_{row}_{col}', (col-2.5)*cell, (2.5-row)*cell,
                       top + .00008, cell, cell, 1)
    return ET.tostring(root, encoding='unicode')
