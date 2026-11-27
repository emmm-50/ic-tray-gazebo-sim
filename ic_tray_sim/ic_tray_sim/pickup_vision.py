"""Detect the pickup tray from a camera image in the arm's coordinate frame."""
import json
import math
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

MARKER_SIZE = 0.08
MARKER_ID = 0
_half = MARKER_SIZE / 2
# OpenCV detection order: top-left, top-right, bottom-right, bottom-left.
# The marker's +X points right and its +Y points up on the printed face.
MARKER_CORNERS = np.array([[-_half, _half, 0], [_half, _half, 0],
                           [_half, -_half, 0], [-_half, -_half, 0]], dtype=np.float64)
_parameters = cv2.aruco.DetectorParameters()
_parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
_detector = cv2.aruco.ArucoDetector(
    cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), _parameters)


def detect_marker(image, camera_matrix, distortion):
    corners, ids, _ = _detector.detectMarkers(image)
    if ids is None:
        return None
    matches = np.flatnonzero(ids.ravel() == MARKER_ID)
    if len(matches) != 1:
        return None
    points = corners[matches[0]].reshape(4, 2).astype(np.float64)
    ok, rvec, tvec = cv2.solvePnP(MARKER_CORNERS, points, camera_matrix, distortion,
                                   flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok or tvec[2, 0] <= 0:
        return None
    projected, _ = cv2.projectPoints(MARKER_CORNERS, rvec, tvec, camera_matrix, distortion)
    error = float(np.sqrt(np.mean(np.sum((projected.reshape(4, 2) - points) ** 2, axis=1))))
    rotation, _ = cv2.Rodrigues(rvec)
    return rotation, tvec.reshape(3), error


def quaternion_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
                     [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
                     [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)]])


def arm_target(rotation, position, transform, pick_z):
    """Transform camera-to-marker pose and preserve the existing suction offset."""
    camera_to_arm = quaternion_matrix(transform.rotation)
    translation = np.array([transform.translation.x, transform.translation.y, transform.translation.z])
    center = camera_to_arm @ position + translation
    marker_in_arm = camera_to_arm @ rotation
    yaw = math.atan2(marker_in_arm[1, 0], marker_in_arm[0, 0])
    tool_yaw = math.atan2(math.sin(yaw + math.pi), math.cos(yaw + math.pi))
    target = [float(center[0] + .09 * math.cos(yaw)),
              float(center[1] + .09 * math.sin(yaw)), float(pick_z), tool_yaw]
    return center, yaw, target


def image_array(msg):
    channels = {'rgb8': 3, 'bgr8': 3, 'mono8': 1}
    if msg.encoding not in channels:
        raise ValueError(f'Unsupported camera image encoding: {msg.encoding}')
    count = channels[msg.encoding]
    rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    image = rows[:, :msg.width * count].reshape(msg.height, msg.width, count)
    if msg.encoding == 'rgb8':
        return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    return image[:, :, 0] if count == 1 else image.copy()


class PickupVision:
    def __init__(self, node):
        self.node = node
        self.image = None
        self.info = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)
        self.image_sub = node.create_subscription(Image, '/pickup_camera/image_raw', self.on_image,
                                                   qos_profile_sensor_data)
        self.info_sub = node.create_subscription(CameraInfo, '/pickup_camera/camera_info', self.on_info,
                                                  qos_profile_sensor_data)

    def on_image(self, msg):
        self.image = msg

    def on_info(self, msg):
        self.info = msg

    def close(self):
        self.node.destroy_subscription(self.image_sub)
        self.node.destroy_subscription(self.info_sub)
        self.listener.unregister()

    def locate(self, pick_z, output='', timeout=10.0):
        deadline = time.monotonic() + timeout
        last_stamp = None
        detail = 'no camera image or calibration'
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.1)
            msg, info = self.image, self.info
            if msg is None or info is None:
                continue
            if (msg.width, msg.height) != (info.width, info.height):
                detail = 'camera image and calibration dimensions differ'
                continue
            stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
            if stamp == last_stamp:
                continue
            last_stamp = stamp
            try:
                image = image_array(msg)
                camera_matrix = np.array(info.k, dtype=np.float64).reshape(3, 3)
                result = detect_marker(image, camera_matrix, np.array(info.d, dtype=np.float64))
                if result is None:
                    detail = 'marker ID 0 not detected'
                    continue
                transform = self.buffer.lookup_transform('base_footprint', msg.header.frame_id,
                                                         Time.from_msg(msg.header.stamp)).transform
                rotation, position, error = result
                center, yaw, target = arm_target(rotation, position, transform, pick_z)
            except (TransformException, ValueError, cv2.error) as exc:
                detail = str(exc)
                continue
            record = {'image_stamp': {'sec': stamp[0], 'nanosec': stamp[1]},
                      'tray_center_arm': center.tolist(), 'tray_yaw_arm': yaw,
                      'tool_target_arm': target, 'reprojection_error_px': error}
            if output:
                directory = Path(output)
                directory.mkdir(parents=True, exist_ok=True)
                if not cv2.imwrite(str(directory / 'pickup_image.png'), image):
                    raise RuntimeError('Failed to save pickup camera image')
                (directory / 'pickup_vision.json').write_text(json.dumps(record, indent=2) + '\n')
            return target
        raise RuntimeError(f'Vision pickup: no valid target before timeout ({detail})')
