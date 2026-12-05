"""Geometry of the Stretch 3 that the fake needs, from the robot's URDF
(stretch_description, expanded with xacro; checked to 1e-15 against forward
kinematics), and default joint speeds."""
import math

import numpy as np

# base_link -> link_head_pan at pan 0; then rotate about z by the pan angle.
HEAD_PAN_FIXED = np.array([[1.0, 0.0, 0.0, 0.0061],
                           [0.0, 1.0, 0.0, 0.0],
                           [0.0, 0.0, 1.0, 1.3552],
                           [0.0, 0.0, 0.0, 1.0]])
# link_head_pan -> link_head_tilt at tilt 0; then rotate about z by the tilt angle.
HEAD_TILT_FIXED = np.array([[1.0, 0.0, 0.0, -0.0013],
                            [0.0, 0.0, -1.0, 0.02776],
                            [0.0, 1.0, 0.0, -0.05331],
                            [0.0, 0.0, 0.0, 1.0]])
# link_head_tilt -> camera_color_optical_frame (z = viewing direction).
CAMERA_FIXED = np.array([[0.0, 0.0, 1.0, 0.0406],
                         [-1.0, 0.0, 0.0, 0.0203],
                         [0.0, -1.0, 0.0, 0.0307],
                         [0.0, 0.0, 0.0, 1.0]])
# base_link -> laser (facing backwards).
LASER = np.array([[-1.0, 0.0, 0.0, 0.004],
                  [0.0, -1.0, 0.0, 0.0],
                  [0.0, 0.0, 1.0, 0.1664],
                  [0.0, 0.0, 0.0, 1.0]])

# Head camera (d435i_low_resolution): raw frames are 424 x 240; the camera is
# mounted on its side, which the optical frame above already accounts for.
IMAGE_W, IMAGE_H = 424, 240
FX = FY = 305.0
CX, CY = (IMAGE_W - 1) / 2, (IMAGE_H - 1) / 2

JOINTS = ['wrist_extension', 'joint_lift', 'joint_wrist_yaw', 'joint_wrist_pitch',
          'joint_wrist_roll', 'joint_gripper_finger_left', 'joint_head_pan', 'joint_head_tilt']
STOWED = {'wrist_extension': 0.0, 'joint_lift': 0.2, 'joint_wrist_yaw': 3.4,
          'joint_wrist_pitch': 0.0, 'joint_wrist_roll': 0.0, 'joint_gripper_finger_left': 0.0,
          'joint_head_pan': 0.0, 'joint_head_tilt': 0.0}
DEFAULT_SPEED = {'wrist_extension': 0.15, 'joint_lift': 0.15, 'joint_wrist_yaw': 1.5,
                 'joint_wrist_pitch': 1.0, 'joint_wrist_roll': 1.0,
                 'joint_gripper_finger_left': 1.0, 'joint_head_pan': 2.0, 'joint_head_tilt': 2.0}
BASE_SPEED, BASE_TURN_SPEED = 0.2, 0.5          # m/s, rad/s for position-mode base moves


def rot_z(a):
    m = np.eye(4)
    m[:2, :2] = [[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]
    return m


def pose_matrix(x, y, yaw, z=0.0):
    m = rot_z(yaw)
    m[:3, 3] = [x, y, z]
    return m


def head_frames(pan, tilt):
    """{frame: 4x4 base_link -> frame} for the head links and the camera."""
    pan_link = HEAD_PAN_FIXED @ rot_z(pan)
    tilt_link = pan_link @ HEAD_TILT_FIXED @ rot_z(tilt)
    return {'link_head_pan': pan_link, 'link_head_tilt': tilt_link,
            'camera_color_optical_frame': tilt_link @ CAMERA_FIXED}
