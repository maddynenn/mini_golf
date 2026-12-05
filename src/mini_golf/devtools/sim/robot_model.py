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


# --- The arm, wrist and gripper, for TF and the camera picture ---
# Positions (base_link) from the URDF's forward kinematics (stretch_description,
# SE3 dw3 wrist, sg3 gripper) at wrist yaw 0, as offsets from the joint values.
# The gripper is taken as pointing down, which is what R1's measured heights
# say (the tip 6 cm below the joint_lift value; with the URDF's level gripper
# it would be 11 cm above). The ArUco markers are black and white squares: R1's
# false ball was a white square on the wrist.
ARM_X = -0.104                  # m, the arm's line (link_lift, link_arm_l0)
LIFT_Y = 0.135                  # m, link_lift (the mast end of the arm)
ARM_END_Y = -0.145              # m, link_arm_l0 at extension 0 (minus the extension)
ARM_Z = 0.195                   # m above the joint_lift value
WRIST_X, WRIST_Z = -0.021, 0.164   # link_wrist_yaw
GRIPPER_BODY_DROP = 0.06        # m, link_gripper_s3_body below the wrist yaw joint
MARKERS = {'link_aruco_top_wrist': (-0.057, 0.0, 0.224),     # (x, y from the arm end, z above lift)
           'link_aruco_inner_wrist': (-0.057, 0.027, 0.183)}
BASE_MARKERS = {'link_aruco_right_base': (-0.002, -0.130, 0.160),
                'link_aruco_left_base': (-0.005, 0.130, 0.160)}


def arm_frames(joints, gripper_tip_above_lift):
    """{frame: 4x4 base_link -> frame} (positions only) for the arm links the
    ball detector's robot-body mask uses, from the joint positions."""
    lift, ext = joints['joint_lift'], joints['wrist_extension']
    end_y = ARM_END_Y - ext
    pts = {'link_lift': (ARM_X, LIFT_Y, lift + ARM_Z),
           'link_arm_l0': (ARM_X, end_y, lift + ARM_Z),
           'link_wrist_yaw': (WRIST_X, end_y, lift + WRIST_Z),
           'link_gripper_s3_body': (WRIST_X, end_y, lift + WRIST_Z - GRIPPER_BODY_DROP),
           'link_grasp_center': (WRIST_X, end_y, lift + gripper_tip_above_lift + 0.02)}
    for name, (x, dy, z) in MARKERS.items():
        pts[name] = (x, end_y + dy, lift + z)
    pts.update(BASE_MARKERS)
    out = {}
    for name, p in pts.items():
        m = np.eye(4)
        m[:3, 3] = p
        out[name] = m
    return out
