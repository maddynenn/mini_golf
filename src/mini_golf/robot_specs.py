"""Physical measurements of the Stretch 3 used in more than one place.

config/nav2_params.yaml has its own copy of the robot radius (robot_radius) -
keep the two the same.
"""

# Which robot this is. Set by hand when testing: True on the Monadnock robot,
# whose wrist and gripper need offsets (MONADNOCK_* in manipulation/arm.py and
# manipulation/startup.py), False on the robot everything was first tuned on.
MONADNOCK = False

# Lidar mounting (base_link -> laser), from the Stretch 3 URDF joint_laser.
# The lidar faces backwards, hence the yaw of pi.
LIDAR_X = 0.004        # m
LIDAR_Z = 0.1664       # m
LIDAR_YAW = 3.1416     # rad

ROBOT_RADIUS = 0.27    # m, the costmaps' robot_radius

INCH = 0.0254          # m

# Measured on the robot (R1 swing test, 3.1): with joint_lift at 0.330 the
# gripper tip was 27 cm above the floor, so the tip is 6 cm below the joint_lift
# value. (The URDF's grasp center, 0.102 m above the lift, put the club 16 cm too
# low and it hit the floor.)
GRIPPER_TIP_ABOVE_LIFT = 0.27 - 0.330  # m (= -0.060)
SWING_TIP_HEIGHT = 0.385        # m, gripper tip above the floor at the swing (measured: club just clears)
TUCK_MIN_TIP_HEIGHT = 0.80     # m, lowest gripper tip at which the club clears the basket when tucking

# From the robot's exported URDF, with the wrist straight out (yaw 0):
# - the end of the arm (link_arm_l0, where the wrist mounts; the wrist yaw axis
#   is right there too) sticks out the robot's right side (-y of base_link)
#   0.1441 m plus the arm extension
ARM_END_OUT_AT_NO_EXTENSION = 0.1441  # m, to the robot's right at wrist_extension 0
GRASP_X = -0.015                      # m, gripper line, forward of base_link (about 0)

# The putter held in the gripper (measured by hand).
CLUB_REACH = 24 * INCH         # m, club head out from the end of the arm (not counting the
                               # gripper), arm extended for the swing, wrist straight out
CLUB_DROP = 0.37               # m, gripper tip straight down to the bottom of the club head:
                               # the new club (R2), from the swing's tip height (0.385 m) and
                               # the ~1.5 cm gap measured under the head. (The club is ~44 cm
                               # long but angled out; the old one dropped 16 in = 0.406 m.)
CLUB_CLEARANCE = 1 * INCH      # m, gap left between the club head and the floor in the swing
