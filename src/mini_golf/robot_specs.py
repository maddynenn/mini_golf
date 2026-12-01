"""Physical measurements of the Stretch 3 used in more than one place.

config/nav2_params.yaml has its own copy of the robot radius (robot_radius) -
keep the two the same.
"""

# Lidar mounting (base_link -> laser), from the Stretch 3 URDF joint_laser.
# The lidar faces backwards, hence the yaw of pi.
LIDAR_X = 0.004        # m
LIDAR_Z = 0.1664       # m
LIDAR_YAW = 3.1416     # rad

ROBOT_RADIUS = 0.27    # m, the costmaps' robot_radius

INCH = 0.0254          # m

# From the robot's exported URDF, with the wrist straight out (yaw 0):
# - the gripper grasp point (link_grasp_center) is 0.102 m above the joint_lift value
# - the end of the arm (link_arm_l0, where the wrist mounts; the wrist yaw axis
#   is right there too) sticks out the robot's right side (-y of base_link)
#   0.1441 m plus the arm extension
GRASP_HEIGHT_ABOVE_LIFT = 0.102       # m
ARM_END_OUT_AT_NO_EXTENSION = 0.1441  # m, to the robot's right at wrist_extension 0
GRASP_X = -0.015                      # m, gripper line, forward of base_link (about 0)

# The putter held in the gripper (measured by hand).
CLUB_REACH = 24 * INCH         # m, club head out from the end of the arm (not counting the
                               # gripper), arm extended for the swing, wrist straight out
CLUB_DROP = 16 * INCH          # m, grasp point down to the bottom of the club head
CLUB_CLEARANCE = 1 * INCH      # m, gap left between the club head and the floor in the swing
