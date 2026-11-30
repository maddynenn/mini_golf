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
