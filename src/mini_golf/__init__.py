"""mini_golf: a Stretch 3 robot that plays mini golf.

    perception/    find the ball with the head camera
    navigation/    drive to a pose (Nav2 on the map, or odometry in test mode)
    manipulation/  arm and wrist: startup pose and the swing
    game/          the course (mode, target position) and the full shot
    world/         the obstacle map (map walls + what the lidar has seen)
    devtools/      tools for testing without the robot (path planning, the simulator)

Entry points are in scripts/; see the README.
"""
