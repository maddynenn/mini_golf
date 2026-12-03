"""A fake Stretch for running the robot scripts without the robot (F3 basics).

    world.py       the room, the ball (rolling, bouncing), the pin, boxes, the base
    sensors.py     the head camera (colour + depth, mounted sideways) and the lidar
    fake_node.py   FakeHelloNode: what the scripts use of hello_helpers' HelloNode
    runner.py      runs a script against it, answering its prompts
    scenarios.py   ready-made rooms

Run a script with scripts/sim_run.py. Nothing reaches a real robot: the runner
uses its own ROS domain, and every publisher is replaced by an in-memory one.
"""
