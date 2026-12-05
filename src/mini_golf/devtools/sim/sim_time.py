"""Run the simulation (and the script) faster than real time.

install(speed) replaces time.time and time.sleep with a clock that runs `speed`
times faster than the real one, for everything in this process that uses them
(the scripts, the mini_golf code and the simulation). rclpy's own clock is not
changed, so ROS time stamps stay real.
"""
import time

_real_time, _real_sleep = time.time, time.sleep


def install(speed):
    if speed == 1.0:
        return
    t0 = _real_time()
    time.time = lambda: t0 + (_real_time() - t0) * speed
    time.sleep = lambda s: _real_sleep(max(0.0, s) / speed)


def uninstall():
    time.time, time.sleep = _real_time, _real_sleep
