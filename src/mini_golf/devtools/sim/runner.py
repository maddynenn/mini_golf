"""Run a robot script against the simulated robot.

    code = run(script_path, args, world, speed=1.0)

Before the script runs:
- ROS is started on its own domain (ROS_DOMAIN_ID=SIM_DOMAIN, localhost only),
  so nothing reaches a real robot; the fake node also publishes nothing.
- hello_helpers.hello_misc.HelloNode is replaced by a FakeHelloNode on world,
  and rclpy.shutdown is held back until the script ends.
- input() is answered by Answerer, which reads the prompt the script just
  logged and plays the person: it places the ball at the club head, takes it
  away, slides it along the club face, pushes the pin, rolls the ball when told
  to, and presses Enter.
"""
import builtins
import math
import os
import re
import runpy
import sys
import threading
import time

SIM_DOMAIN = '87'
MAX_REPEATS = 5             # the same question this many times in a row: answer 's' (stop) if offered


class Answerer:
    """Plays the person for prompts (help.prompt logs the question as a warning
    just before reading the answer)."""

    def __init__(self, node, world, pin_pushes=(0.01, 0.02, 0.03), place_noise=0.004):
        self.node, self.world = node, world
        self.pin_pushes = list(pin_pushes)
        self.place_noise = place_noise
        self.answers = []
        node.get_logger().hooks.append(self.on_log)

    def follow_hint(self, q):
        """Move the ball as told: "move it 3 cm forward, 2 cm further out"
        (forward = the robot's +x, further out = to its right)."""
        fwd = sum((1 if d == 'forward' else -1) * int(n) for n, d in re.findall(r'(\d+) cm (forward|back)', q))
        out = sum((1 if d == 'further out' else -1) * int(n)
                  for n, d in re.findall(r'(\d+) cm (further out|closer in)', q))
        x, y, a = self.world.snapshot()['base']
        bx, by = self.world.snapshot()['ball'][:2]
        dx, dy = fwd / 100.0, -out / 100.0                  # robot frame
        self.world.place_ball(bx + math.cos(a) * dx - math.sin(a) * dy,
                              by + math.sin(a) * dx + math.cos(a) * dy)

    def impact_point(self, extension=None):
        """Where the club head is at impact (wrist yaw 0) for extension (default:
        the arm's now), in the world: where a person puts the ball for the club."""
        from mini_golf.manipulation import club
        e = self.node.joints['wrist_extension'] if extension is None else extension
        hx, hy = club.club_head_at_impact(e)       # the measured club (config/club.yaml), if any
        x, y, a = self.world.snapshot()['base']
        return (x + math.cos(a) * hx - math.sin(a) * hy, y + math.sin(a) * hx + math.cos(a) * hy)

    pin_hits_seen = 0

    def place_near_pin(self, d):
        """Put the ball d m short of the pin, on the way from the robot."""
        w = self.world
        (px, py), (x, y, _) = w.snapshot()['pin'][:2], w.snapshot()['base']
        L = math.hypot(x - px, y - py) or 1.0
        w.place_ball(px + (x - px) / L * d, py + (y - py) / L * d)

    def place_ahead(self, hx, hy, ahead):
        """Put the ball ahead m in front (+x of the robot) of (hx, hy), with the
        person's placing noise."""
        a = self.world.snapshot()['base'][2]
        rng, n = self.node._rng, self.place_noise
        self.world.place_ball(hx + ahead * math.cos(a) + rng.normal(0, n),
                              hy + ahead * math.sin(a) + rng.normal(0, n))

    def __call__(self, prompt_text=''):
        q = self.node.get_logger().last_warn
        w = self.world
        answer = ''
        repeats = sum(1 for old, _ in self.answers[-MAX_REPEATS:] if old == q)
        if repeats >= MAX_REPEATS and 'type s' in q:
            answer = 's'                       # a person would give up too
        elif 'Push the pin' in q:
            if self.pin_pushes:
                d = self.pin_pushes.pop(0)
                w.push_pin(d, 0.0)
            else:
                answer = 'q'
        elif 'ball not found' in q and 'where the robot can see it' in q:
            x, y, a = w.snapshot()['base']                      # run_search.py's help request
            w.place_ball(x + 1.5 * math.cos(a) - 0.3 * math.sin(a), y + 1.5 * math.sin(a) + 0.3 * math.cos(a))
        elif 'from the pin' in q and 'put the ball' in q and w.snapshot()['pin'] is not None:
            self.place_near_pin(_m_in(q, 'from the pin') or 1.0)    # run_hit_check.py
        elif 'Did the ball touch the pin' in q:              # game/hit.check_hit, unsure
            answer = 'y' if w.pin_hits > self.pin_hits_seen else 'n'
            self.pin_hits_seen = w.pin_hits
        elif 'really touch the pin' in q:
            answer = 'y' if w.pin_hits > self.pin_hits_seen else 'n'   # the truth
            self.pin_hits_seen = w.pin_hits
        elif 'slide the ball straight back' in q:
            x, y, a = w.snapshot()['base']                       # calibrate_swing.py --ahead
            bx, by = w.snapshot()['ball'][:2]
            d = _cm_in(q, 'back') or 0.0
            w.place_ball(bx - d * math.cos(a), by - d * math.sin(a))
        elif 'Slide the ball' in q:
            x, y, a = w.snapshot()['base']
            bx, by = w.snapshot()['ball'][:2]
            w.place_ball(bx + 0.1 * math.sin(a), by - 0.1 * math.cos(a))   # along the face, outwards
        elif ('Take the ball away' in q or 'Keep the ball away' in q):
            w.remove_ball()
        elif 'move it' in q and w.snapshot()['ball'] is not None:
            self.follow_hint(q)
        elif 'where the club head hits' in q or 'Ball not seen' in q:
            from mini_golf.manipulation import swing
            hx, hy = self.impact_point(swing.ARM_EXTENSION)      # the swing's extension
            self.place_ahead(hx, hy, _cm_in(q, 'in front') or 0.0)
        elif 'place the ball' in q.lower():
            hx, hy = self.impact_point()                         # the arm's extension now
            self.place_ahead(hx, hy, _cm_in(q, 'in front') or 0.0)
        elif 'Pose Estimate' in q:                          # game/play.py, not localized
            w.set_pose_estimate()
        elif 'type' in q and ' y / n' in q:
            answer = 'y'
        self.answers.append((q, answer))
        self.node.get_logger().info(f'sim person: answered {answer!r}')
        return answer

    def next_roll(self):
        """The next hand roll's velocity (robot frame): world.hand_roll, or each
        of world.hand_rolls in turn (repeating)."""
        rolls = getattr(self.world, 'hand_rolls', None)
        if not rolls:
            return self.world.hand_roll
        self.rolls_done = getattr(self, 'rolls_done', 0) + 1
        return rolls[(self.rolls_done - 1) % len(rolls)]

    def on_log(self, level, msg):
        if 'roll the ball now' in msg:
            def roll():
                time.sleep(1.0)
                x, y, a = self.world.snapshot()['base']
                vx, vy = self.next_roll()
                self.world.roll_ball(vx * math.cos(a) - vy * math.sin(a), vx * math.sin(a) + vy * math.cos(a))
            threading.Thread(target=roll, daemon=True).start()


def _m_in(text, words):
    """The distance (m) in a prompt like '~1 m from the pin', or None."""
    m = re.search(r'(\d+(?:\.\d+)?) m ' + words, text)
    return float(m.group(1)) if m else None


def _cm_in(text, words):
    """The distance (m) in a prompt like '20 cm in front' or 'back 20 cm', or None."""
    m = (re.search(r'(\d+(?:\.\d+)?) cm ' + words, text)
         or re.search(words + r' (\d+(?:\.\d+)?) cm', text))
    return float(m.group(1)) / 100.0 if m else None


def run(script, args, world, speed=1.0, answerer=Answerer, course_mode=False):
    """Run script (a path) with args against world. Returns its exit code.
    course_mode: the real-course mode (course.USE_MAP: map frame, Nav2, the
    localization check), with the fake AMCL and map (devtools/sim/fake_amcl.py)."""
    os.environ['ROS_DOMAIN_ID'] = SIM_DOMAIN
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    import rclpy
    import hello_helpers.hello_misc as hm
    from mini_golf.devtools.sim import sim_time
    from mini_golf.devtools.sim.fake_node import FakeHelloNode

    # Nav2's navigate_to_pose: the fake one (devtools/sim/fake_nav.py)
    import rclpy.action
    from mini_golf.devtools.sim import fake_nav
    if not getattr(rclpy.action.ActionClient, 'sim_fake', False):
        fake = fake_nav.client_factory(rclpy.action.ActionClient)
        fake.sim_fake = True
        rclpy.action.ActionClient = fake
        if 'mini_golf.navigation.goal' in sys.modules:
            sys.modules['mini_golf.navigation.goal'].ActionClient = fake
    rclpy.init()
    sim_time.install(speed)
    node = FakeHelloNode(world)
    amcl = None
    from mini_golf.game import course
    use_map_before = course.USE_MAP
    if course_mode:
        from mini_golf.devtools.sim.fake_amcl import FakeAMCL
        course.USE_MAP = True
        amcl = FakeAMCL(node).start()
    else:
        course.USE_MAP = False

    class SimHelloNode:
        def __new__(cls, *a, **k):
            return node

        @staticmethod
        def main(*a, **k):
            pass

    real = (hm.HelloNode, rclpy.shutdown, rclpy.try_shutdown, builtins.input, list(sys.argv))
    hm.HelloNode = SimHelloNode
    rclpy.shutdown = rclpy.try_shutdown = lambda *a, **k: None
    builtins.input = answerer(node, world)
    scripts = os.path.dirname(os.path.abspath(script))
    if scripts not in sys.path:
        sys.path.insert(0, scripts)
    sys.argv = [script] + list(args)
    code = 0
    try:
        runpy.run_path(script, run_name='__main__')
    except SystemExit as e:
        code = e.code if isinstance(e.code, int) else (0 if e.code is None else 1)
    finally:
        if amcl is not None:
            amcl.stop()
        course.USE_MAP = use_map_before
        node.stop()
        hm.HelloNode, rclpy.shutdown, rclpy.try_shutdown, builtins.input, sys.argv = real
        sim_time.uninstall()
        node.destroy_node()
        rclpy.try_shutdown()
    return code
