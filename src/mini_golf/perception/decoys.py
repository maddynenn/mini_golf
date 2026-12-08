"""Remembering ball-like things that aren't the ball (tape, paper, small white
objects on the floor) for the rest of a game, so nothing locks onto them again.

    decoys.remember(node, places, ball)     note every place in places [(x, y, ...)]
                                            more than SEPARATION from ball
    decoys.exclusions(node)                 ball_detector Exclusions for them (for exclude=)
    decoys.known(node)                      [(x, y)] remembered so far
    decoys.near(node, point)                True if point is on a remembered decoy
    decoys.pin_slivers(node)                [(x, y)] ball-like things seen right by the pin
                                            before the shot (not excluded: see below)

R4 (2026-12-07): every far-off ball "rest" and every wrong search result was
the camera locking onto a piece of tape or another small white object: after
the swing the tracker lost the ball and restarted on a still decoy (three
detections that agree with each other look like a ball that has stopped), and
the sweeps "found" them. A decoy is only learned when the real ball is known
at the same time (the stroke's first look, the re-measure, and a look along
the shot just before the downswing), so it is never the ball itself. They are
kept on the node (one per script run: a whole game), in the world frame.
A ball that stops right on a remembered decoy isn't seen there; the search
then asks for help, which is rare and safe.

Next to the pin (PIN_CLEAR) nothing is excluded: a ball resting against the pin
must stay visible. But a ball-like thing seen there before the shot (in the
simulator, a sliver of the pin's base escapes the pin exclusion) would make the
tracker "stop" there and the path "pass the pin": a false hit. Those are kept
as pin slivers instead: the tracker ignores detections within SLIVER_RADIUS of
them, and the hit judgement doesn't count them (game/hit.py).
"""
import math

from mini_golf.perception.ball_detector import Exclusion

SEPARATION = 0.15           # m: a place this far from the ball is not the ball
PIN_CLEAR = 0.25            # m round the pin where nothing is learned (slivers of the pin's
                            # base show up as ball-like; a decoy there would hide a ball
                            # resting against the pin)
RADIUS = 0.06               # m round a decoy where white pixels are ignored (low ones only)
HEIGHT = 0.08               # m: only pixels this low are ignored (the decoys lie on the floor)
MERGE = 0.05                # m: a place this close to a known decoy is the same one
MAX_DECOYS = 30
SLIVER_RADIUS = 0.03        # m: a detection this close to a pin sliver is the sliver


def known(node):
    return list(getattr(node, '_mini_golf_decoys', []))


def remember(node, places, ball, pin=None):
    """Note the places [(x, y, ...)] (world frame) more than SEPARATION from
    ball ((x, y)), and more than PIN_CLEAR from pin, as decoys. Returns the
    newly added ones."""
    if ball is None:
        return []
    have = getattr(node, '_mini_golf_decoys', None)
    if have is None:
        have = node._mini_golf_decoys = []
    added = []
    for p in places:
        xy = (float(p[0]), float(p[1]))
        if math.dist(xy, ball[:2]) <= SEPARATION:
            continue
        if pin is not None and math.dist(xy, pin[:2]) <= PIN_CLEAR:
            slivers = getattr(node, '_mini_golf_pin_slivers', None)
            if slivers is None:
                slivers = node._mini_golf_pin_slivers = []
            if not any(math.dist(xy, d) <= MERGE for d in slivers):
                slivers.append(xy)
            continue
        if any(math.dist(xy, d) <= MERGE for d in have):
            continue
        if len(have) >= MAX_DECOYS:
            break
        have.append(xy)
        added.append(xy)
    if added:
        node.get_logger().info('decoys: ignoring from now on ' + ', '.join(
            f'({x:.2f}, {y:.2f})' for x, y in added) + ' (ball-like, not the ball)')
    return added


def exclusions(node):
    """ball_detector Exclusions for every remembered decoy."""
    return [Exclusion(x, y, (0.0, HEIGHT, HEIGHT + 0.001), (RADIUS, RADIUS, 0.0))
            for x, y in known(node)]


def pin_slivers(node):
    return list(getattr(node, '_mini_golf_pin_slivers', []))


def forget_pin_slivers(node):
    """The pin moved (a new hole): its old slivers mean nothing."""
    node._mini_golf_pin_slivers = []


def near(node, point, radius=RADIUS):
    return any(math.dist(point[:2], d) <= radius for d in known(node))
