# nav.py - drives to the zones, the drawing lanes and the dock using the overhead camera.
# laptop/tracker.py finds the ArUco markers and sends, about 10 times a second, on TOPIC_POSE:
#   {"robot": [x, y, heading], "zones": {"A": [x, y, heading], ..., "drawing": [x, y, heading]}}
# A tag's heading is the way its top edge points.
# x, y are mm on the floor, in the camera's directions (y points down the image). heading is
# in degrees, measured the same way, so it goes up as the robot turns clockwise on screen.
import math
import time
import config as c
import net
import drive

DEG = 180 / math.pi


def pose():
    """The robot's latest [x, y, heading], or None if the camera hasn't seen it lately."""
    msg = net.inbox.get(c.TOPIC_POSE)
    if not isinstance(msg, dict) or not msg.get("robot"):
        return None
    if time.ticks_diff(time.ticks_ms(), net.received_at[c.TOPIC_POSE]) > c.POSE_TIMEOUT_MS:
        return None
    return msg["robot"]


def zone(name):
    """Where zone name's marker is, or None if the camera hasn't seen it yet."""
    msg = net.inbox.get(c.TOPIC_POSE)
    if not isinstance(msg, dict):
        return None
    return (msg.get("zones") or {}).get(name)


def wait_for_pose():
    """Waits until the camera sees the robot and returns its pose."""
    while True:
        net.check()
        p = pose()
        if p:
            return p
        time.sleep_ms(c.LOOP_MS)


def wait_for_zone(name):
    while True:
        net.check()
        z = zone(name)
        if z:
            return z
        time.sleep_ms(c.LOOP_MS)


def _wrap(angle):
    """Brings an angle into -180..180."""
    return (angle + 180) % 360 - 180


def _clamp(x, low, high):
    return max(low, min(high, x))


def _spin(err):
    """Turns in place towards err (degrees). Positive err = clockwise on screen."""
    s = _clamp(c.TURN_GAIN * abs(err), c.TURN_MIN, c.TURN_MAX)
    if err < 0:
        s = -s
    s *= c.TURN_SIGN
    drive.motors(s, -s)


def _steer(fn, timeout_ms):
    """Runs fn(pose) every loop until it returns True (arrived) or time runs out.
    Stops the motors whenever the camera loses the robot."""
    start = time.ticks_ms()
    while True:
        net.check()
        if time.ticks_diff(time.ticks_ms(), start) > timeout_ms:
            drive.halt()
            return False
        p = pose()
        if p is None:
            drive.halt()            # can't see the robot: wait instead of driving blind
        elif fn(p):
            drive.halt()
            return True
        time.sleep_ms(c.LOOP_MS)


def go_to(x, y, stop_mm):
    """Drives until the robot's tag is within stop_mm of (x, y)."""
    def step(p):
        dx, dy = x - p[0], y - p[1]
        dist = (dx * dx + dy * dy) ** 0.5
        if dist < stop_mm:
            return True
        err = _wrap(math.atan2(dy, dx) * DEG - p[2])
        if abs(err) > c.TURN_IN_PLACE_DEG:
            _spin(err)                              # facing the wrong way: turn first
        else:
            base = c.NAV_SPEED if dist > c.SLOW_MM else c.NAV_SLOW_SPEED
            steer = c.STEER_GAIN * err * c.TURN_SIGN
            drive.motors(base + steer, base - steer)   # drive and correct the heading
        return False
    return _steer(step, c.NAV_TIMEOUT_MS)


def face(heading):
    """Turns in place until the robot points at heading (degrees)."""
    def step(p):
        err = _wrap(heading - p[2])
        if abs(err) < c.FACE_TOL_DEG:
            return True
        _spin(err)
        return False
    return _steer(step, c.NAV_TIMEOUT_MS)


def to_zone(name):
    z = wait_for_zone(name)
    return go_to(z[0], z[1], c.ZONE_STOP_MM)


def to_lane(lane):
    """Lines up with lane 0, 1 or 2 of the grid in front of the drawing tag, facing the tag,
    DRAW_STOP_MM away from it. Comes in along a straight line so it ends up square to the grid."""
    tx, ty, th = wait_for_zone("drawing")
    ux, uy = math.cos(th / DEG), math.sin(th / DEG)     # tag front: towards the grid and the robot
    rx, ry = uy, -ux                                    # the robot's right, as it faces the tag
    off = c.LANE_OFFSETS_MM[lane]
    x = tx + ux * c.DRAW_STOP_MM + rx * off             # drop point
    y = ty + uy * c.DRAW_STOP_MM + ry * off
    far = c.DRAW_APPROACH_MM                            # first stop, farther out on the same line
    facing = th + 180                                   # facing the tag
    return (go_to(x + ux * far, y + uy * far, c.ZONE_STOP_MM) and face(facing)
            and go_to(x, y, c.LANE_STOP_MM) and face(facing))


def to_dock(dock):
    """Back to where the robot started, facing the way it started (where the RC bot loads it)."""
    return go_to(dock[0], dock[1], c.DOCK_STOP_MM) and face(dock[2])
