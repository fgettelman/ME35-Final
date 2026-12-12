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

# Set report to a function (e.g. net.status) to get a line every second while driving:
# what it is trying to do, the motor speeds, and how often the camera lost the robot.
report = None
_doing = ""          # last thing a step did, for report


def pose():
    """The robot's latest [x, y, heading], or None if the camera hasn't seen it lately."""
    msg = net.inbox.get(c.TOPIC_POSE)
    if not isinstance(msg, dict) or not msg.get("robot"):
        return None
    if time.ticks_diff(time.ticks_ms(), net.received_at[c.TOPIC_POSE]) > c.POSE_TIMEOUT_MS:
        return None
    global _last_seen
    _last_seen = msg["robot"]
    return msg["robot"]


_last_seen = None    # where the camera last saw the robot


def _middle():
    """Roughly the middle of the camera picture: the average of all the floor tags."""
    msg = net.inbox.get(c.TOPIC_POSE)
    zones = list(((msg or {}).get("zones") or {}).values()) if isinstance(msg, dict) else []
    if not zones:
        return None
    return (sum(z[0] for z in zones) / len(zones), sum(z[1] for z in zones) / len(zones))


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


# ---------- Motor commands, remembered so the robot can retrace them when it gets lost ----------
_cmd = (0, 0)                 # what the motors are doing now
_cmd_since = time.ticks_ms()  # since when
_history = []                 # recent moves: [left, right, ms], oldest first


def _record():
    """Adds the current command (and how long it has run) to the history."""
    global _cmd_since
    now = time.ticks_ms()
    ms = time.ticks_diff(now, _cmd_since)
    if _cmd != (0, 0) and ms > 0:
        if _history and _history[-1][0] == _cmd[0] and _history[-1][1] == _cmd[1]:
            _history[-1][2] += ms
        else:
            _history.append([_cmd[0], _cmd[1], ms])
        total = sum(h[2] for h in _history)
        while _history and total > c.BACKTRACK_MS:      # keep only the last few seconds
            total -= _history[0][2]
            _history.pop(0)
    _cmd_since = now


def _set(left, right):
    """drive.motors, remembered for backtracking."""
    global _cmd
    _record()
    _cmd = (left, right)
    drive.motors(left, right)


def _stop():
    _set(0, 0)


def _spin(err):
    """Turns in place towards err (degrees). Positive err = clockwise on screen."""
    global _doing
    s = _clamp(c.TURN_GAIN * abs(err), c.TURN_MIN, c.TURN_MAX)
    if err < 0:
        s = -s
    s *= c.TURN_SIGN
    _set(s, -s)
    _doing += "turning in place, %d deg off, motors %d/%d" % (err, s, -s)


def _drive_until_seen(left, right, ms):
    """Drives (left, right) for up to ms; stops as soon as the camera sees the robot."""
    drive.motors(left, right)
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < ms:
        net.check()
        if pose() is not None:
            time.sleep_ms(c.LOST_EXTRA_MS)       # keep going a bit, away from the edge
            drive.halt()
            net.check()
            if report:
                report("nav: back in view at %s" % (pose(),))
            return True
        time.sleep_ms(20)
    drive.halt()
    return False


def _backtrack():
    """The camera lost the robot (it drove out of the picture, or its tag is at the edge).
    1. Drives straight towards the middle of the picture (the average of the floor tags):
       backwards if it was last seen facing away from the middle, forwards if facing it.
       No turning: a blind turn can't be checked.
    2. Still lost: replays its last moves backwards.
    Returns True if the camera sees it again."""
    global _cmd
    _stop()
    last, mid = _last_seen, _middle()
    direction = -1                                       # default: back up
    if last is not None and mid is not None:
        towards = math.atan2(mid[1] - last[1], mid[0] - last[0]) * DEG
        direction = 1 if abs(_wrap(towards - last[2])) < 90 else -1
    if report:
        report("nav: lost the robot (last seen %s), %s towards the middle of the picture"
               % (last, "driving forward" if direction > 0 else "backing up"))
    s = direction * c.NAV_SLOW_SPEED
    if _drive_until_seen(s, s, c.LOST_BACKUP_MS):
        return True
    if report:
        report("nav: still lost, retracing the last %d ms of moves" % sum(h[2] for h in _history))
    while _history:
        left, right, ms = _history.pop()
        _cmd = (0, 0)                                    # retracing isn't added to the history
        if _drive_until_seen(-left, -right, ms):
            return True
    return pose() is not None


def _steer(fn, timeout_ms):
    """Runs fn(pose) every loop until it returns True (arrived) or time runs out.
    If the camera loses the robot it stops, and if it stays lost, retraces its moves."""
    global _doing
    start = last_report = time.ticks_ms()
    lost_since = None
    seen = lost = rescues = 0
    while True:
        net.check()
        now = time.ticks_ms()
        if time.ticks_diff(now, start) > timeout_ms:
            _stop()
            if report:
                report("nav: gave up after %d s" % (timeout_ms // 1000))
            return False
        p = pose()
        _doing = ""
        if p is None:
            lost += 1
            _stop()                 # can't see the robot: don't drive blind
            _doing = "camera can't see the robot: stopped"
            if lost_since is None:
                lost_since = now
            elif time.ticks_diff(now, lost_since) > c.LOST_WAIT_MS:
                rescues += 1
                if rescues > c.MAX_RESCUES:          # keeps driving out: the target is off-camera
                    _stop()
                    if report:
                        report("nav: left the picture %d times on this move: the target seems to be "
                               "outside the camera view, giving up on it" % c.MAX_RESCUES)
                    return False
                if not _backtrack() and report:
                    report("nav: still lost after retracing; waiting (move it into view)")
                lost_since = None
        else:
            lost_since = None
            seen += 1
            if fn(p):
                _stop()
                return True
        if report and time.ticks_diff(now, last_report) >= 1000:
            report("nav: robot %s | %s | camera lost it %d%% of the last second"
                   % (p, _doing, 100 * lost // ((seen + lost) or 1)))
            last_report, seen, lost = now, 0, 0
        time.sleep_ms(c.LOOP_MS)


def go_to(x, y, stop_mm):
    """Drives until the robot's tag is within stop_mm of (x, y). Close to the point
    (NEAR_MM) it doesn't turn around any more: if the point is beside or behind it (a small
    overshoot, the camera is a little late) that counts as arrived, instead of circling."""
    def step(p):
        global _doing
        dx, dy = x - p[0], y - p[1]
        dist = (dx * dx + dy * dy) ** 0.5
        if dist < stop_mm:
            return True
        err = _wrap(math.atan2(dy, dx) * DEG - p[2])
        if dist < c.NEAR_MM and abs(err) > 60:
            return True                             # just past it / beside it: good enough
        _doing = "%d mm to go, " % dist
        if abs(err) > c.TURN_IN_PLACE_DEG and dist >= c.NEAR_MM:
            _spin(err)                              # facing the wrong way: turn first
        else:
            base = c.NAV_SPEED if dist > c.SLOW_MM else c.NAV_SLOW_SPEED
            steer = _clamp(c.STEER_GAIN * err, -base, base) * c.TURN_SIGN
            _set(base + steer, base - steer)        # drive and correct the heading
            _doing += "driving, %d deg off, motors %d/%d" % (err, base + steer, base - steer)
        return False
    return _steer(step, c.NAV_TIMEOUT_MS)


def face(heading):
    """Turns in place until the robot points at heading (degrees). The last SETTLE_DEG are
    done in short taps, waiting for a fresh camera picture after each, so it doesn't swing past."""
    def step(p):
        err = _wrap(heading - p[2])
        if abs(err) < c.FACE_TOL_DEG:
            return True
        _spin(err)
        if abs(err) < c.SETTLE_DEG:
            time.sleep_ms(c.TAP_MS)
            _stop()
            time.sleep_ms(c.SETTLE_MS)              # let the camera catch up
        return False
    return _steer(step, c.NAV_TIMEOUT_MS)


def drive_in(x, y, heading, stop_mm):
    """Drives straight forward along heading to (x, y), e.g. into a drop box: it only steers
    gently and NEVER turns in place, so it doesn't push the box around. Stops when it is
    within stop_mm of the point along the line (or past it)."""
    hx, hy = math.cos(heading / DEG), math.sin(heading / DEG)
    def step(p):
        global _doing
        dx, dy = x - p[0], y - p[1]
        ahead = dx * hx + dy * hy                    # distance left along the line
        if ahead < stop_mm:
            return True
        err = _wrap(math.atan2(dy, dx) * DEG - p[2])
        steer = _clamp(c.STEER_GAIN * err, -c.DRIVE_IN_MAX_STEER, c.DRIVE_IN_MAX_STEER) * c.TURN_SIGN
        base = c.NAV_SLOW_SPEED
        _set(base + steer, base - steer)
        _doing = "driving in, %d mm to go, %d deg off, motors %d/%d" % (ahead, err, base + steer, base - steer)
        return False
    return _steer(step, c.NAV_TIMEOUT_MS)


def back_up(mm):
    """Reverses STRAIGHT back about mm (camera-measured). It keeps the heading it had at the
    start: if the camera shows it twisting, it corrects gently (at most DRIVE_IN_MAX_STEER),
    without ever turning in place. Stops early if the camera loses the robot (it would be
    backing out of the picture); the move is remembered, so the next move can get it back.
    If the camera can't see it at the start it uses time instead (BACKUP_MS_PER_100MM)."""
    _stop()
    start = None
    t0 = time.ticks_ms()
    while start is None and time.ticks_diff(time.ticks_ms(), t0) < 1000:
        net.check()                          # a fresh position first (the drop took a while)
        start = pose()
        time.sleep_ms(c.LOOP_MS)
    t0 = time.ticks_ms()
    limit = c.BACKUP_MS_PER_100MM * mm // 100
    base = c.NAV_SLOW_SPEED
    _set(-base, -base)
    try:
        while time.ticks_diff(time.ticks_ms(), t0) < limit:
            net.check()
            p = pose()
            if p is None and start is not None:
                break                            # leaving the picture: stop here
            if p is not None and start is not None:
                if ((p[0] - start[0]) ** 2 + (p[1] - start[1]) ** 2) ** 0.5 >= mm:
                    break
                err = _wrap(start[2] - p[2])     # twisted away from the starting heading?
                steer = _clamp(c.STEER_GAIN * err, -c.DRIVE_IN_MAX_STEER, c.DRIVE_IN_MAX_STEER) * c.TURN_SIGN
                _set(-base + steer, -base - steer)
            time.sleep_ms(c.LOOP_MS)
    finally:
        _stop()
    return True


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
