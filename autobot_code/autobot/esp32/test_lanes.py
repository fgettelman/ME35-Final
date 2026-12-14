# test_lanes.py - the drawing zone: drive to the drawing tag (ID 4), line up with one of the
# 3 lanes of the black lane rack under it, drop a marble into that lane, back out, go home.
#
# The rack (seen from above, the tag's printed "ID 4:" label at the top):
#
#        +---------------+
#        |   ID 4 tag    |          the tag's TOP edge points away from the rack
#        +---------------+
#            | | | |               narrow lanes: marbles stack here, first one at the tag end
#           /  | |  \
#          / /     \ \             the lanes taper out to a wide mouth...
#         /_/_______\_\            ...where the robot drops the marble, facing the tag
#          L0   L1   L2            lane 0 = robot's left as it faces the tag (= goal column 0)
#              ^
#            robot
#
# 1. On the laptop:  python test_drive_to_tag.py   (camera + the "go to>" prompt)
# 2. Robot at home, tag in view. Run this file (Thonny), or RUN = "test_lanes" in boot_main.py.
#    Needs in /autobot: config.py, secrets.py, net.py, nav.py, drive.py, beep.py, sorter.py,
#    calib.json, test_lanes.py
# 3. Type at the laptop's prompt:
#    L0, L1, L2   drive to that lane, drop the loaded marble, reverse a little (stays there)
#    LINE 1       only line up with lane 1 and stay there (to look at the alignment)
#    LINES        line up with lanes 0, 1, 2 in turn, 5 s at each to look (LINES DROP: drop a
#                 test marble at each too, not counted)
#    DROP         drop the marble right here          BACK   back out straight
#    S            fill the whole drawing: read a marble; if a lane can take it next, drive to that
#                 lane, drop it, reverse a little; if not, drop it where it is. Repeat until all
#                 lanes are full, then go home. Funnel empty: goes home, waits to be reloaded,
#                 carries on by itself (STOP while waiting ends it)
#                 (goal grid from goal_reader.py, else GOAL_GRID below)
#    DIST 300     set how far from the tag it stops (mm). Sideways the lanes line up with the
#                 drawing tag's edges (see lane_spot), so SPACE is no longer used
#    TRIM 1 30    sideways nudge for one lane only (mm, + = right)
#    DEPTH 2 10   lane 2 only: drive 10 mm farther in towards the tag (- = stop sooner)
#    TOE 7        tilt: lane 0 turns 7 deg right, lane 2 7 deg left (TOE 0 7: one lane only).
#                 Only the angle changes, not where it drops
#    RESET        lanes are empty again    FILL 1 0 2   set how many marbles are in lanes 0, 1, 2
#    (the counts are saved on the board in lanes.json, so a restart remembers them)
#    HOME, WHERE, F (1 s forward, no camera)
# Tune DIST / SPACE / SHIFT with the commands, then copy the numbers into the settings below.
import sys
sys.path.append("/autobot")
import time
import math
import sorter as s           # first: it sets up the servo before the motors (see sorter.py)
import config as c
import net
import nav
import drive

s.PREFIX = "test_lanes"
say = s.say

# ---------- Settings (mm, measured from the photo of the rack; tune with DIST/SPACE/SHIFT) ----------
TAG = "drawing"          # tag ID 4 (tracker.py ZONE_IDS)
RACK_BELOW_TAG = True    # the rack is on the tag's BOTTOM side (opposite its "ID 4:" label /
                         # top edge). False = on the top side.
# Everything is positioned by the robot's TAG (ID 0) relative to the drawing tag (ID 4): that
# is what the camera measures reliably. The funnel is under the middle of the robot's tag, so
# the CENTER of the robot's tag is put in front of the middle of the lane's opening, the robot
# facing the drawing tag square-on (same heading for all 3 lanes, only shifted sideways).
DROP_DIST_MM = 155       # drawing tag center -> lane mouth (= robot's tag center when it drops).
                         # (210 -> 170 -> 165 -> 155: each LINE test it was still a bit short)
                         # Marble lands short of the rack -> smaller. Robot hits the rack -> bigger.
# Lane openings, side by side, the middle one lined up with the drawing tag's center:
OUTER_LANE_MM = 38.7     # lanes 0 and 2: 1.525 in wide
CENTER_LANE_MM = 57.4    # lane 1: 2.258 in wide
LANE_SPACING_MM = CENTER_LANE_MM / 2 + OUTER_LANE_MM / 2   # 48.0 mm: middle of lane 1 -> middle of lane 0 or 2
LANE_SHIFT_MM = 0        # moves all 3 lanes sideways (+ = robot's right as it faces the tag), if
                         # the rack isn't centered under the tag (in the photo it's ~8 mm left: -8)
LANE_DEPTH_MM = [0, 0, 10]   # per lane: drive this much farther in towards the tag (mm, + = closer;
                         # lane 2 stopped ~1 cm short)
ROBOT_TAG_MM = 50        # robot tag's side as the camera sees it; only used if tracker.py doesn't send it
TAG_SIDE_MM = 150        # drawing tag's side; only used if tracker.py doesn't send its edges
LANE_TOL_MM = 8          # lined up = robot tag within this many mm sideways of the lane's spot...
DEPTH_TOL_MM = 15        # ...and within this many mm short of / past it. Else back out and retry
LANE_TRIES = 3           # tries before giving up (marble stays loaded)
RETRY_BACK_MM = 200      # how far it backs out straight before trying again
LANE_STOP_MM = 30        # driving in: stop when this close to the spot along the lane (the camera
                         # lags, so it coasts a bit further; the tries learn the rest)
AIM_FIX_MAX_MM = 40      # learned aim corrections never more than this
LANE_TRIM_MM = [0, 0, 0]     # extra sideways nudge per lane (+ = right). Lanes now line up with the
                         # tag's edges, so these should stay 0. (Old trims, from the center-based
                         # lanes: [14, 6, 9].) Old notes:
                         # lane 0's opening is at -42 mm (not -48), lane 1's at ~0, lane 2's at
                         # +57 (not +48). 2nd test: lanes 0 and 1 still too far left -> +8, +6.
TOE_IN_DEG = [5, 0, 5]   # per lane (0, 1, 2), tune with TOE 7 (both outer) or TOE 0 7 (one lane).
                         # outer lanes: turn this much in towards the middle (lane 0 a little
                         # right, lane 2 a little left; lane 1 straight). The funnel is under
                         # the tag's center, so turning doesn't move where it drops
HOLD_GAIN = 0.4          # driving into a lane: degrees of correction per mm off the lane's line
HOLD_MAX_DEG = 15        # ...at most this much, so it stays nearly parallel to the lane
BACK_UP_MM = 250         # after dropping: reverse straight back this far before turning
CLEAR_RACK_MM = 400      # HOME: closer than this to the drawing tag -> back up BACK_UP_MM first
LANE_APPROACH_MM = 250   # straight run into a lane: starts this far out (longer than the zones'
                         # 150, so a sideways miss at the start gives only a slight angle)
SQUARE_DEG = 8           # arrives more crooked than this: turns to point straight along the lane
CLEAR_BACK_MM = 300      # after a lane drop: reverse this far, then read the next marble there
                         # (unusable ones are dropped there; make it bigger if they roll into the rack)
LANES_FILE = "/autobot/lanes.json"   # marbles already in each lane, kept through restarts
LANE_FILL_ROWS = [0, 1, 2]   # the 1st marble in a lane rolls to the tag end = goal row 0
# The goal picture (goal_image/goal.png), used until goal_reader.py's message arrives.
GOAL_GRID = [["red", "blue", "green"],
             ["green", "green", "red"],
             ["blue", "black", "green"]]


def _edges():
    """The drawing tag's left and right edge middles (camera mm) and the robot tag's side, from
    the tracker. Falls back to the tag center +- TAG_SIDE_MM / 2 with an older tracker.py."""
    msg = net.inbox.get(c.TOPIC_POSE)
    t = nav.zone(TAG)
    robot_mm = (msg.get("robot_mm") if isinstance(msg, dict) else None) or ROBOT_TAG_MM
    e = ((msg.get("edges") or {}).get(TAG)) if isinstance(msg, dict) else None
    if e:
        return e[0], e[1], robot_mm
    th = math.radians(t[2])
    vx, vy = -math.sin(th), math.cos(th)             # the tag's own right (top edge = heading)
    h = TAG_SIDE_MM / 2
    return [t[0] - vx * h, t[1] - vy * h], [t[0] + vx * h, t[1] + vy * h], robot_mm


def lane_spot(lane, corrected=False):
    """(offset from the tag's center in camera mm, heading) of the drop spot for lane 0, 1, 2.
    Sideways it lines the robot's tag up with the drawing tag's EDGES, as the camera sees them:
      lane 0: robot tag's left edge on the drawing tag's left edge
      lane 2: robot tag's right edge on the drawing tag's right edge
      lane 1: robot tag centered between the two edges
    (+ LANE_TRIM_MM, normally 0). Along the lane: DROP_DIST_MM out from the tag (- LANE_DEPTH_MM).
    corrected: where to AIM, i.e. moved by what the last tries learned (_aim_fix), so a steady
    miss (camera lag, a weaker motor) is cancelled. Without it: the real spot, for checking."""
    t = nav.zone(TAG)
    left, right, robot_mm = _edges()
    vx, vy = right[0] - left[0], right[1] - left[1]  # tag's left edge -> right edge
    width = math.sqrt(vx * vx + vy * vy) or 1
    vx, vy = vx / width, vy / width
    ux, uy = vy, -vx                                 # the tag's top edge direction
    if RACK_BELOW_TAG:
        gx, gy = -ux, -uy                            # tag -> rack direction
        rx, ry = vx, vy                              # robot faces the tag: its right = tag's right
    else:
        gx, gy = ux, uy
        rx, ry = -vx, -vy
    bx, by = (left[0] + right[0]) / 2, (left[1] + right[1]) / 2   # middle between the edges
    half = robot_mm / 2
    side = [-width / 2 + half, 0, width / 2 - half][lane] + LANE_SHIFT_MM + LANE_TRIM_MM[lane]
    dist = DROP_DIST_MM - LANE_DEPTH_MM[lane]
    if corrected:
        side += _aim_fix[lane][0]
        dist += _aim_fix[lane][1]
    off = (bx - t[0] + gx * dist + rx * side, by - t[1] + gy * dist + ry * side)
    # Facing the tag (lanes 0 and 2 toed in by TOE_IN_DEG); the funnel is under the robot tag's
    # center, so the toe-in doesn't move where the marble drops.
    facing = math.degrees(math.atan2(-gy, -gx)) + (1 - lane) * TOE_IN_DEG[lane]   # + = clockwise = right
    return off, facing


def _errors(lane):
    """How far the robot's tag is from lane's drop spot, from a fresh camera picture:
    (short, side): short > 0 = it stopped short (too far from the tag);
    side > 0 = it is to the right of the lane. None if the camera can't see it."""
    p = s._fresh_pose()
    t = nav.zone(TAG)
    if p is None or t is None:
        return None
    off, facing = lane_spot(lane)
    th = math.radians(facing)
    dx, dy = p[0] - t[0] - off[0], p[1] - t[1] - off[1]
    short = -(dx * math.cos(th) + dy * math.sin(th))
    side = -dx * math.sin(th) + dy * math.cos(th)
    return short, side


def _drive_lane(x, y, facing, stop_mm):
    """Drives forward into the lane, to (x, y). Unlike nav.drive_in (which steers at the point,
    so a small sideways miss becomes a big swerve on the last few cm) it holds the lane's
    heading and only leans HOLD_MAX_DEG at most towards the lane's center line, so it arrives
    parallel to the lane."""
    hx, hy = math.cos(math.radians(facing)), math.sin(math.radians(facing))
    def step(p):
        dx, dy = x - p[0], y - p[1]
        ahead = dx * hx + dy * hy                    # distance left along the lane
        if ahead < stop_mm:
            return True
        side = -dx * -hy + -dy * hx                  # > 0: robot is right of the lane's line
        want = facing - nav._clamp(HOLD_GAIN * side, -HOLD_MAX_DEG, HOLD_MAX_DEG)
        err = nav._wrap(want - p[2])
        steer = nav._clamp(c.STEER_GAIN * err, -c.DRIVE_IN_MAX_STEER,
                           c.DRIVE_IN_MAX_STEER) * c.TURN_SIGN
        base = c.NAV_SLOW_SPEED
        nav._set(base + steer, base - steer)
        nav._doing = "lane: %d mm to go, %d mm %s of the line, %d deg off" % (
            ahead, abs(side), "right" if side > 0 else "left", err)
        return False
    return nav._steer(step, c.NAV_TIMEOUT_MS)


_aim_fix = [[0, 0], [0, 0], [0, 0]]   # per lane: [sideways, distance] aim corrections (mm), learned


def _learn(lane, short, side):
    """After a try: aim the other way by what it missed by, so the next try lands on the spot."""
    f = _aim_fix[lane]
    f[0] = max(-AIM_FIX_MAX_MM, min(AIM_FIX_MAX_MM, f[0] - side))    # ended right -> aim left
    f[1] = max(-AIM_FIX_MAX_MM, min(AIM_FIX_MAX_MM, f[1] - short))   # stopped short -> aim closer


def _approach_and_drive(lane):
    """One try: to the start of the straight run, face along the lane, drive in, square up."""
    t = nav.zone(TAG)
    off, facing = lane_spot(lane, corrected=True)
    x, y = t[0] + off[0], t[1] + off[1]
    th = math.radians(facing)
    if not nav.go_to(x - LANE_APPROACH_MM * math.cos(th), y - LANE_APPROACH_MM * math.sin(th),
                     s.PARK_TOLERANCE_MM):
        say("lane %d: couldn't reach the start of the straight run: going straight in" % lane)
    elif not nav.face(facing):
        return False
    ok = _drive_lane(x, y, facing, LANE_STOP_MM)
    p = s._fresh_pose()
    if ok and p is not None and abs((p[2] - facing + 180) % 360 - 180) > SQUARE_DEG:
        say("lane %d: came in %d deg crooked, squaring up" % (lane, (p[2] - facing + 180) % 360 - 180))
        nav.face(facing)
    return ok


def line_up(lane):
    """Drives to a point LANE_APPROACH_MM straight out from the lane, turns to face along it,
    drives straight in. Then CHECKS with a fresh camera picture: if the robot's tag is more than
    LANE_TOL_MM sideways off the lane (or DEPTH_TOL_MM short / past), it backs straight out and
    comes in again, up to LANE_TRIES times. Returns True only when it is lined up."""
    if nav.zone(TAG) is None:
        say("the camera hasn't seen the drawing tag (ID 4)")
        return False
    left, right, robot_mm = _edges()
    off, facing = lane_spot(lane)
    t = nav.zone(TAG)
    say("lane %d: spot x %d, y %d, facing %d (drawing tag %d mm wide, robot tag %d mm)"
        % (lane, t[0] + off[0], t[1] + off[1], facing,
           math.sqrt((right[0] - left[0]) ** 2 + (right[1] - left[1]) ** 2), robot_mm))
    for attempt in range(1, LANE_TRIES + 1):
        if not _approach_and_drive(lane):
            say("lane %d: lost the robot or timed out" % lane)
            return False
        err = _errors(lane)
        if err is None:
            say("lane %d: the camera can't see the robot to check it" % lane)
            return False
        short, side = err
        p = nav.pose()
        say("lane %d, try %d: %d mm %s, %d mm %s of the lane, %s"
            % (lane, attempt, abs(short), "short" if short > 0 else "past the spot",
               abs(side), "right" if side > 0 else "left",
               "heading %d (want %d)" % (p[2], facing) if p else "heading unknown"))
        _learn(lane, short, side)
        if abs(side) <= LANE_TOL_MM and abs(short) <= DEPTH_TOL_MM:
            say("lane %d: lined up" % lane)
            return True
        if attempt < LANE_TRIES:
            say("lane %d: not lined up, backing out %d mm to come in again" % (lane, RETRY_BACK_MM))
            nav.back_up(RETRY_BACK_MM)
    say("lane %d: still not lined up after %d tries" % (lane, LANE_TRIES))
    return False


def deliver(lane, home, color="the"):
    """Lines up (like a drop zone), drops, counts the marble in that lane, reverses
    CLEAR_BACK_MM (doesn't go home). If it can't get there it stops without dropping."""
    if line_up(lane):
        s.drop()
        filled[lane] += 1
        save_filled()
        say("dropped %s marble in lane %d (now %d in it), reversing %d mm"
            % (color, lane, filled[lane], CLEAR_BACK_MM))
        nav.back_up(CLEAR_BACK_MM)
        return True
    say("couldn't get to lane %d (timeout or lost the robot): marble still loaded, "
        "L%d or S to try again" % (lane, lane))
    return False


def go_home(home):
    """Home, but first, if it is still near the rack, reverse straight out (no turning), so
    the turn and drive home don't run over the lanes."""
    p, t = s._fresh_pose(), nav.zone(TAG)
    if p is not None and t is not None:
        d = ((p[0] - t[0]) ** 2 + (p[1] - t[1]) ** 2) ** 0.5
        if d < CLEAR_RACK_MM:
            say("near the rack (%d mm from the drawing tag): backing out %d mm before going home"
                % (d, BACK_UP_MM))
            nav.back_up(BACK_UP_MM)
    s.go_home(home)


LOOK_MS = 5000           # LINES: how long it waits at each lane so you can look


def check_lanes(home, drop_too):
    """LINES: lines up with lane 0, 1 and 2 in turn and waits LOOK_MS at each, so you can see
    where the funnel is (the camera only sees tags, so it can't check that itself). With
    drop_too it drops a marble at each, to see where they land. Not counted in the lanes."""
    for lane in range(3):
        line_up(lane)
        if drop_too:
            s.drop()
            say("lane %d: dropped a test marble (not counted)" % lane)
        say("lane %d: look now (%d s)" % (lane, LOOK_MS // 1000))
        t0 = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t0) < LOOK_MS:
            net.check()
            time.sleep_ms(50)
        nav.back_up(CLEAR_BACK_MM)
    say("checked all 3 lanes. Same side off: SHIFT. Lanes 0 and 2 off opposite ways: SPACE. "
        "Too far / too close: DIST. Then LINES again")


# ---------- S: which lane needs this color next ----------
def load_filled():
    try:
        with open(LANES_FILE) as f:
            v = [int(x) for x in f.read().split()]
        if len(v) == 3:
            return v
    except (OSError, ValueError):
        pass
    return [0, 0, 0]


def save_filled():
    with open(LANES_FILE, "w") as f:
        f.write(" ".join(str(x) for x in filled))


filled = load_filled()   # marbles already in each lane (saved on the board: RESET empties it)


def goal_grid():
    msg = net.inbox.get(c.TOPIC_GOAL)
    if isinstance(msg, dict) and msg.get("grid"):
        return msg["grid"]
    return GOAL_GRID


def lane_for(color):
    grid = goal_grid()
    for lane in range(3):
        if filled[lane] < len(LANE_FILL_ROWS):
            want = str(grid[LANE_FILL_ROWS[filled[lane]]][lane]).lower()
            if want == color:
                return lane
    return None


def next_wanted():
    grid = goal_grid()
    return ["lane %d: %s" % (l, grid[LANE_FILL_ROWS[filled[l]]][l] if filled[l] < 3 else "full")
            for l in range(3)]


MAX_REJECTS = 15         # S: drop at most this many unusable marbles in a row, then stop
EMPTY_READS = 3          # S: this many unreadable readings in a row = the funnel is empty
SETTLE_MS = 500          # after a drop: let the next marble roll into place


def all_full():
    return all(f >= len(LANE_FILL_ROWS) for f in filled)


RELOAD_READS = 2         # S at home: this many color readings in a row = it was reloaded


def wait_for_reload():
    """At home with an empty funnel: reads every second until a marble is seen, then carries
    on with the drawing. Any command typed at the prompt (e.g. STOP) ends S instead."""
    say("waiting at home: load marbles into the funnel (type STOP to end S)")
    seen = 0
    while True:
        net.check()
        if net.inbox.pop(s.TOPIC_TEST, None) is not None:
            say("S stopped while waiting for marbles")
            return False
        color, detail = s.read_color()
        seen = seen + 1 if color else 0
        if seen >= RELOAD_READS:
            say("reloaded (read %s): back to the drawing. Next: %s"
                % (color, ", ".join(next_wanted())))
            return True
        time.sleep_ms(1000)


def sort_one(home):
    """S: fills the whole drawing without going home in between. Reads the loaded marble:
    if a lane can take that color next, drives straight to it and drops it, then reverses a
    little; if not, drops it where it is and reads the next one (the funnel feeds one at a
    time). Goes home only when the drawing is done, or when the funnel is empty: it waits
    there until it is reloaded, then carries on."""
    rejects = unknown = 0
    while not all_full():
        net.check()
        color, detail = s.read_color()
        say("read %s (%s)" % (color or "unknown", detail))
        if color is None:
            unknown += 1
            if unknown >= EMPTY_READS:
                say("%d unreadable readings in a row: the funnel looks empty, going home to be "
                    "reloaded" % unknown)
                go_home(home)
                if not wait_for_reload():
                    return
                unknown = rejects = 0
                continue
        else:
            unknown = 0
            lane = lane_for(color)
            if lane is not None:
                rejects = 0
                if not deliver(lane, home, color):
                    return                   # couldn't line up: it stays there (see deliver)
                say("next: " + ", ".join(next_wanted()))
                continue
        rejects += 1
        if rejects > MAX_REJECTS:
            say("dropped %d marbles and none fit: stopping (is the goal grid right?)" % MAX_REJECTS)
            return
        say("no lane can take %s now (%s): dropping it here, reading the next one"
            % (color or "an unknown marble", ", ".join(next_wanted())))
        s.drop()
        time.sleep_ms(SETTLE_MS)
    say("all 3 lanes are full: the drawing is done. Going home")
    go_home(home)


def main():
    global DROP_DIST_MM, LANE_SPACING_MM, LANE_SHIFT_MM
    net.connect()
    home = s.wait_for_robot()
    say("ready. Rack %s the tag, stop %d mm out, lanes lined up with the tag's edges. Already in "
        "the lanes: %s (RESET to empty, FILL a b c to set). Next: %s"
        % ("below" if RACK_BELOW_TAG else "above", DROP_DIST_MM, filled,
           ", ".join(next_wanted())))
    net.inbox.pop(s.TOPIC_TEST, None)

    while True:
        net.check()
        cmd = net.inbox.pop(s.TOPIC_TEST, None)
        if cmd is None:
            time.sleep_ms(50)
            continue
        words = str(cmd).strip().upper().split()
        if not words:
            continue
        say("received %s" % " ".join(words))
        w, arg = words[0], (words[1] if len(words) > 1 else None)
        try:
            if w in ("L0", "L1", "L2"):
                deliver(int(w[1]), home)
            elif w == "LINE":
                line_up(int(arg if arg is not None else 1))
            elif w == "LINES":           # LINES: lanes 0, 1, 2 in turn. LINES DROP: drop at each too
                check_lanes(home, arg == "DROP")
            elif w == "DROP":
                s.drop()
            elif w == "BACK":
                nav.back_up(BACK_UP_MM)
            elif w in ("S", "SORT"):
                sort_one(home)
            elif w == "RESET":
                filled[:] = [0, 0, 0]
                save_filled()
                say("lanes emptied. Next: " + ", ".join(next_wanted()))
            elif w == "FILL":            # FILL 1 0 2: how many marbles are in lanes 0, 1, 2
                counts = [int(x) for x in words[1:]]
                if len(counts) != 3 or not all(0 <= n <= 3 for n in counts):
                    raise ValueError
                filled[:] = counts
                save_filled()
                say("lanes set to %s. Next: %s" % (filled, ", ".join(next_wanted())))
            elif w == "DIST":
                DROP_DIST_MM = int(arg)
                say("stop distance now %d mm" % DROP_DIST_MM)
            elif w == "SPACE":
                LANE_SPACING_MM = int(arg)
                say("lane spacing now %d mm" % LANE_SPACING_MM)
            elif w == "SHIFT":
                LANE_SHIFT_MM = int(arg)
                say("lane shift now %d mm" % LANE_SHIFT_MM)
            elif w == "TRIM":            # TRIM 1 30: lane 1's sideways nudge = 30 mm (+ = right)
                LANE_TRIM_MM[int(arg)] = int(words[2])
                say("lane trims now %s mm" % LANE_TRIM_MM)
            elif w == "DEPTH":           # DEPTH 2 10: lane 2 goes 10 mm farther in (+ = closer to the tag)
                LANE_DEPTH_MM[int(arg)] = int(words[2])
                say("lane depths now %s mm (+ = farther in)" % LANE_DEPTH_MM)
            elif w == "TOE":             # TOE 7: lanes 0 and 2 both 7 deg in. TOE 0 7: lane 0 only
                if len(words) > 2:
                    TOE_IN_DEG[int(arg)] = float(words[2])
                else:
                    TOE_IN_DEG[0] = TOE_IN_DEG[2] = float(arg)
                say("tilt in towards the middle now: lane 0 %g deg right, lane 2 %g deg left"
                    % (TOE_IN_DEG[0], TOE_IN_DEG[2]))
            elif w == "HOME":
                go_home(home)
            elif w == "WHERE":
                s.where()
                if nav.zone(TAG) is not None:
                    say("drawing tag at %s" % (nav.zone(TAG),))
            elif w == "F":
                drive.motors(c.NAV_SPEED, c.NAV_SPEED)
                time.sleep_ms(1000)
                drive.halt()
            else:
                say("unknown command %s" % w)
        except (TypeError, ValueError, IndexError):
            say("%s needs numbers, e.g. DIST 300 / LINE 1 / TRIM 1 30 / FILL 1 0 2 (0 to 3 each)" % w)
        drive.halt()


try:
    main()
finally:
    drive.halt()
