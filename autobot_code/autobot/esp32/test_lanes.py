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
#    DIST 300     set how far from the tag it stops (mm), SPACE 50 lane spacing, SHIFT 0 sideways
#    TRIM 1 30    sideways nudge for one lane only (mm, + = right)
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
LANE_TRIM_MM = [14, 6, 9]    # extra sideways nudge per lane (+ = right), measured with LINE 0/1/2:
                         # lane 0's opening is at -42 mm (not -48), lane 1's at ~0, lane 2's at
                         # +57 (not +48). 2nd test: lanes 0 and 1 still too far left -> +8, +6.
                         # Tune with TRIM <lane> <mm>
TOE_IN_DEG = 5           # outer lanes: turn this much in towards the middle (lane 0 a little
                         # right, lane 2 a little left; lane 1 straight). The funnel is under
                         # the tag's center, so turning doesn't move where it drops
HOLD_GAIN = 0.4          # driving into a lane: degrees of correction per mm off the lane's line
HOLD_MAX_DEG = 15        # ...at most this much, so it stays nearly parallel to the lane
BACK_UP_MM = 250         # after dropping: reverse straight back this far before turning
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


def lane_spot(lane):
    """(offset from the tag in camera mm, heading) of the drop spot for lane 0, 1 or 2."""
    th = math.radians(nav.zone(TAG)[2])
    ux, uy = math.cos(th), math.sin(th)          # the tag's top edge direction
    if RACK_BELOW_TAG:
        gx, gy = -ux, -uy                        # tag -> rack direction
    else:
        gx, gy = ux, uy
    rx, ry = gy, -gx                             # robot's right as it faces the tag (y is down)
    side = (lane - 1) * LANE_SPACING_MM + LANE_SHIFT_MM + LANE_TRIM_MM[lane]    # lane 0: -48 mm (left), 2: +48 (right)
    off = (gx * DROP_DIST_MM + rx * side, gy * DROP_DIST_MM + ry * side)
    # Facing the tag (lanes 0 and 2 toed in by TOE_IN_DEG), shifted sideways so the robot's
    # tag is in front of the middle of that lane's opening.
    facing = math.degrees(math.atan2(-gy, -gx)) + (1 - lane) * TOE_IN_DEG   # + = clockwise = right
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


def line_up(lane):
    """Like the drop zones: drive to a point LANE_APPROACH_MM straight out from the lane's
    opening, turn to face the tag square-on, drive straight in, and square up if it came in
    crooked.
    Then it says how close it got."""
    if nav.zone(TAG) is None:
        say("the camera hasn't seen the drawing tag (ID 4)")
        return False
    off, facing = lane_spot(lane)
    t = nav.zone(TAG)
    say("lane %d: spot x %d, y %d, facing %d" % (lane, t[0] + off[0], t[1] + off[1], facing))
    x, y = t[0] + off[0], t[1] + off[1]
    th = math.radians(facing)
    if not nav.go_to(x - LANE_APPROACH_MM * math.cos(th), y - LANE_APPROACH_MM * math.sin(th),
                     s.PARK_TOLERANCE_MM):
        say("lane %d: couldn't reach the start of the straight run: going straight in" % lane)
    elif not nav.face(facing):
        return False
    ok = _drive_lane(x, y, facing, s.PARK_TOLERANCE_MM)
    p = s._fresh_pose()
    if ok and p is not None and abs((p[2] - facing + 180) % 360 - 180) > SQUARE_DEG:
        say("lane %d: came in %d deg crooked, squaring up" % (lane, (p[2] - facing + 180) % 360 - 180))
        nav.face(facing)
    err = _errors(lane)
    if err is not None:
        short, side = err
        p = nav.pose()
        say("lane %d: %d mm %s, %d mm %s of the lane, %s"
            % (lane, abs(short), "short" if short > 0 else "past the spot",
               abs(side), "right" if side > 0 else "left",
               "heading %d (want %d)" % (p[2], facing) if p else "heading unknown"))
    return ok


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
                s.go_home(home)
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
    s.go_home(home)


def main():
    global DROP_DIST_MM, LANE_SPACING_MM, LANE_SHIFT_MM
    net.connect()
    home = s.wait_for_robot()
    say("ready. Rack %s the tag, stop %d mm out, lanes %d mm apart. Already in the lanes: %s "
        "(RESET to empty, FILL a b c to set). Next: %s"
        % ("below" if RACK_BELOW_TAG else "above", DROP_DIST_MM, LANE_SPACING_MM, filled,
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
            elif w == "HOME":
                s.go_home(home)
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
