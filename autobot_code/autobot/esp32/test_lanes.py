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
#    L0, L1, L2   drive to that lane, drop the loaded marble, back out, go home
#    LINE 1       only line up with lane 1 and stay there (to look at the alignment)
#    DROP         drop the marble right here          BACK   back out straight
#    S            read the loaded marble's color, put it in the lane that needs it next
#                 (goal grid from goal_reader.py, else GOAL_GRID below)
#    DIST 300     set how far from the tag it stops (mm), SPACE 50 lane spacing, SHIFT 0 sideways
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
DROP_DIST_MM = 300       # robot's tag center -> drawing tag center when it drops. The lane mouths
                         # are ~215 mm from the tag center; the robot's tag sits behind its drop
                         # chute, so it stops farther out. Too far: marble lands short of the
                         # rack -> smaller. Robot hits the rack -> bigger.
LANE_SPACING_MM = 50     # lane center to lane center at the wide mouth
LANE_SHIFT_MM = 0        # moves all 3 lanes sideways (+ = robot's right as it faces the tag), if
                         # the rack isn't centered under the tag (in the photo it's ~8 mm left: -8)
BACK_UP_MM = 250         # after dropping: reverse straight back this far before turning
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
    facing = math.degrees(math.atan2(-gy, -gx))  # robot faces the tag: rack -> tag
    rx, ry = gy, -gx                             # robot's right as it faces the tag (y is down)
    side = (lane - 1) * LANE_SPACING_MM + LANE_SHIFT_MM
    off = (gx * DROP_DIST_MM + rx * side, gy * DROP_DIST_MM + ry * side)
    return off, facing


def line_up(lane):
    if nav.zone(TAG) is None:
        say("the camera hasn't seen the drawing tag (ID 4)")
        return False
    off, facing = lane_spot(lane)
    t = nav.zone(TAG)
    say("lane %d: spot x %d, y %d, facing %d" % (lane, t[0] + off[0], t[1] + off[1], facing))
    # Comes in from APPROACH_MM farther out, turns to face the tag there, then only drives
    # straight in (never turns in place near the rack, so it doesn't push it).
    ok = s.park(TAG, off, facing, into_box=True)
    p = nav.pose()
    if ok and p is not None:
        # how far off the lane line it ended up (sideways), so you can see if it's lined up
        th = math.radians(facing)
        side = -(p[0] - t[0] - off[0]) * math.sin(th) + (p[1] - t[1] - off[1]) * math.cos(th)
        say("lined up with lane %d: %d mm %s of it, heading %d (want %d)"
            % (lane, abs(side), "right" if side > 0 else "left", p[2], facing))
    return ok


def deliver(lane, home, color="the"):
    if line_up(lane):
        s.drop()
        say("dropped %s marble in lane %d, backing out" % (color, lane))
        nav.back_up(BACK_UP_MM)
        s.go_home(home)
        return True
    say("couldn't line up with lane %d: going home, marble still loaded" % lane)
    s.go_home(home)
    return False


# ---------- S: which lane needs this color next ----------
filled = [0, 0, 0]       # marbles already in each lane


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


def sort_one(home):
    color, detail = s.read_color()
    say("read %s (%s)" % (color or "unknown", detail))
    lane = lane_for(color) if color else None
    if lane is None:
        say("no lane needs %s next (%s): dropping it at home"
            % (color or "an unknown color", ", ".join(next_wanted())))
        s.drop()
        return
    if deliver(lane, home, color):
        filled[lane] += 1
    say("next: " + ", ".join(next_wanted()))


def main():
    global DROP_DIST_MM, LANE_SPACING_MM, LANE_SHIFT_MM
    net.connect()
    home = s.wait_for_robot()
    say("ready. Rack %s the tag, stop %d mm out, lanes %d mm apart. Next: %s"
        % ("below" if RACK_BELOW_TAG else "above", DROP_DIST_MM, LANE_SPACING_MM,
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
            elif w == "DROP":
                s.drop()
            elif w == "BACK":
                nav.back_up(BACK_UP_MM)
            elif w in ("S", "SORT"):
                sort_one(home)
            elif w == "DIST":
                DROP_DIST_MM = int(arg)
                say("stop distance now %d mm" % DROP_DIST_MM)
            elif w == "SPACE":
                LANE_SPACING_MM = int(arg)
                say("lane spacing now %d mm" % LANE_SPACING_MM)
            elif w == "SHIFT":
                LANE_SHIFT_MM = int(arg)
                say("lane shift now %d mm" % LANE_SHIFT_MM)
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
        except (TypeError, ValueError):
            say("%s needs a number, e.g. DIST 300 / LINE 1" % w)
        drive.halt()


try:
    main()
finally:
    drive.halt()
