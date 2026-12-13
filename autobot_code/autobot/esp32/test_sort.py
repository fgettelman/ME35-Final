# test_sort.py - one marble at a time, by hand: drop a marble in the funnel and type S.
#
# 1. On the laptop:  python test_drive_to_tag.py   (camera + the "go to>" prompt)
# 2. Put the robot at home with its tag in view. Run this file (Thonny: open + Run), or set
#    RUN = "test_sort" in boot_main.py and copy it to the board as main.py for battery.
#    Needs in /autobot: config.py, secrets.py, net.py, nav.py, drive.py, beep.py, sorter.py,
#    calib.json
# 3. Drop a marble in the funnel, then type S at the laptop's prompt. The robot reads the color,
#    slots into that color's drop box, drops the marble, backs out and drives home.
#    A color with no zone is dropped at home. Zone colors: sorter.ZONE_FOR_COLOR, or the newest
#    message on arena/drop.
#    A, B, C drive into those boxes and back out (no drop). HOME, WHERE, F (1 s forward, no camera).
# The real run (no S, starts on GO) is run_zones.py.
import sys
sys.path.append("/autobot")
import time
import sorter as s           # first: it sets up the servo before the motors (see sorter.py)
import config as c
import net
import nav
import drive

s.PREFIX = "test_sort"
say = s.say


def sort_one(home):
    if nav.pose() is None:
        say("the camera can't see the robot's tag: not moving")
        return
    color, detail = s.read_color()
    zone = s.ZONE_FOR_COLOR.get(color)
    say("read %s (%s)" % (color or "unknown", detail))
    if zone is None:
        say("%s has no zone: dropping it here at home" % (color or "unknown color"))
        s.drop()
        return
    s.deliver(color, zone, home)
    say("load the next marble and type S")


def main():
    net.connect()
    home = s.wait_for_robot()
    say("start = x %d, y %d, heading %d. Colors: %s. Load a marble and type S"
        % (int(home[0]), int(home[1]), int(home[2]), s.ZONE_FOR_COLOR))
    net.inbox.pop(s.TOPIC_TEST, None)

    while True:
        net.check()
        s.check_zone_colors()
        cmd = net.inbox.pop(s.TOPIC_TEST, None)
        if cmd is None:
            time.sleep_ms(50)
            continue
        cmd = str(cmd).strip().upper()
        say("received %s" % cmd)

        if cmd == "SORT":
            sort_one(home)
        elif cmd == "WHERE":
            s.where()
        elif cmd == "F":                     # motors only, no camera: 1 s forward at NAV_SPEED
            say("driving forward 1 s at %d%%, no camera" % c.NAV_SPEED)
            drive.motors(c.NAV_SPEED, c.NAV_SPEED)
            time.sleep_ms(1000)
            drive.halt()
            say("F done")
        elif cmd in ("A", "B", "C"):
            if nav.zone(cmd) is None:
                say("the camera hasn't seen zone %s's tag yet" % cmd)
            else:
                ok = s.park(cmd, s.ZONE_OFFSET_MM, s.ZONE_HEADING, into_box=True)
                say("zone %s: %s" % (cmd, "arrived" if ok else "gave up"))
                if ok:
                    say("backing out of the box")
                    nav.back_up(s.BACK_UP_MM)
        elif cmd == "HOME":
            s.go_home(home)
        else:
            say("unknown command %r: use S, A, B, C, F, HOME or WHERE" % cmd)


try:
    main()
finally:
    drive.halt()                             # never leave the motors running
