# test_sort.py - one marble at a time, by hand: drop a marble in the funnel and type S.
#
# 1. On the laptop:  python test_drive_to_tag.py   (camera + the "go to>" prompt)
# 2. Put the robot at home with its tag in view. Run this file (Thonny: open + Run), or set
#    RUN = "test_sort" in boot_main.py and copy it to the board as main.py for battery.
#    Needs in /autobot: config.py, secrets.py, net.py, nav.py, drive.py, beep.py, sorter.py,
#    calib.json
# 3. Load the funnel, then type S at the laptop's prompt. From home it reads each marble:
#    a color a zone still needs -> drives into that drop box, drops it, backs out, comes home;
#    anything else (no zone for that color, or that zone already has its marble, or unreadable)
#    -> dropped right there at home. Then it reads the next one, until A, B and C each have one
#    marble, or the funnel is empty. STOP (at the prompt) stops it between marbles.
#    The GO button (RC controller) does the same as S.
#    RESET: the zones are empty again (do it before a new run). Zone colors: sorter.ZONE_FOR_COLOR,
#    or the newest message on arena/drop.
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


EMPTY_READS = 3          # this many unreadable marbles in a row = the funnel is empty
EMPTY_SPINS = 2          # reads "empty": drops (spins) this many times first, in case it is a red
                         # marble (they read the same); still "empty" after that = funnel empty
MAX_DISCARDS = 20        # drop at most this many unneeded marbles in a row, then stop
SETTLE_MS = 500          # after a drop: let the next marble roll into place
done = set()             # zones that already have their marble (RESET empties this)


def needed():
    """Zones still waiting, e.g. ['A: red', 'C: green']."""
    return ["%s: %s" % (z, col) for col, z in sorted(s.ZONE_FOR_COLOR.items(), key=lambda i: i[1])
            if z not in done]


def sort_all(home):
    """S: from home, works through the funnel one marble at a time. Needed -> its zone and back
    home; not needed -> dropped at home. Until every zone has one marble or the funnel is empty."""
    if nav.pose() is None:
        say("the camera can't see the robot's tag: not moving")
        return
    unknown = discards = empties = 0
    guessed_red = False
    while len(done) < len(s.ZONE_FOR_COLOR):
        net.check()
        s.check_zone_colors()
        cmd = net.inbox.pop(s.TOPIC_TEST, None)
        if cmd is not None and str(cmd).strip().upper() in ("STOP", "Q"):
            say("S stopped (STOP). Still needed: %s" % ", ".join(needed()))
            return
        color, detail = s.read_marble()
        say("read %s (%s)" % (color or "unknown", detail))
        red_zone = s.ZONE_FOR_COLOR.get("red")
        if (color is None and "empty slot" in detail and not guessed_red
                and red_zone is not None and red_zone not in done):
            # a red marble reads almost exactly like an empty slot: zone needs red -> take it as red
            say("reads empty, but a red marble reads the same and zone %s needs red: taking it as red"
                % red_zone)
            color, guessed_red = "red", True
        elif color is not None:
            guessed_red = False
        if color is None:
            unknown += 1
            empty = "empty slot" in detail
            if empty:
                empties += 1
            if (empty and empties > EMPTY_SPINS) or (not empty and unknown >= EMPTY_READS):
                say("the funnel looks empty: fill it and press GO (or type S). Still needed: %s"
                    % ", ".join(needed()))
                return
            if empty:
                say("looks empty, but a red marble reads the same: dropping it just in case "
                    "(%d of %d)" % (empties, EMPTY_SPINS))
        else:
            unknown = empties = 0
            zone = s.ZONE_FOR_COLOR.get(color)
            if zone is not None and zone not in done:
                discards = 0
                if s.deliver(color, zone, home):     # drops it in the box, backs out, comes home
                    done.add(zone)
                    say("zone %s done. Still needed: %s" % (zone, ", ".join(needed()) or "nothing"))
                continue
        discards += 1
        if discards > MAX_DISCARDS:
            say("dropped %d marbles in a row that no zone needs: stopping" % MAX_DISCARDS)
            return
        why = ("no zone wants %s" % color if color and s.ZONE_FOR_COLOR.get(color) is None
               else "zone %s already has its %s" % (s.ZONE_FOR_COLOR.get(color), color) if color
               else "unreadable")
        say("not needed (%s): dropping it here at home" % why)
        s.drop()
        time.sleep_ms(SETTLE_MS)
    say("all zones have their marble: %s" % ", ".join(
        "%s %s" % (z, col) for col, z in sorted(s.ZONE_FOR_COLOR.items(), key=lambda i: i[1])))


def main():
    net.connect()
    home = s.wait_for_robot()
    say("start = x %d, y %d, heading %d. Colors: %s. Load a marble and type S"
        % (int(home[0]), int(home[1]), int(home[2]), s.ZONE_FOR_COLOR))
    net.inbox.pop(s.TOPIC_TEST, None)
    net.inbox.pop(c.TOPIC_GO, None)          # a GO from before it was ready doesn't count

    while True:
        net.check()
        s.check_zone_colors()
        cmd = net.inbox.pop(s.TOPIC_TEST, None)
        if c.TOPIC_GO in net.inbox:          # the GO button (RC controller) = typing S
            net.inbox.pop(c.TOPIC_GO, None)
            say("GO button pressed: sorting (same as S)")
            cmd = "S"
        if cmd is None:
            time.sleep_ms(50)
            continue
        cmd = str(cmd).strip().upper()
        say("received %s" % cmd)

        if cmd in ("S", "SORT"):
            sort_all(home)
        elif cmd == "RESET":
            done.clear()
            say("zones empty again. Needed: %s" % ", ".join(needed()))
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
            say("unknown command %r: use S, RESET, A, B, C, F, HOME or WHERE" % cmd)


if s.AUTO_START:                             # False when run_all.py imports this file
    try:
        main()
    finally:
        drive.halt()                             # never leave the motors running
