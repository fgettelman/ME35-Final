# run_all.py - the whole run, on its own: drop boxes AND the drawing, then the photo.
#
# Waits for the zone colors (Milan's arena/drop) and GO (team1/go), in either order.
# Phase 1, drop boxes: from home, reads each marble; a zone still needs it -> into that box and
#   back home; anything else -> dropped at home. Until A, B and C each have their marble.
# Phase 2, the drawing: test_lanes' S (lanes fill back row first; marbles no lane can take are
#   dropped facing away from the drawing). Ends at home, then tells tracker.py to save drawing.jpg.
# Reads "empty": spins (discards) up to 2 times first, in case it is a red marble (they read the
#   same). Still empty: waits at home saying "OUT OF MARBLES" with what is still needed, until
#   the GO button is pressed (or S typed) after refilling.
# STOP (typed at the laptop's prompt) ends the run between marbles.
#
# It uses the same code as the tests, so tuning there carries over:
#   zones: sorter.py (deliver)     drawing: test_lanes.py (lanes, alignment, lane_for, ...)
#
# Laptop: python test_drive_to_tag.py (camera, needs the goal grid on team1/goal from goal_reader.py;
#   you can type GO there to test).
# Board: RUN = "run_all" in boot_main.py, copied to the board root as main.py.
#   Needs in /autobot: config.py, secrets.py, net.py, nav.py, drive.py, beep.py, sorter.py,
#   test_lanes.py, run_all.py, calib.json
import sys
sys.path.append("/autobot")
import time
import sorter as s           # first: it sets up the servo before the motors (see sorter.py)
s.AUTO_START = False         # import test_lanes for its code only, without starting its prompt
import config as c
import net
import nav
import drive
import test_lanes as tl

s.PREFIX = "run_all"
say = s.say

MAX_FAILS = 3            # couldn't reach a zone this many times in a row: stop
MAX_REJECTS = 25         # dropped this many marbles in a row that no zone needs: stop
EMPTY_READS = 3          # this many unreadable readings in a row = the funnel is empty
SETTLE_MS = 500          # after a drop: let the next marble roll into place
done = set()             # zones that already have their marble


def zones_left():
    return ["%s: %s" % (z, col) for col, z in sorted(s.ZONE_FOR_COLOR.items(), key=lambda i: i[1])
            if z not in done]


def progress():
    return "zones still needed: %s. Drawing next: %s" % (
        ", ".join(zones_left()) or "none", ", ".join(tl.next_wanted()))


def stop_typed():
    cmd = net.inbox.pop(s.TOPIC_TEST, None)
    return cmd is not None and str(cmd).strip().upper() in ("STOP", "Q")


def wait_for_start():
    """Waits for the zone colors (TOPIC_DROP) and GO (TOPIC_GO), in either order."""
    told = 0
    while True:
        net.check()
        s.check_zone_colors()
        go = c.TOPIC_GO in net.inbox
        if go and s.zones_received:
            net.inbox.pop(c.TOPIC_GO, None)
            return
        if time.ticks_diff(time.ticks_ms(), told) > 10000:     # remind every 10 s
            told = time.ticks_ms()
            say("waiting for %s" % " and ".join(
                [w for w, ok in (("the zone colors on %s" % c.TOPIC_DROP, s.zones_received),
                                 ("GO on %s" % c.TOPIC_GO, go)) if not ok]))
        time.sleep_ms(c.LOOP_MS)


def wait_for_marbles(why=""):
    """At home, out of marbles: says so (and what is still needed) every 15 s until the GO
    button is pressed or S / GO is typed: then returns True. STOP returns False.
    (It doesn't carry on by itself from the sensor: a red marble and an empty slot read the same.)"""
    net.inbox.pop(c.TOPIC_GO, None)          # a press from before it got home doesn't count
    told = 0
    while True:
        net.check()
        cmd = net.inbox.pop(s.TOPIC_TEST, None)
        if cmd is not None:
            cmd = str(cmd).strip().upper()
            if cmd in ("STOP", "Q"):
                say("stopped while waiting for marbles. " + progress())
                return False
            if cmd in ("S", "SORT", "GO"):
                say("%s typed: carrying on. %s" % (cmd, progress()))
                return True
        if c.TOPIC_GO in net.inbox:
            net.inbox.pop(c.TOPIC_GO, None)
            say("GO button: carrying on. " + progress())
            return True
        if told == 0 or time.ticks_diff(time.ticks_ms(), told) > 15000:     # remind every 15 s
            told = time.ticks_ms()
            say("OUT OF MARBLES: fill the funnel%s, then press the GO button (or type S). %s"
                % (why, progress()))
        time.sleep_ms(100)


tl.wait_for_reload = wait_for_marbles    # the drawing (tl.sort_one) uses this one too


def zones_phase(home):
    """Phase 1, from home: reads each marble; a zone still needs it -> into that drop box and
    back home; anything else -> dropped at home. Until A, B and C each have their marble.
    Out of marbles: waits at home for more. Returns False if it had to stop."""
    unknown = discards = fails = empties = 0
    guessed_red = False
    while len(done) < len(s.ZONE_FOR_COLOR):
        net.check()
        s.check_zone_colors()
        if stop_typed():
            say("stopped (STOP). " + progress())
            return False
        color, detail = s.read_marble()
        say("read %s (%s)" % (color or "unknown", detail))
        red_zone = s.ZONE_FOR_COLOR.get("red")
        if (color is None and "empty slot" in detail and tl.RED_FROM_EMPTY and not guessed_red
                and red_zone is not None and red_zone not in done):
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
            if (empty and empties > tl.EMPTY_SPINS) or (not empty and unknown >= EMPTY_READS):
                s.go_home(home)
                if not wait_for_marbles(" for the drop boxes"):
                    return False
                unknown = discards = empties = 0
                guessed_red = False
                continue
            if empty:
                say("looks empty, but a red marble reads the same: spinning to drop it just in "
                    "case (%d of %d)" % (empties, tl.EMPTY_SPINS))
        else:
            unknown = empties = 0
            zone = s.ZONE_FOR_COLOR.get(color)
            if zone is not None and zone not in done:
                discards = 0
                if s.deliver(color, zone, home):               # drops, backs out, goes home
                    done.add(zone)
                    fails = 0
                    say("zone %s done. Zones still needed: %s"
                        % (zone, ", ".join(zones_left()) or "none"))
                    continue
                fails += 1                                     # deliver dropped it at home
                if fails >= MAX_FAILS:
                    say("couldn't reach a zone %d times in a row: stopping. %s" % (fails, progress()))
                    return False
                continue
        discards += 1
        if discards > MAX_REJECTS:
            say("dropped %d marbles in a row that no zone needs: stopping" % MAX_REJECTS)
            return False
        say("no zone needs %s: dropping it at home" % (color or "an unreadable marble"))
        s.drop()
        time.sleep_ms(SETTLE_MS)
    say("all drop boxes done: %s. Now the drawing" % ", ".join(
        "%s %s" % (z, col) for col, z in sorted(s.ZONE_FOR_COLOR.items(), key=lambda i: i[1])))
    return True


def run(home):
    if not zones_phase(home):
        return
    tl.sort_one(home)                    # phase 2: the drawing (test_lanes' S), ends at home
    if not tl.all_full():
        say("drawing not finished. " + progress())
        return
    say("drop boxes and drawing done! Taking the photo")
    time.sleep_ms(1000)                                        # let the robot settle in the picture
    net.send(c.TOPIC_CAMERA, "capture")                        # tracker.py saves drawing.jpg
    say("asked the laptop to save drawing.jpg")


def main():
    net.connect()
    home = s.wait_for_robot()
    if not isinstance(net.inbox.get(c.TOPIC_GOAL), dict):
        say("no goal grid on %s yet (run goal_reader.py): using test_lanes.GOAL_GRID for now"
            % c.TOPIC_GOAL)
    say("ready at x %d, y %d. %s" % (int(home[0]), int(home[1]), progress()))
    wait_for_start()
    net.inbox.pop(s.TOPIC_TEST, None)
    say("GO! " + progress())
    run(home)
    drive.halt()


try:
    main()
finally:
    drive.halt()                             # never leave the motors running
