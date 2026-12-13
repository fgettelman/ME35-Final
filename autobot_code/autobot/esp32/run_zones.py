# run_zones.py - the real zone run, on its own: no typing.
# The RC bot drops some marbles into the funnel; then GO is pressed on the remote controller
# (an MQTT message on TOPIC_GO, any text). From then on the autobot, one marble at a time:
#   reads the color -> if a zone still needs that color: slots into that zone's drop box,
#   drops it, backs out straight, drives home -> otherwise drops it at home (reject pile)
# until zones A, B and C each have their marble, or the funnel looks empty.
# Zone colors come from Milan's message on TOPIC_DROP (arena/drop), e.g.
#   {"A": "red", "B": "white", "C": "blue"}
# It needs that message and GO, in either order; a GO sent before it started still counts.
#
# Laptop: python test_drive_to_tag.py (camera; you can also type GO there to test).
# Board: set RUN = "run_zones" in boot_main.py and copy it to the board root as main.py.
#   Needs in /autobot: config.py, secrets.py, net.py, nav.py, drive.py, beep.py, sorter.py,
#   run_zones.py, calib.json
import sys
sys.path.append("/autobot")
import time
import sorter as s           # first: it sets up the servo before the motors (see sorter.py)
import config as c
import net
import nav
import drive

s.PREFIX = "run_zones"
say = s.say

EMPTY_READS = 3      # this many unknown readings in a row = the funnel is empty: stop
MAX_MARBLES = 40     # safety: stop after reading this many marbles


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


def main():
    net.connect()
    home = s.wait_for_robot()
    say("robot seen at x %d, y %d" % (int(home[0]), int(home[1])))
    wait_for_start()
    todo = {z: col for col, z in s.ZONE_FOR_COLOR.items()}       # zone -> color it needs
    say("GO! filling %s" % ", ".join("%s with %s" % (z, todo[z]) for z in sorted(todo)))
    s.go_home(home)                                                 # start from the home spot

    unknown = 0
    for n in range(1, MAX_MARBLES + 1):
        if not todo:
            break
        net.check()
        if s.check_zone_colors():                                   # new colors mid-run
            todo = {z: col for col, z in s.ZONE_FOR_COLOR.items() if z in todo}
        color, detail = s.read_color()
        say("marble %d: %s (%s)" % (n, color or "unknown", detail))

        if color is None:
            unknown += 1
            if unknown >= EMPTY_READS:
                say("%d unknown readings in a row: the funnel looks empty, stopping" % unknown)
                break
            say("unknown color: dropping it at home")
            s.drop()
            continue
        unknown = 0

        zone = s.ZONE_FOR_COLOR.get(color)
        if zone is None or zone not in todo:
            say("%s isn't needed (%s): dropping it at home"
                % (color, "zone %s already done" % zone if zone else "no zone wants it"))
            s.drop()
            continue
        if s.deliver(color, zone, home):
            del todo[zone]
            say("zone %s done. Still to fill: %s" % (zone, ", ".join(sorted(todo)) or "nothing"))

    if todo:
        say("stopped with zones %s still empty" % ", ".join(sorted(todo)))
    else:
        say("all zones filled!")
    drive.halt()


try:
    main()
finally:
    drive.halt()                             # never leave the motors running
