# sorter.py - the shared parts of the zone sorting: color sensor, servo drop, parking at the
# zones (slot into the drop box, drop, back out straight) and driving home.
# Used by run_zones.py (the real run, after GO) and test_sort.py (one marble per S typed).
# Import it BEFORE net / nav / drive: it makes the servo's PWM first (see below).
import sys
sys.path.append("/autobot")

import time
import json
import math
from machine import Pin, I2C, PWM
import config as c

# ---------- Servo FIRST (same moves as test_sensor_drop.py: rests at 180, turns to 0 to drop,
# comes back). It is made before the motors and the speaker, so it is sure to get its own
# 50 Hz PWM timer; made last, it could end up sharing the motors' 1000 Hz timer and not move.
# It starts at REST_ANGLE, where test_sensor_drop leaves it, so it doesn't move at startup.
REST_ANGLE = 180
DROP_ANGLE = 0


def _duty(angle):
    return (500 + angle * 2000 // 180) * 65535 // 20000


servo = PWM(Pin(c.SERVO_PIN), freq=50, duty_u16=_duty(REST_ANGLE))

import net
import nav
import drive

# ---------- Which color goes to which zone (change freely) ----------
ZONE_FOR_COLOR = {"red": "A", "green": "B", "blue": "C"}
# ...until Milan's message arrives on TOPIC_DROP (arena/drop), e.g.
#   {"A": "red", "B": "white", "C": "blue"}
# which replaces this. Send it any time; the newest one counts.
# Where the robot parks, as seen in the camera picture (mm; x = right, y = down) measured from
# a tag's center to the robot's tag, and which way it then faces (heading on screen:
# 0 = right, 90 = down, 180 = left, -90 = up).
# The tags are about 150 mm wide, so a tag's edge is 75 mm from its center.
ZONE_OFFSET_MM = (175, 0)    # zones A/B/C: 100 mm right of the tag's right edge, level with it
ZONE_HEADING = 180           # ...facing LEFT (towards the tag), then drops in the blue box
HOME_OFFSET_MM = (-259, -126) # (measured 2026-12-13: home is 259 mm left of / 126 mm above the HOME tag)
# was (-300, -75): home: 300 mm LEFT of the HOME tag (ID 5)'s center, level with
                             # its TOP edge (-75 = half a 150 mm tag, upwards; more negative = higher)
HOME_HEADING = -90           # ...pointing UP
HOME_APPROACH = False        # home: drive straight to the spot, then turn (no approach from below,
                             # which went towards the bottom edge of the picture)
HOME_SPOT = (1860, 1354)     # home as a fixed spot in camera mm (from WHERE, robot on home, 2026-12-13). Used instead of the
                             # HOME tag offset above. None = use the HOME tag.
APPROACH_MM = 150            # first stop this much farther out, then drives straight in, so it
                             # arrives level with the tag (centered up/down) and already facing it
PARK_TOLERANCE_MM = 30       # close enough to the parking spot
BACK_UP_MM = 300             # after dropping: reverse straight back this far before turning

# ---------- Sensor (same as test_sensor_drop.py) ----------
ADDR = 0x10
i2c = I2C(0, sda=Pin(c.I2C_SDA), scl=Pin(c.I2C_SCL), freq=100000)
if ADDR not in i2c.scan():
    print("VEML6040 (0x10) not found on SDA=%d SCL=%d: check the Grove cable" % (c.I2C_SDA, c.I2C_SCL))
    raise SystemExit
i2c.writeto_mem(ADDR, 0x00, bytes([0x20, 0x00]))   # on, 160 ms per reading
time.sleep_ms(200)

try:
    with open("calib.json") as f:
        CALIB = json.load(f)
except OSError:
    try:
        with open("/autobot/calib.json") as f:
            CALIB = json.load(f)
    except OSError:
        CALIB = None
        print("No calib.json: using rough red/green/blue guesses (run calibrate.py for real colors)")


def features():
    """Average of SAMPLES readings -> [red share, green share, blue share, brightness]."""
    total = [0, 0, 0, 0]
    for i in range(c.SAMPLES):
        time.sleep_ms(170)                                 # wait for a fresh reading
        for k, reg in enumerate((0x08, 0x09, 0x0A, 0x0B)):  # red, green, blue, white
            d = i2c.readfrom_mem(ADDR, reg, 2)
            total[k] += d[0] | (d[1] << 8)
    raw = [t // c.SAMPLES for t in total]
    rgb = (raw[0] + raw[1] + raw[2]) or 1
    return [raw[0] / rgb, raw[1] / rgb, raw[2] / rgb, raw[3] / c.BRIGHT_SCALE]


def read_color():
    """Returns (color name or None, text describing the reading)."""
    f = features()
    shares = "R=%.2f G=%.2f B=%.2f bright=%.3f" % tuple(f)
    if CALIB:
        best, best_d = None, 999
        for name, ref in CALIB.items():
            d = sum((a - b) ** 2 for a, b in zip(f, ref)) ** 0.5
            if d < best_d:
                best, best_d = name, d
        if best_d > c.MAX_DISTANCE:
            return None, "%s, closest %s but too far (%.3f)" % (shares, best, best_d)
        return best, "%s, distance %.3f" % (shares, best_d)
    r, g, b = f[0], f[1], f[2]                            # no calibration: rough guess
    if max(r, g, b) - min(r, g, b) < 0.08:
        return None, shares + ", no clear color (rough guess)"
    return {r: "red", g: "green", b: "blue"}[max(r, g, b)], shares + " (rough guess)"


# ---------- Drop (servo made at the top of the file) ----------
def _move(angle):
    servo.duty_u16(_duty(angle))
    time.sleep_ms(c.SERVO_WAIT_MS)


def drop():
    drive.halt()                         # motors off while the wheel turns
    say("dropping: servo %d -> %d -> %d (freq %d Hz)"
        % (REST_ANGLE, DROP_ANGLE, REST_ANGLE, servo.freq()))
    _move(DROP_ANGLE)    # turn to spit the marble out
    _move(REST_ANGLE)    # and back, ready for the next one


# ---------- MQTT + driving ----------
TOPIC_TEST = "team1/test_goto"           # same topic as test_drive.py / test_drive_to_tag.py
net.TOPICS = net.TOPICS + (TOPIC_TEST,)
net.on_lost = drive.halt
nav.report = net.status          # a line every second while driving (see nav.py)


PREFIX = "sorter"             # run_zones.py / test_sort.py set their own name


def say(text):
    net.status(PREFIX + ": " + text)


zones_received = False       # True once a TOPIC_DROP message has set ZONE_FOR_COLOR


def check_zone_colors():
    """Uses a new zone message from TOPIC_DROP, if one arrived. Returns True if it did."""
    global ZONE_FOR_COLOR, zones_received
    msg = net.inbox.pop(c.TOPIC_DROP, None)
    if msg is None:
        return False
    if not isinstance(msg, dict):
        say("ignored the %s message, it isn't like {\"A\": \"red\", ...}: %r" % (c.TOPIC_DROP, msg))
        return False
    new = {}
    for zone, color in msg.items():
        zone = str(zone).strip().upper()
        if zone in ("A", "B", "C") and color:
            color = str(color).strip().lower()
            if color in new:
                say("two zones want %s (%s and %s): using %s" % (color, new[color], zone, new[color]))
                continue
            new[color] = zone
    if not new:
        say("ignored the %s message, no zones A/B/C in it: %r" % (c.TOPIC_DROP, msg))
        return False
    ZONE_FOR_COLOR = new
    zones_received = True
    say("zone colors from %s: %s" % (c.TOPIC_DROP, ", ".join("%s -> %s" % (col, z)
                                                         for col, z in sorted(new.items(), key=lambda i: i[1]))))
    return True


def where():
    msg = net.inbox.get(c.TOPIC_POSE)
    zones = msg.get("zones") if isinstance(msg, dict) else None
    say("robot %s | tags seen %s" % (nav.pose(), zones))


def park(tag_name, offset, heading, into_box=False, approach=True):
    """Drives to the spot offset (mm, camera x/y) from a tag and ends up facing heading.
    Comes in along a straight line: first to a point APPROACH_MM behind the spot (as seen
    from heading), turns to heading, then drives straight to the spot.
    into_box: the last part only drives straight in (no turning, no final turn), so it slots
    into the drop box without pushing it. approach=False: no approach point, just drive
    to the spot and turn. Returns True when it got there."""
    t = nav.zone(tag_name)
    x, y = t[0] + offset[0], t[1] + offset[1]
    hx, hy = math.cos(math.radians(heading)), math.sin(math.radians(heading))
    ax, ay = x - hx * APPROACH_MM, y - hy * APPROACH_MM          # approach point
    if not approach:
        return nav.go_to(x, y, PARK_TOLERANCE_MM) and nav.face(heading)
    if not nav.go_to(ax, ay, PARK_TOLERANCE_MM):
        say("couldn't reach the approach point (off-camera?): going straight to the spot")
    elif not nav.face(heading):
        return False
    if into_box:
        return nav.drive_in(x, y, heading, PARK_TOLERANCE_MM)
    return nav.go_to(x, y, PARK_TOLERANCE_MM) and nav.face(heading)


def go_home(start):
    say("driving home")
    if HOME_SPOT is not None:
        ok = nav.go_to(HOME_SPOT[0], HOME_SPOT[1], PARK_TOLERANCE_MM) and nav.face(HOME_HEADING)
    elif nav.zone("home") is not None:
        ok = park("home", HOME_OFFSET_MM, HOME_HEADING, approach=HOME_APPROACH)
    else:                                    # no HOME tag seen: back to where it started
        say("the camera hasn't seen the HOME tag (ID 5): going back to the start spot")
        ok = nav.go_to(start[0], start[1], PARK_TOLERANCE_MM) and nav.face(HOME_HEADING)
    if ok:
        say("home")
    else:
        say("could not get home (lost the robot?): put it back by hand")
    return ok


def wait_for_robot():
    """Waits until the camera sees the robot; returns its pose (used if there's no home spot)."""
    say("waiting for the camera to see the robot's tag")
    while True:
        net.check()
        check_zone_colors()
        p = nav.pose()
        if p is not None:
            return p
        time.sleep_ms(c.LOOP_MS)


def deliver(color, zone, home):
    """Takes the loaded marble to zone: slots into the drop box, drops it, backs out straight,
    drives home. If it can't reach the zone it comes home and drops the marble there.
    Returns True if the marble went into the zone."""
    if nav.zone(zone) is None:
        say("the camera hasn't seen zone %s's tag: dropping the %s marble at home" % (zone, color))
        drop()
        return False
    say("%s -> zone %s, driving there" % (color, zone))
    if park(zone, ZONE_OFFSET_MM, ZONE_HEADING, into_box=True):
        drop()
        say("dropped %s at zone %s, backing out of the box" % (color, zone))
        nav.back_up(BACK_UP_MM)
        go_home(home)
        return True
    say("couldn't reach zone %s (timeout or lost the robot): bringing it back" % zone)
    go_home(home)
    drop()
    say("dropped the %s marble at home instead" % color)
    return False
