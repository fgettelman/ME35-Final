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
ZONE_OFFSET_MM = (140, 0)    # zones A/B/C: 65 mm right of the tag's right edge, level with it
                             # (was 175: moved 35 mm closer)
ZONE_HEADING = 180           # ...facing LEFT (towards the tag), then drops in the blue box
# Home is found from the HOME tag (ID 5) on the floor, so it stays right if the camera moves.
# Offset and heading are measured with the tag as it lies now (its top edge pointing right on
# screen, heading 0); if the tag or the camera is turned, they turn with it.
HOME_OFFSET_MM = (-259, -126) # robot's tag from the HOME tag's center: 259 mm left, 126 mm up
                             # (measured 2026-12-13 with WHERE, robot on home)
HOME_HEADING = -90           # ...pointing UP
HOME_APPROACH = False        # (not used by go_home any more)
HOME_SPOT = None             # None = use the HOME tag (above). A fixed spot in camera mm, e.g.
                             # (1860, 1354), only if the tag can't be used: it breaks if the camera moves.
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
        if best == "empty":              # calibrate_empty.py: what the slot looks like with no marble
            return None, "%s, empty slot (%.3f)" % (shares, best_d)
        return best, "%s, distance %.3f" % (shares, best_d)
    r, g, b = f[0], f[1], f[2]                            # no calibration: rough guess
    if max(r, g, b) - min(r, g, b) < 0.08:
        return None, shares + ", no clear color (rough guess)"
    return {r: "red", g: "green", b: "blue"}[max(r, g, b)], shares + " (rough guess)"


# ---------- Careful reading: used by test_sort.py, run_zones-style loops and test_lanes.py ----------
BRIGHT_WEIGHT = 4        # brightness counts this much more than the color shares when matching:
                         # an empty slot has almost the same color as a red marble (R .49 G .34 vs
                         # .50 .33) and black is close too; only brightness tells them apart
                         # (red ~0.115, empty ~0.104, black ~0.076)
AMBIGUOUS = 0.02         # two closest colors within this of each other = "unsure"
READS = 3                # read_marble(): reads this many times...
READ_GAP_MS = 150        # ...this far apart, and uses a color only if it came up at least twice


def _dist(f, ref):
    w = (1, 1, 1, BRIGHT_WEIGHT)
    return sum((wi * (a - b)) ** 2 for wi, a, b in zip(w, f, ref)) ** 0.5


def read_once():
    """One reading: (color or None, detail). None if the slot is empty (calibrate_empty.py),
    it matches nothing, or it is between two colors."""
    if not CALIB:
        return read_color()
    f = features()
    shares = "R=%.2f G=%.2f B=%.2f bright=%.3f" % tuple(f)
    d = sorted((_dist(f, ref), name) for name, ref in CALIB.items())
    best_d, best = d[0]
    if best == "empty":
        return None, "%s, empty slot (%.3f)" % (shares, best_d)
    if best_d > c.MAX_DISTANCE:
        return None, "%s, closest %s but too far (%.3f)" % (shares, best, best_d)
    if len(d) > 1 and d[1][0] - best_d < AMBIGUOUS:
        return None, "%s, between %s (%.3f) and %s (%.3f)" % (shares, best, best_d,
                                                               d[1][1], d[1][0])
    return best, "%s, %s %.3f" % (shares, best, best_d)


def read_marble():
    """Reads the loaded marble READS times; a color counts only if at least two readings agree.
    Returns (color or None, detail); detail contains "empty slot" when the funnel is empty."""
    seen = []
    last = ""
    for i in range(READS):
        color, last = read_once()
        seen.append("empty" if "empty slot" in last else color)
        if seen.count("empty") >= 2:
            return None, last
        if color is not None and seen.count(color) >= 2:
            return color, "%s (%s)" % (last, "/".join(str(x) for x in seen))
        time.sleep_ms(READ_GAP_MS)
    return None, "%s (%s)" % (last, "/".join(str(x) for x in seen))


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
AUTO_START = True             # test_sort.py / test_lanes.py start their prompt when imported;
                              # run_all.py sets this False first, to only borrow their code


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


HOME_TOL_MM = 50       # home counts as reached when the robot's tag is this close to the spot
HOME_TRIES = 3         # drive attempts before giving up


def home_spot(start):
    """Where home is, in camera mm: next to the HOME tag (or HOME_SPOT if set; the start spot
    if the camera hasn't seen the tag)."""
    if HOME_SPOT is not None:
        return HOME_SPOT
    t = nav.zone("home")
    if t is not None:
        a = math.radians(t[2])               # the tag's turn (0 when it lies as measured)
        dx, dy = HOME_OFFSET_MM
        return (t[0] + dx * math.cos(a) - dy * math.sin(a), t[1] + dx * math.sin(a) + dy * math.cos(a))
    say("the camera hasn't seen the HOME tag (ID 5): using the start spot as home")
    return (start[0], start[1])


def home_heading():
    """HOME_HEADING, turned with the HOME tag (if the camera sees it)."""
    t = nav.zone("home") if HOME_SPOT is None else None
    return HOME_HEADING + (t[2] if t is not None else 0)


def _fresh_pose():
    """The robot's pose from a camera picture taken after it stopped (the camera lags a little)."""
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < 400:
        net.check()
        time.sleep_ms(c.LOOP_MS)
    return nav.pose()


def go_home(start):
    """Drives to the home spot and CHECKS it got there: measures the distance with a fresh
    camera picture, and if it's more than HOME_TOL_MM off, points at the spot and tries again.
    Then turns to HOME_HEADING. Says how far from the spot it ended up. Returns True if home."""
    x, y = home_spot(start)
    say("driving home to x %d, y %d" % (x, y))
    off = None
    for attempt in range(1, HOME_TRIES + 1):
        nav.go_to(x, y, PARK_TOLERANCE_MM)
        p = _fresh_pose()
        if p is None:
            say("home: the camera can't see the robot")
            continue
        off = ((p[0] - x) ** 2 + (p[1] - y) ** 2) ** 0.5
        if off <= HOME_TOL_MM:
            break
        say("home try %d: stopped at x %d, y %d, %d mm from the spot: trying again"
            % (attempt, p[0], p[1], off))
        nav.face(math.degrees(math.atan2(y - p[1], x - p[0])))   # point at it, then drive straight
    if off is None or off > HOME_TOL_MM:
        say("could NOT get home (%s): put it back by hand"
            % ("lost the robot" if off is None else "still %d mm off" % off))
        return False
    nav.face(home_heading())
    p = _fresh_pose() or p
    off = ((p[0] - x) ** 2 + (p[1] - y) ** 2) ** 0.5
    say("home: robot at x %d, y %d, heading %d = %d mm from the spot" % (p[0], p[1], p[2], off))
    return True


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
