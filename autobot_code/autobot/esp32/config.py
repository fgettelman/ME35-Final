# config.py - every setting in one place. Change these to match your robot.

# ---------- Wi-Fi and MQTT ----------
# The Wi-Fi name and password live in secrets.py (not on GitHub), the same file the RC bot uses:
#   SSID = "..."
#   PWD = "..."
# Copy it to the board next to config.py (in /autobot) or at the root.
try:
    import secrets
except ImportError:
    secrets = None


def _secret(names):
    """The first of these names that secrets.py defines (any of the usual spellings)."""
    if secrets is None:
        raise ImportError("no secrets.py on the board: copy it to / or /autobot")
    for name in names:
        value = getattr(secrets, name, None)
        if value is not None:
            return value
    raise AttributeError("secrets.py needs one of %s. It has: %s"
                         % (names, [n for n in dir(secrets) if not n.startswith("_")]))


WIFI_SSID = _secret(("SSID", "ssid", "WIFI_SSID", "wifi_ssid"))
WIFI_PASS = _secret(("PWD", "pwd", "PASSWORD", "password", "WIFI_PASS", "WIFI_PASSWORD", "PASS"))
MQTT_BROKER = "10.5.14.187" # arena broker (sends the drop zones)
# MQTT_BROKER = "10.5.13.148" #mia
# MQTT_BROKER = "10.5.10.52" #maggie
CLIENT_ID = "team1-autobot"

TOPIC_DROP = "goal"              # the arena's shared topic for the zone colors {"A": .., "B": .., "C": ..}
TOPIC_GOAL = "team1/goal"        # sent by goal_reader.py on the laptop
TOPIC_GO = "team1/go"            # GO button on the RC controller: pressed ONCE, after the RC bot run
TOPIC_STATUS = "team1/status"    # the autobot says what it is doing
TOPIC_CAMERA = "team1/camera"    # tells tracker.py (or camera.py) to take the photo
TOPIC_POSE = "team1/pose"        # tracker.py: where the robot and the zone markers are
MQTT_KEEPALIVE = 60              # seconds; net.py pings the broker 3 times in this time

# ---------- Pins ----------
I2C_SDA = 21          # VEML6040 on Grove port 2 (the board's I2C port)
I2C_SCL = 22
# SENSOR_LED = 4        # white LED next to the sensor (the VEML6040 has no light)
SERVO_PIN = 4        # servo that turns the wheel
BUZZER_PIN = 23      # the board's speaker

# Motor driver with two inputs per motor (no enable pin): PWM on IN1 = forward, on IN2 = backward.
# If a wheel turns the wrong way, swap its two numbers.
LEFT_IN1, LEFT_IN2 = 14, 27      # "motor 2" on the board
RIGHT_IN1, RIGHT_IN2 = 13, 12    # "motor 1" on the board

# ---------- Servo wheel (two slots, 180 degrees apart) ----------
# The servo rests at 0 or 180. Each drop turns it to the other end (wheel.py).
SERVO_WAIT_MS = 700   # time for a 180 degree turn

# ---------- Color sensor ----------
COLORS = ["red", "white", "green", "blue", "black"]   # use Milan's color list
SAMPLES = 5           # readings averaged per marble
BRIGHT_SCALE = 10000  # brings brightness to about the same size as the color ratios
MAX_DISTANCE = 0.15   # farther than this from every color = "unknown"
CAL_MARBLES = 3       # marbles per color used by calibrate.py

# ---------- Driving (timed, no encoders) ----------
SPEED = 60            # percent
LEFT_TRIM = 1.0       # lower one side if the robot drifts
RIGHT_TRIM = 1.0
MS_PER_FOOT = 1500    # measure: time to drive 1 ft at SPEED
MS_PER_90 = 700       # measure: time to turn 90 degrees at SPEED
PAUSE_MS = 300        # stop between moves

# ---------- Camera navigation (nav.py) ----------
# The overhead camera (laptop/tracker.py) sees the robot's ArUco tag and the floor tags,
# and sends positions in mm (it knows the printed tag size).
NAV_SPEED = 45        # percent, driving towards a target
NAV_SLOW_SPEED = 30   # percent, once closer than SLOW_MM
SLOW_MM = 200         # slow down this far from a target
STEER_GAIN = 0.6      # motor percent added/removed per degree off course while driving
TURN_IN_PLACE_DEG = 25  # more off course than this: stop and turn in place first
TURN_GAIN = 0.5       # motor percent per degree while turning in place...
TURN_MIN = 25         # ...but at least this (or the motors stall)...
TURN_MAX = 45         # ...and at most this (or it overshoots, the camera lags a little)
FACE_TOL_DEG = 8      # close enough when turning to a heading
SETTLE_DEG = 15       # closer than this: turn in short taps...
TAP_MS = 120          # ...of this long...
SETTLE_MS = 100       # ...then wait this long for the camera to catch up
NEAR_MM = 80          # this close to a target: no more turning around (no circling)
TURN_SIGN = 1         # set to -1 if the robot turns AWAY from its target
ZONE_STOP_MM = 40     # stop this close to a zone tag (tune so the exit hole is over the zone)
DOCK_STOP_MM = 30     # stop this close to the start position
POSE_TIMEOUT_MS = 500   # camera hasn't seen the robot for this long: stop
LOST_WAIT_MS = 300      # ...still lost after this: retrace the last moves backwards
BACKTRACK_MS = 3000     # how much of the last driving it remembers to retrace
MAX_RESCUES = 3         # left the picture this many times on one move: give up on it
LOST_BACKUP_MS = 1500   # lost: drive straight towards the middle of the picture this long
LOST_EXTRA_MS = 400     # ...and once it's seen again, keep going this long (off the edge)
DRIVE_IN_MAX_STEER = 10 # driving into a drop box: steer at most this much (no turning)
BACKUP_MS_PER_100MM = 1500  # backing up: time limit per 100 mm, if the camera loses it
NAV_TIMEOUT_MS = 30000  # give up on one move after this long
LOOP_MS = 50

# ---------- Drawing: 3-lane grid in front of the drawing tag (ID 4) ----------
# The tag's top edge ("front") points at the grid and the robot. The robot comes in facing the
# tag, stops DRAW_STOP_MM in front of it, lined up with a lane, and drops. Marbles roll down
# the lane towards the tag and stack. Lanes are the columns of goal.jpg.
DRAW_STOP_MM = 150    # "x": robot tag to drawing tag distance when dropping
DRAW_APPROACH_MM = 150  # first stop this much farther out, so the last bit is a straight line
LANE_STOP_MM = 15     # how close is close enough to the drop point
# Sideways offset of each lane (column 0, 1, 2 of goal.jpg), in mm, + = robot's right
# as it faces the tag. Measure your printed grid.
LANE_OFFSETS_MM = [-40, 0, 40]
# Which row of goal.jpg each lane fills first, second, third. The first marble rolls all
# the way to the tag end. [0, 1, 2] = the top row of goal.jpg is at the tag end.
LANE_FILL_ROWS = [0, 1, 2]
