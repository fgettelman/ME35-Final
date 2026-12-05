# config.py - every setting in one place. Change these to match your robot.

# ---------- Wi-Fi and MQTT ----------
WIFI_SSID = "your-wifi"
WIFI_PASS = "your-password"
MQTT_BROKER = "192.168.1.10"     # ask Milan
CLIENT_ID = "team1-autobot"

TOPIC_DROP = "arena/drop"        # Milan's topic for {"A": .., "B": .., "C": ..}  (ask Milan)
TOPIC_GOAL = "team1/goal"        # sent by goal_reader.py on the laptop
TOPIC_GO = "team1/go"            # sent by the "go" button on the RC controller
TOPIC_STATUS = "team1/status"    # the autobot says what it is doing
TOPIC_CAMERA = "team1/camera"    # tells camera.py to take the photo

# ---------- Pins ----------
I2C_SDA = 21          # VEML6040
I2C_SCL = 22
SENSOR_LED = 4        # white LED next to the sensor (the VEML6040 has no light)
SERVO_PIN = 18        # servo that turns the wheel

# Motor driver (L298N style): enable pin (speed) + two direction pins per motor
LEFT_EN, LEFT_IN1, LEFT_IN2 = 25, 26, 27
RIGHT_EN, RIGHT_IN1, RIGHT_IN2 = 32, 33, 19

# ---------- Servo wheel angles (degrees) ----------
ANGLE_INTAKE = 0      # pocket under the loading hole
ANGLE_SENSOR = 60     # pocket under the VEML6040
ANGLE_HOLD = 90       # pocket closed, marble stays in while driving
ANGLE_EXIT = 150      # pocket over the exit hole, marble falls out
SERVO_WAIT_MS = 500   # time for the servo to get there

# ---------- Color sensor ----------
COLORS = ["red", "white", "green", "blue", "yellow"]   # use Milan's color list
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

# ---------- Routes ----------
# A route is a list of moves starting at the Loading Dock:
#   ("F", feet) forward, ("B", feet) backward, ("L", degrees) left, ("R", degrees) right
# The robot comes home by doing the route backwards, so it always ends at the dock
# facing the same way it started.
# START POSITION: at the Loading Dock, facing LEFT (towards zone C).
# These numbers are guesses: measure the arena and fix them.
ZONE_ROUTES = {
    "C": [("F", 2.0)],
    "B": [("F", 2.0), ("R", 90), ("F", 1.5)],
    "A": [("F", 2.0), ("R", 90), ("F", 3.0)],
}

# Route from the dock to the TOP-LEFT cell of the drawing, ending facing UP
DRAW_START = [("R", 90), ("F", 3.0), ("R", 90), ("F", 3.5), ("L", 90)]
CELL_FT = 0.25        # distance between drawing cells

def cell_route(row, col):
    """Route to drawing cell (row, col). Row 0 is the top row of goal.jpg."""
    return DRAW_START + [("R", 90), ("F", col * CELL_FT), ("L", 90), ("B", row * CELL_FT)]
