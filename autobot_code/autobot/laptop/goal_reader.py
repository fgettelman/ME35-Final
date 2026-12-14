# goal_reader.py - Stage 0, runs on the laptop:  python goal_reader.py
# Needs:  pip install pillow paho-mqtt
# Reads the goal image in goal_image/ (goal.png or goal.jpg), finds the color of each of the
# 9 squares and sends them to the autobot. The broker is the one in tracker.py.
import colorsys
import json
import os
from PIL import Image
import paho.mqtt.publish as publish

HERE = os.path.dirname(os.path.abspath(__file__))
TOPIC_GOAL = "team1/goal"
HERE = os.path.dirname(os.path.abspath(__file__))
GOAL_DIR = os.path.join(HERE, "goal_image")

BROKER = None                                # same broker as tracker.py
with open(os.path.join(HERE, "tracker.py")) as f:
    for line in f:
        if line.startswith("BROKER"):
            BROKER = line.split("=")[1].split("#")[0].strip().strip("\"'")
            break

# Milan's colors: red, green, blue, black, white (same names as COLORS in the robot's config.py).
# Named by hue, not by the nearest RGB value, so lighter or darker shades still work
# (e.g. a light blue square, which the nearest-RGB way read as white).
def name_color(rgb):
    h, s, v = colorsys.rgb_to_hsv(*(x / 255 for x in rgb))
    if s < 0.25 or v < 0.15:                 # grey-ish or very dark: black or white
        return "black" if v < 0.35 else "white"
    hue = h * 360
    return "red" if hue < 40 or hue >= 300 else "green" if hue < 160 else "blue"


for name in ("goal.png", "goal.jpg", "goal.jpeg"):
    path = os.path.join(HERE, "goal_image", name)
    if os.path.exists(path):
        break
else:
    raise SystemExit("No goal.png or goal.jpg in " + os.path.join(HERE, "goal_image"))
print("Reading", path)
img = Image.open(path).convert("RGB")
w, h = img.size

grid = []
for row in range(3):
    line = []
    for col in range(3):
        # Use only the middle of each square, so edges and grid lines don't count
        box = (int((col + 0.25) * w / 3), int((row + 0.25) * h / 3),
               int((col + 0.75) * w / 3), int((row + 0.75) * h / 3))
        avg = img.crop(box).resize((1, 1), Image.BOX).getpixel((0, 0))
        name = name_color(avg)
        line.append(name)
    grid.append(line)

for line in grid:
    print(line)

# retain=True: the robot gets it even if it connects later
publish.single(TOPIC_GOAL, json.dumps({"grid": grid}), hostname=BROKER, retain=True)
print("Sent to", TOPIC_GOAL)
