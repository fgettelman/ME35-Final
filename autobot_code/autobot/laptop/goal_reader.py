# goal_reader.py - Stage 0, runs on the laptop:  python goal_reader.py
# Needs:  pip install pillow paho-mqtt
# Reads the goal image in goal_image/ (goal.png or goal.jpg), finds the color of each of the
# 9 squares and sends them to the autobot. The broker is the one in tracker.py.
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

# Colors that can appear in the image (name: red, green, blue).
# Use the same names as Milan's color list and the robot's config.py.
PALETTE = {
    "red": (200, 30, 30),
    "white": (240, 240, 240),
    "green": (30, 160, 60),
    "blue": (30, 60, 200),
    "yellow": (230, 210, 40),
    "black": (20, 20, 20),
}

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
        name = min(PALETTE, key=lambda n: sum((a - b) ** 2 for a, b in zip(avg, PALETTE[n])))
        line.append(name)
    grid.append(line)

for line in grid:
    print(line)

# retain=True: the robot gets it even if it connects later
publish.single(TOPIC_GOAL, json.dumps({"grid": grid}), hostname=BROKER, retain=True)
print("Sent to", TOPIC_GOAL)
