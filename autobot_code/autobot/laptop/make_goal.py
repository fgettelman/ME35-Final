# make_goal.py - makes a random test goal.jpg, like the sample image Milan showed:
# 3x3 colored squares with thin white gaps.
#   python make_goal.py            -> goal_image/goal.jpg (won't overwrite an existing one)
#   python make_goal.py --force    -> overwrite it
#   python make_goal.py test1.jpg  -> another name
# Needs:  pip install pillow
import os
import random
import sys
from PIL import Image, ImageDraw

COLORS = {                       # Milan's colors, as they might look in the image
    "red": (220, 60, 50),
    "green": (110, 190, 90),
    "blue": (120, 190, 240),     # the sample uses a light blue
    "black": (0, 0, 0),
    "white": (255, 255, 255),
}
SQUARE = 100                     # pixels per square
GAP = 10                         # white gap between squares

args = [a for a in sys.argv[1:] if a != "--force"]
here = os.path.dirname(os.path.abspath(__file__))
out = os.path.join(here, "goal_image", args[0] if args else "goal.jpg")
if os.path.exists(out) and "--force" not in sys.argv:
    sys.exit("%s already exists (maybe Milan's real one). Use --force to overwrite it." % out)

grid = [[random.choice(list(COLORS)) for _ in range(3)] for _ in range(3)]

size = 3 * SQUARE + 2 * GAP
img = Image.new("RGB", (size, size), "white")
draw = ImageDraw.Draw(img)
for row in range(3):
    for col in range(3):
        x, y = col * (SQUARE + GAP), row * (SQUARE + GAP)
        draw.rectangle((x, y, x + SQUARE - 1, y + SQUARE - 1), fill=COLORS[grid[row][col]])
img.save(out, quality=90)

print("Saved", out)
for line in grid:
    print(line)
