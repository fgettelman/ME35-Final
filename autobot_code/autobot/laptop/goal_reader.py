# goal_reader.py - Stage 0: reads the goal image (3x3 colored squares) and sends the grid to the robot.
# PUT THE IMAGE IN laptop/goal_image/ (any .jpg name). tracker.py then reads and sends it by itself.
# On its own:  python goal_reader.py [image.jpg] [--no-send]
# Each read also saves goal_check.png next to the image: the grid it found (yellow) and the
# color it read on each square. A white border around the grid is cropped off.
import colorsys
import json
import os
import sys
from PIL import Image, ImageDraw

BROKER = "10.5.13.148"     # same as MQTT_BROKER in esp32/config.py
TOPIC_GOAL = "team1/goal"
HERE = os.path.dirname(os.path.abspath(__file__))
GOAL_DIR = os.path.join(HERE, "goal_image")


def find_goal():
    """The newest .jpg in goal_image/, or None."""
    jpgs = [os.path.join(GOAL_DIR, f) for f in os.listdir(GOAL_DIR)
            if f.lower().endswith((".jpg", ".jpeg"))]
    return max(jpgs, key=os.path.getmtime) if jpgs else None


def name_color(rgb):
    """red / green / blue / black / white, by hue, so light or dark shades still work."""
    h, s, v = colorsys.rgb_to_hsv(*(x / 255 for x in rgb))
    if s < 0.25 or v < 0.15:
        return "black" if v < 0.35 else "white"
    hue = h * 360
    return "red" if hue < 40 or hue >= 300 else "green" if hue < 160 else "blue"


def grid_box(img):
    """Where the grid is. Normally the whole image, like the sample. If there is a white
    margin on all four sides and what's inside is about square, only that part.
    (White squares look like the background, so they can't be used to find the grid.)"""
    whole = (0, 0) + img.size
    box = img.point(lambda p: 255 if p < 225 else 0).convert("L").getbbox()   # non-white part
    edge = max(2, img.width // 100)
    if not box or min(box[0], box[1], img.width - box[2], img.height - box[3]) <= edge:
        return whole                                    # no margin: the grid is the whole image
    if 0.85 < (box[2] - box[0]) / (box[3] - box[1]) < 1.18:
        return box
    print("WARNING: margin around a grid that isn't square (a whole edge row or column white?)."
          " Check goal_check.png.")
    return whole


def read_goal(path):
    """Returns the 3x3 grid of color names, row 0 = top of the image."""
    img = Image.open(path).convert("RGB")
    x0, y0, x1, y1 = grid_box(img)
    w, h = x1 - x0, y1 - y0
    check = img.copy()
    draw = ImageDraw.Draw(check)
    draw.rectangle((x0, y0, x1 - 1, y1 - 1), outline=(255, 200, 0), width=3)   # the grid found
    grid = []
    for row in range(3):
        grid.append([])
        for col in range(3):
            # Only the middle of each square, so the white gaps don't count
            box = (int(x0 + (col + .25) * w / 3), int(y0 + (row + .25) * h / 3),
                   int(x0 + (col + .75) * w / 3), int(y0 + (row + .75) * h / 3))
            name = name_color(img.crop(box).resize((1, 1), Image.BOX).getpixel((0, 0)))
            grid[row].append(name)
            draw.rectangle(box, outline=(255, 0, 255), width=2)
            draw.rectangle((box[0] + 2, box[1] + 2, box[0] + 6 * len(name) + 6, box[1] + 14), fill="white")
            draw.text((box[0] + 4, box[1] + 3), name, fill="black")
    check.save(os.path.join(os.path.dirname(os.path.abspath(path)), "goal_check.png"))
    return grid


def send_goal(grid, client=None):
    """retain=True: the robot gets it even if it connects later."""
    msg = json.dumps({"grid": grid})
    if client:
        client.publish(TOPIC_GOAL, msg, retain=True)
    else:
        import paho.mqtt.publish as publish
        publish.single(TOPIC_GOAL, msg, hostname=BROKER, retain=True)
    print("Sent goal:", msg)


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if a != "--no-send"]
    path = args[0] if args else find_goal()
    if not path:
        sys.exit("No .jpg in " + GOAL_DIR)
    print("Reading", path)
    grid = read_goal(path)
    for line in grid:
        print(line)
    if "--no-send" not in sys.argv:
        send_goal(grid)
