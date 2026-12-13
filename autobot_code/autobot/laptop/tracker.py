# tracker.py - runs on the laptop with the overhead camera:  python tracker.py
# Needs:  pip install "opencv-python>=4.7" paho-mqtt pillow
#
# Stage 0: put the goal image in laptop/goal_image/ (any .jpg name). Within a second this
# reads it (goal_reader.py), saves goal_check.png next to it, and sends the grid to the robot.
#
# Finds the ArUco markers on the robot and on zones A, B, C, and sends their positions
# to the autobot about 10 times a second:
#   {"robot": [x, y, heading] or null, "zones": {"A": [x, y, heading], ..., "drawing": [...]}}
# x, y are mm on the floor (worked out from the printed tag size), y points down the image;
# heading is in degrees, clockwise on screen, and is the way the tag's top edge points.
# It also saves drawing.jpg when the robot sends "capture" (it replaces camera.py,
# because only one program can use the camera at a time).
import json
import math
import os
import sys
import time
import cv2
import paho.mqtt.client as mqtt
import goal_reader

# BROKER = "10.5.13.148" #mia
BROKER = "10.5.10.52" #maggie
TOPIC_POSE = "team1/pose"
TOPIC_CAMERA = "team1/camera"
CAMERA_NUMBER = 0 if sys.platform == "win32" else 0   # the USB camera: 0 on the Windows laptop, 1 on the Mac
MIRROR = True            # the USB camera sends a mirrored picture, and mirrored tags can't be read

ARUCO_DICT = cv2.aruco.DICT_4X4_50   # the dictionary your printed markers come from
ROBOT_ID = 0                         # marker ID on top of the robot
# Marker ID at each zone. "drawing" sits at the far end of the 3-lane grid, its top edge
# pointing at the grid (towards the robot). Same IDs as make_tags.py.
ZONE_IDS = {"A": 2, "B": 1, "C": 3, "drawing": 4, "home": 5}   # home: test_sort.py parks next to it
# The robot's front is the marker's top edge. If the marker is stuck on turned, put the
# angle here (90 = the front is the marker's right edge, clockwise on screen).
HEADING_OFFSET = 0
# Side of the printed black square, in mm. All tags must be printed the same size.
# The floor tags (zones, drawing) set the scale; the robot's tag sits higher, so it isn't used.
TAG_MM = 150    # the arena's tags are about 15 cm. Measure one: all distances scale with this
SEND_EVERY_S = 0.1
SHOW_WINDOW = True       # press q in the window to quit

detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(ARUCO_DICT),
                                   cv2.aruco.DetectorParameters())

try:                                         # paho-mqtt 2.x
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
except AttributeError:                       # paho-mqtt 1.x
    client = mqtt.Client()

capture_wanted = False


def on_connect(client, userdata, *args):
    client.subscribe(TOPIC_CAMERA)           # (re)subscribe after every reconnect
    print("MQTT connected")


def on_message(client, userdata, message):
    global capture_wanted
    if message.payload.decode().strip() == "capture":
        capture_wanted = True


client.on_connect = on_connect
client.on_message = on_message
client.connect(BROKER)
client.loop_start()                          # paho reconnects by itself in this thread

cam = cv2.VideoCapture(CAMERA_NUMBER)
zones = {}                                   # last place each zone tag was seen, in pixels
zone_sides = {}                              # and its side length in pixels, for the scale
last_send = 0
goal_sent = None                             # (file, modified time) of the goal image already sent
last_goal_check = 0


def check_goal():
    """Sends the goal grid when a new or changed .jpg is in goal_image/."""
    global goal_sent
    path = goal_reader.find_goal()
    if not path or (path, os.path.getmtime(path)) == goal_sent:
        return
    try:
        grid = goal_reader.read_goal(path)
    except Exception as e:                   # e.g. the file is still being copied: try again
        print("Could not read %s yet: %s" % (path, e))
        return
    print("Goal image", path)
    for line in grid:
        print("   ", line)
    goal_reader.send_goal(grid, client)
    goal_sent = (path, os.path.getmtime(path))


while True:
    if time.time() - last_goal_check > 1:
        check_goal()
        last_goal_check = time.time()
    ok, frame = cam.read()
    if not ok:
        print("Could not read the camera")
        time.sleep(0.5)
        continue
    if MIRROR:
        frame = cv2.flip(frame, 1)

    if capture_wanted:                       # save before drawing anything on the frame
        cv2.imwrite("drawing.jpg", frame)
        print("Saved drawing.jpg")
        capture_wanted = False

    corners, ids, _ = detector.detectMarkers(frame)
    robot = None
    if ids is not None:
        for marker, marker_id in zip(corners, ids.flatten()):
            pts = marker[0]                  # 4 corners: top-left, top-right, bottom-right, bottom-left
            cx, cy = pts.mean(axis=0)
            fx, fy = (pts[0] + pts[1]) / 2 - (cx, cy)          # towards the top edge
            heading = math.degrees(math.atan2(fy, fx))
            if marker_id == ROBOT_ID:
                robot = [int(cx), int(cy), int(round(heading + HEADING_OFFSET))]
            for name, zone_id in ZONE_IDS.items():
                if marker_id == zone_id:
                    zones[name] = [int(cx), int(cy), int(round(heading))]
                    zone_sides[name] = sum(math.dist(pts[i], pts[(i + 1) % 4]) for i in range(4)) / 4

    if zone_sides and time.time() - last_send > SEND_EVERY_S:   # needs one floor tag for the scale
        mm = TAG_MM / (sum(zone_sides.values()) / len(zone_sides))   # mm per pixel
        msg = {"robot": robot and [round(robot[0] * mm), round(robot[1] * mm), robot[2]],
               "zones": {n: [round(x * mm), round(y * mm), h] for n, (x, y, h) in zones.items()}}
        client.publish(TOPIC_POSE, json.dumps(msg))
        last_send = time.time()
    elif not zone_sides and time.time() - last_send > 2:
        print("No floor tag seen yet: can't work out mm, sending nothing")
        last_send = time.time()

    if SHOW_WINDOW:
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
        if robot:
            end = (int(robot[0] + 60 * math.cos(math.radians(robot[2]))),
                   int(robot[1] + 60 * math.sin(math.radians(robot[2]))))
            cv2.arrowedLine(frame, (robot[0], robot[1]), end, (0, 0, 255), 3)
        for name, (x, y, h) in zones.items():
            cv2.putText(frame, name, (x + 15, y - 15), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        cv2.imshow("tracker", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

cam.release()
cv2.destroyAllWindows()
