# tracker.py - runs on the laptop with the overhead camera:  python tracker.py
# Needs:  pip install "opencv-python>=4.7" paho-mqtt pillow
#
# Stage 0 (the goal image) is separate: put it in goal_image/ and run  python goal_reader.py
#
# Finds the ArUco markers on the robot and on zones A, B, C, and sends their positions
# to the autobot about 10 times a second:
#   {"robot": [x, y, heading] or null, "zones": {"A": [x, y, heading], ..., "drawing": [...]},
#    "edges": {"drawing": [[left edge x, y], [right edge x, y]], ...}, "robot_mm": robot tag side}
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

BROKER = "10.5.14.187" # arena broker (sends the drop zones)
#BROKER = "10.5.13.148" #mia
#BROKER = "10.5.10.52" #maggie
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
zone_edges = {}                              # middle of each zone tag's left and right edge, pixels
robot_side = None                            # robot tag's side length in pixels (smoothed)
SMOOTH = 0.2   # floor tags don't move: average their corners over ~1 s so the edges don't jitter
last_send = 0
# Recording: press r in the camera window to start / stop. Saves recordings/run_<time>.mp4 and
# one picture per second (recordings/run_<time>/0001.jpg ...), with the tags and arrows drawn on.
recorder = None
rec_dir = None
last_still = 0
while True:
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
                    # left edge = top-left..bottom-left corners, right edge = top-right..bottom-right
                    # (the tag's own left/right, with its top edge pointing "up")
                    new = [(pts[0] + pts[3]) / 2, (pts[1] + pts[2]) / 2]
                    old = zone_edges.get(name)
                    zone_edges[name] = new if old is None else [o + SMOOTH * (n - o) for o, n in zip(old, new)]
            if marker_id == ROBOT_ID:
                side = sum(math.dist(pts[i], pts[(i + 1) % 4]) for i in range(4)) / 4
                robot_side = side if robot_side is None else robot_side + SMOOTH * (side - robot_side)

    if zone_sides and time.time() - last_send > SEND_EVERY_S:   # needs one floor tag for the scale
        mm = TAG_MM / (sum(zone_sides.values()) / len(zone_sides))   # mm per pixel
        msg = {"robot": robot and [round(robot[0] * mm), round(robot[1] * mm), robot[2]],
               "zones": {n: [round(x * mm), round(y * mm), h] for n, (x, y, h) in zones.items()},
               # [[left edge middle x, y], [right edge middle x, y]] of each floor tag, mm
               "edges": {n: [[round(float(e[0]) * mm, 1), round(float(e[1]) * mm, 1)] for e in lr]
                         for n, lr in zone_edges.items()},
               "robot_mm": robot_side and round(robot_side * mm, 1)}   # robot tag's side as seen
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
        if recorder is not None:
            if zone_sides and robot:
                mm = TAG_MM / (sum(zone_sides.values()) / len(zone_sides))
                cv2.putText(frame, "robot x %d y %d heading %d" % (robot[0] * mm, robot[1] * mm, robot[2]),
                            (20, 80), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
            cv2.putText(frame, time.strftime("REC %H:%M:%S"), (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1,
                        (0, 0, 255), 2)
            recorder.write(frame)
            if time.time() - last_still >= 1:
                n = len(os.listdir(rec_dir)) + 1
                cv2.imwrite(os.path.join(rec_dir, "%04d.jpg" % n), frame)
                last_still = time.time()
        cv2.imshow("tracker", frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        if key == ord("r"):
            if recorder is None:
                name = time.strftime("run_%H%M%S")
                folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), "recordings")
                rec_dir = os.path.join(folder, name)
                os.makedirs(rec_dir, exist_ok=True)
                h, w = frame.shape[:2]
                recorder = cv2.VideoWriter(os.path.join(folder, name + ".mp4"),
                                           cv2.VideoWriter_fourcc(*"mp4v"), 10, (w, h))
                print("Recording to", os.path.join(folder, name + ".mp4"), "(press r again to stop)")
            else:
                recorder.release()
                recorder = None
                print("Recording stopped. Pictures in", rec_dir)

if recorder is not None:
    recorder.release()
cam.release()
cv2.destroyAllWindows()
