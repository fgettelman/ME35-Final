# test_see_tags.py - shows what the camera sees, nothing else (no MQTT, no robot):
#   python test_see_tags.py        (the USB camera: 0 on Windows, 1 on the Mac)
#   python test_see_tags.py 1      (another camera number, if the webcam opens instead)
# Needs:  pip install "opencv-python>=4.7"
#
# Every ArUco tag found is outlined in red and labelled with its ID and what it stands for
# (ROBOT, ZONE A, ...). The short red arrow shows the tag's "front" (top of the printed page).
# The tag names come from tracker.py, so this always matches what the robot will be told.
# Press m to mirror the picture on/off (mirrored tags can't be read), q to quit.
import ast
import math
import os
import sys
import cv2

CAMERA_NUMBER = int(sys.argv[1]) if len(sys.argv) > 1 else (0 if sys.platform == "win32" else 1)
RED = (0, 0, 255)
WHITE = (255, 255, 255)


def tracker_setting(name):
    """Reads one setting (e.g. ZONE_IDS) from tracker.py without running tracker.py."""
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "tracker.py")
    for line in open(path):
        if line.startswith(name + " ="):
            return ast.literal_eval(line.split("=", 1)[1].split("#")[0].strip())
    raise SystemExit("Could not find %s in tracker.py" % name)


ROBOT_ID = tracker_setting("ROBOT_ID")
mirror = tracker_setting("MIRROR")
ZONE_IDS = tracker_setting("ZONE_IDS")
NAMES = {ROBOT_ID: "ROBOT"}
for zone, tag_id in ZONE_IDS.items():
    NAMES[tag_id] = zone.upper() if zone in ("drawing", "home") else "ZONE " + zone
print("Looking for:", ", ".join("ID %d = %s" % (i, n) for i, n in sorted(NAMES.items())))

detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
                                   cv2.aruco.DetectorParameters())
cam = cv2.VideoCapture(CAMERA_NUMBER)
if not cam.isOpened():
    raise SystemExit("Could not open camera %d. Try: python test_see_tags.py 0" % CAMERA_NUMBER)

last_seen = None
while True:
    ok, frame = cam.read()
    if not ok:
        print("Could not read camera %d" % CAMERA_NUMBER)
        break
    if mirror:
        frame = cv2.flip(frame, 1)

    corners, ids, _ = detector.detectMarkers(frame)
    seen = []
    if ids is not None:
        for marker, tag_id in zip(corners, ids.flatten()):
            tag_id = int(tag_id)
            pts = marker[0]                          # top-left, top-right, bottom-right, bottom-left
            name = NAMES.get(tag_id, "not ours")
            seen.append("%d %s" % (tag_id, name))

            cv2.polylines(frame, [pts.astype(int)], True, RED, 3)
            cx, cy = pts.mean(axis=0)
            fx, fy = (pts[0] + pts[1]) / 2           # middle of the top edge = the tag's front
            cv2.arrowedLine(frame, (int(cx), int(cy)), (int(fx), int(fy)), RED, 2, tipLength=0.3)

            side = sum(math.dist(pts[i], pts[(i + 1) % 4]) for i in range(4)) / 4
            label = "%s (ID %d)" % (name, tag_id)
            (w, h), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2)
            x, y = int(pts[:, 0].min()), max(int(pts[:, 1].min()) - 10, h + 8)   # stay on screen
            cv2.rectangle(frame, (x - 3, y - h - 6), (x + w + 3, y + 4), RED, -1)
            cv2.putText(frame, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, WHITE, 2)
            cv2.putText(frame, "%d px" % side, (x, int(pts[:, 1].max()) + 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, RED, 2)

    missing = [n for i, n in sorted(NAMES.items()) if i not in (ids.flatten() if ids is not None else [])]
    status = "camera %d  mirror %s   seen %d   missing: %s" % (
        CAMERA_NUMBER, "on" if mirror else "off", len(seen), ", ".join(missing) or "none")
    bottom = frame.shape[0]
    cv2.rectangle(frame, (0, bottom - 34), (frame.shape[1], bottom), (0, 0, 0), -1)
    cv2.putText(frame, status, (10, bottom - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.7, WHITE, 2)

    seen.sort()
    if seen != last_seen:                            # print only when something changes
        print("Seen:", ", ".join(seen) or "nothing")
        last_seen = seen

    cv2.imshow("tags (m = mirror, q = quit)", frame)
    key = cv2.waitKey(1) & 0xFF
    if key == ord("m"):
        mirror = not mirror
        print("mirror", "on" if mirror else "off")
    elif key == ord("q"):
        break

cam.release()
cv2.destroyAllWindows()
