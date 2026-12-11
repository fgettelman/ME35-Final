import sys

import cv2


camera_index = int(sys.argv[1]) if len(sys.argv) > 1 else (1 if sys.platform == "darwin" else 0)
camera = cv2.VideoCapture(camera_index)

if not camera.isOpened():
    print("Could not open camera %d. Try another index, such as 0 or 1." % camera_index)
    sys.exit(1)

print("Camera is open. Press q in the video window to quit.")
try:
    while True:
        ok, frame = camera.read()
        if not ok:
            print("Could not read a frame from camera %d." % camera_index)
            break
        cv2.imshow("Camera test", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
finally:
    camera.release()
    cv2.destroyAllWindows()