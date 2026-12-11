# camera.py - runs on the laptop with the overhead camera:  python camera.py
# Needs:  pip install opencv-python paho-mqtt
# Waits for the autobot's "capture" message, then saves drawing.jpg.
import sys
import cv2
import paho.mqtt.subscribe as subscribe

BROKER = "192.168.1.10"
TOPIC_CAMERA = "team1/camera"
CAMERA_NUMBER = 0 if sys.platform == "win32" else 1   # the USB camera: 0 on the Windows laptop, 1 on the Mac
MIRROR = True            # the USB camera sends a mirrored picture (same as tracker.py)


def take_photo(client, userdata, message):
    cam = cv2.VideoCapture(CAMERA_NUMBER)
    for _ in range(10):              # give the camera time to adjust its exposure
        ok, frame = cam.read()
    cam.release()
    if ok:
        if MIRROR:
            frame = cv2.flip(frame, 1)
        cv2.imwrite("drawing.jpg", frame)
        print("Saved drawing.jpg")
    else:
        print("Could not read the camera")


print("Waiting for the autobot...")
subscribe.callback(take_photo, TOPIC_CAMERA, hostname=BROKER)
