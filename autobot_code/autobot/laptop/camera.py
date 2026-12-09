# camera.py - runs on the laptop with the overhead camera:  python camera.py
# Needs:  pip install opencv-python paho-mqtt
# Waits for the autobot's "capture" message, then saves drawing.jpg.
import cv2
import paho.mqtt.subscribe as subscribe

BROKER = "192.168.1.10"
TOPIC_CAMERA = "team1/camera"
CAMERA_NUMBER = 1        # 1 = the phone (0 = the Mac's own webcam). Swap if the wrong one opens


def take_photo(client, userdata, message):
    cam = cv2.VideoCapture(CAMERA_NUMBER)
    for _ in range(10):              # give the camera time to adjust its exposure
        ok, frame = cam.read()
    cam.release()
    if ok:
        cv2.imwrite("drawing.jpg", frame)
        print("Saved drawing.jpg")
    else:
        print("Could not read the camera")


print("Waiting for the autobot...")
subscribe.callback(take_photo, TOPIC_CAMERA, hostname=BROKER)
