# test_drive_to_tag.py - laptop side of the drive test:  python test_drive_to_tag.py
# Needs:  pip install "opencv-python>=4.7" paho-mqtt
#
# Runs tracker.py (USB camera -> tag positions -> robot) and gives you a prompt to tell the
# robot where to drive. The robot runs esp32/test_drive.py. Start this one first.
# Camera, broker, tag IDs and tag size come from the settings at the top of tracker.py.
#   A, B, C      drive to that zone's tag
#   L0, L1, L2   line up with lane 0, 1, 2 in front of the drawing tag (D = L1)
#   HOME         back to where the robot was when test_drive.py started
#   WHERE        the robot reports where it is and which tags it has seen
#   S            (with esp32/test_sort.py) read the loaded marble, take it to its zone, come home
#   DROP A=red B=white C=green   stands in for Milan: sends the zone colors on goal
# The robot's replies print here as [robot] lines. Sounds:
#   robot connected to MQTT    -> two rising beeps
#   robot received a command   -> one short high beep
# Close the camera window (press q in it) to quit.
import json
import os
import subprocess
import sys
import threading
import runpy
import paho.mqtt.client as mqtt

HERE = os.path.dirname(os.path.abspath(__file__))
TOPIC_TEST = "team1/test_goto"          # must match esp32/test_drive.py
TOPIC_STATUS = "team1/status"
TOPIC_GO = "team1/go"                   # must match TOPIC_GO in esp32/config.py (the RC controller's GO)
TOPIC_DROP = "goal"               # Milan's topic, same as TOPIC_DROP in esp32/config.py

# Use the same broker as tracker.py, without starting the tracker yet
BROKER = None
with open(os.path.join(HERE, "tracker.py")) as f:
    for line in f:
        if line.startswith("BROKER"):
            BROKER = line.split("=")[1].split("#")[0].strip().strip("\"'")
            break

try:                                         # paho-mqtt 2.x
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
except AttributeError:                       # paho-mqtt 1.x
    client = mqtt.Client()


def _play(kind):
    if sys.platform == "win32":
        import winsound
        notes = [(600, 150), (900, 250)] if kind == "connected" else [(1500, 120)]
        for freq, ms in notes:
            winsound.Beep(freq, ms)
    elif sys.platform == "darwin":
        sound = "Glass" if kind == "connected" else "Tink"
        subprocess.run(["afplay", "/System/Library/Sounds/%s.aiff" % sound])
    else:
        print("\a", end="", flush=True)


def play(kind):
    threading.Thread(target=_play, args=(kind,), daemon=True).start()   # don't block MQTT


def on_connect(client, userdata, *args):
    client.subscribe(TOPIC_STATUS)
    print("Laptop connected to the broker %s. Waiting to hear from the robot..." % BROKER)


def on_message(client, userdata, message):
    text = message.payload.decode()
    print("\n[robot] " + text + "\ngo to> ", end="", flush=True)
    if text == "connected to MQTT":
        play("connected")
    elif text.startswith(("test_drive: received", "test_sort: received")):
        play("received")


client.on_connect = on_connect
client.on_message = on_message
client.connect(BROKER)
client.loop_start()

COMMANDS = {"A", "B", "C", "L0", "L1", "L2", "HOME", "WHERE", "SORT", "F"}
LANE_COMMANDS = {"LINE", "DROP", "BACK", "DIST", "SPACE", "SHIFT", "RESET", "FILL", "LINES", "TRIM", "TOE", "DEPTH", "STOP"}     # test_lanes.py only


def prompt():
    print("Commands: A, B, C, L0, L1, L2 (D = L1), HOME, WHERE, S (sort a marble, test_sort.py), F (1 s forward, no camera), GO (start run_zones.py)")
    while True:
        try:
            cmd = input("go to> ").strip().upper()
        except EOFError:
            return
        if cmd.startswith("DROP "):           # DROP A=red B=white C=green, like Milan's message
                                              # (DROP alone goes to test_lanes.py below)
            pairs = cmd[4:].replace(",", " ").replace(":", "=").split()
            colors = {k: v.lower() for k, v in (p.split("=", 1) for p in pairs if "=" in p)}
            if set(colors) != {"A", "B", "C"}:
                print("use: DROP A=red B=white C=green")
                continue
            # NOT retained: "goal" is shared with every team on the arena broker
            client.publish(TOPIC_DROP, json.dumps(colors))
            print("sent", TOPIC_DROP, json.dumps(colors))
            continue
        if cmd == "D":
            cmd = "L1"
        elif cmd == "S":
            cmd = "SORT"
        if cmd == "GO":                    # stands in for the RC controller (run_zones.py)
            client.publish(TOPIC_GO, "go")
            print("sent GO on", TOPIC_GO)
        elif cmd in COMMANDS:
            client.publish(TOPIC_TEST, cmd)
            print("sent", cmd)
        elif cmd and cmd.split()[0] in LANE_COMMANDS:   # test_lanes.py: LINE 1, DROP, BACK, DIST 300, ...
            client.publish(TOPIC_TEST, cmd)
            print("sent", cmd)
        elif cmd:
            print("unknown: use A, B, C, L0, L1, L2, D, HOME, WHERE, S, F, GO,"
                  " or for test_lanes.py LINE n, DROP, BACK, DIST n, SPACE n, SHIFT n, RESET, FILL a b c")


# The prompt runs beside the tracker; the tracker keeps the main thread (macOS needs the
# camera window there).
threading.Thread(target=prompt, daemon=True).start()
print("Broker %s. Starting the tracker (camera window)..." % BROKER)
runpy.run_path(os.path.join(HERE, "tracker.py"), run_name="__main__")
