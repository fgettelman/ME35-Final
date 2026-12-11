# test_drive.py - ESP32 side of the drive test: drives to a tag when the laptop says so.
# Only driving: no color sensor, no wheel, no mission.
#
# 1. On the laptop:  python test_drive_to_tag.py   (camera + tracker + the "go to>" prompt)
# 2. Put the robot where it should come home to, with its tag in view.
# 3. Run this from the laptop (needs config.py, net.py, nav.py, drive.py in /autobot on the board):
#      mpremote run test_drive.py
# 4. Type A, B, C, L0, L1, L2, HOME or WHERE at the laptop's "go to>" prompt.
# Ctrl-C here stops it (the motors stop too).
import sys
sys.path.append("/autobot")

import time
import config as c
import net
import nav
import drive

TOPIC_TEST = "team1/test_goto"           # must match test_drive_to_tag.py
net.TOPICS = net.TOPICS + (TOPIC_TEST,)  # also re-subscribed after a reconnect
net.on_lost = drive.halt


def say(text):
    net.status("test_drive: " + text)


def where():
    p = nav.pose()
    msg = net.inbox.get(c.TOPIC_POSE)
    zones = msg.get("zones") if isinstance(msg, dict) else None
    say("robot %s | tags seen %s" % (p, zones))


def main():
    net.connect()
    say("connected, waiting for the camera to see the robot's tag")
    home = None
    while home is None:
        net.check()
        home = nav.pose()
        early = net.inbox.pop(TOPIC_TEST, None)
        if early is not None:                # answer instead of silently ignoring it
            say("received %s" % early)
            pose_msg = net.inbox.get(c.TOPIC_POSE)
            if pose_msg is None:
                say("got %r, but no camera data has arrived (is test_drive_to_tag.py running, "
                    "and does the camera see a floor tag?)" % early)
            else:
                say("got %r, but the camera can't see the robot's tag (ID 0). Not moving" % early)
        time.sleep_ms(c.LOOP_MS)
    say("home = x %d mm, y %d mm, heading %d. Ready for commands" % tuple(int(v) for v in home))

    while True:
        net.check()
        cmd = net.inbox.pop(TOPIC_TEST, None)
        if cmd is None:
            time.sleep_ms(50)
            continue
        cmd = str(cmd).strip().upper()
        say("received %s" % cmd)             # the laptop beeps when it sees this

        if cmd == "WHERE":
            where()
            continue
        if cmd in ("A", "B", "C"):
            if nav.zone(cmd) is None:
                say("the camera hasn't seen zone %s's tag yet" % cmd)
                continue
            say("driving to zone %s" % cmd)
            ok = nav.to_zone(cmd)
        elif cmd in ("L0", "L1", "L2"):
            if nav.zone("drawing") is None:
                say("the camera hasn't seen the drawing tag yet")
                continue
            say("driving to lane %s of the drawing" % cmd[1])
            ok = nav.to_lane(int(cmd[1]))
        elif cmd == "HOME":
            say("driving home")
            ok = nav.to_dock(home)
        else:
            say("unknown command %r: use A, B, C, L0, L1, L2, HOME or WHERE" % cmd)
            continue

        say("%s: %s" % (cmd, "arrived" if ok else "gave up (timeout, or lost the robot)"))
        where()


try:
    main()
finally:
    drive.halt()                             # never leave the motors running
