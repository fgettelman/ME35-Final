# test_basic_drive.py - drive the robot by typing in Thonny. No Wi-Fi, no camera.
# Needs config.py and drive.py in /autobot on the board. Run this file in Thonny, then
# type a command in the Shell and press Enter:
#   f        forward 1 ft          f 2     forward 2 ft
#   b        backward 1 ft         b 0.5   backward half a foot
#   l        turn left 90 deg      l 45    turn left 45 deg
#   r        turn right 90 deg     r 180   turn right 180 deg
#   sq       drive a 1 ft square (checks straight lines and 90 deg turns)
#   speed 70 change the speed (percent) for the moves above
#   q        quit
# Use it to tune config.py: MS_PER_FOOT (does "f" go 1 ft?), MS_PER_90 (does "l" turn 90?),
# LEFT_TRIM / RIGHT_TRIM (lower the faster side if it curves on "f").
import sys
sys.path.append("/autobot")

import config as c
import drive

MOVES = {"f": (drive.forward, 1), "b": (drive.backward, 1),
         "l": (drive.turn_left, 90), "r": (drive.turn_right, 90)}

print("Speed %d%%, MS_PER_FOOT %d, MS_PER_90 %d" % (c.SPEED, c.MS_PER_FOOT, c.MS_PER_90))
print("Commands: f, b, l, r (with an optional amount), sq, speed N, q")
try:
    while True:
        parts = input("drive> ").strip().lower().split()
        if not parts:
            continue
        cmd = parts[0]
        try:
            amount = float(parts[1]) if len(parts) > 1 else None
        except ValueError:
            print("the amount must be a number, like: f 2")
            continue

        if cmd == "q":
            break
        elif cmd in MOVES:
            move, default = MOVES[cmd]
            move(default if amount is None else amount)
        elif cmd == "sq":
            for i in range(4):
                drive.forward(1)
                drive.turn_right(90)
        elif cmd == "speed" and amount is not None:
            c.SPEED = max(0, min(100, int(amount)))   # drive.py reads c.SPEED on every move
            print("speed is now %d%%" % c.SPEED)
        else:
            print("unknown: use f, b, l, r, sq, speed N or q")
finally:
    drive.halt()                 # never leave the motors running
    print("stopped")
