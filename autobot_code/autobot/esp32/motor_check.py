# motor_check.py - why won't the robot drive in test_sort? Run in Thonny, robot on the floor
# (or wheels lifted). No camera, no MQTT. Each step drives for 1 s; watch which steps move.
import sys
sys.path.append("/autobot")
import os
import time
import config as c
import drive
import beep


def step(text, left, right):
    print(text, "...")
    drive.motors(left, right)
    time.sleep(1)
    drive.halt()
    time.sleep(1)


print("Firmware:", os.uname().version)
try:
    step("1. forward at 70%  (Mia's test speed)", 70, 70)
    step("2. forward at %d%% (NAV_SPEED, what test_sort drives at)" % c.NAV_SPEED, c.NAV_SPEED, c.NAV_SPEED)
    step("3. turn in place at %d%% (TURN_MIN, slowest test_sort turn)" % c.TURN_MIN, c.TURN_MIN, -c.TURN_MIN)
    step("4. turn in place at %d%% (TURN_MAX)" % c.TURN_MAX, c.TURN_MAX, -c.TURN_MAX)
    print("5. beeping like test_sort does ...")
    beep.connected()
    beep.received()
    step("6. forward at 70% AFTER the beeps", 70, 70)
    print("\nTell Claude which steps moved the robot.")
finally:
    drive.halt()
