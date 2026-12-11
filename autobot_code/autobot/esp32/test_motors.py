# test_motors.py - motor test for the RoboESP32. Stands alone: needs NO other files.
# Lift the robot so the wheels are off the table, open this in Thonny and run it.
# It spins each wheel both ways, then lets you type commands in the Shell.
from machine import Pin, PWM
import time

# Two inputs per motor: PWM on the first pin = forward, on the second = backward.
# If a wheel turns the wrong way, swap its two numbers.
LEFT_PINS = (14, 27)     # "motor 2" on the board
RIGHT_PINS = (13, 12)    # "motor 1" on the board


class Motor:
    def __init__(self, pins):
        self.a = PWM(Pin(pins[0]), freq=1000)
        self.b = PWM(Pin(pins[1]), freq=1000)
        self.speed(0)

    def speed(self, s):
        """-100 (full backward) .. 100 (full forward)"""
        duty = int(min(100, abs(s)) * 655.35)
        self.a.duty_u16(duty if s > 0 else 0)
        self.b.duty_u16(duty if s < 0 else 0)


left = Motor(LEFT_PINS)
right = Motor(RIGHT_PINS)


def motors(l, r, seconds):
    left.speed(l)
    right.speed(r)
    time.sleep(seconds)
    left.speed(0)
    right.speed(0)
    time.sleep(0.5)


STEPS = [
    ("LEFT  forward  50%", 50, 0),
    ("LEFT  forward 100%", 100, 0),
    ("LEFT  backward 100%", -100, 0),
    ("RIGHT forward  50%", 0, 50),
    ("RIGHT forward 100%", 0, 100),
    ("RIGHT backward 100%", 0, -100),
    ("BOTH  forward 100% (both wheels should roll the robot forward)", 100, 100),
]

try:
    print("Left pins", LEFT_PINS, "| right pins", RIGHT_PINS)
    for name, l, r in STEPS:
        print(name)
        motors(l, r, 1.5)

    print("\nNow type: f, b, l, r (optional speed, e.g. f 60), or q to quit")
    while True:
        parts = input("motor> ").strip().lower().split()
        if not parts:
            continue
        if parts[0] == "q":
            break
        s = int(parts[1]) if len(parts) > 1 and parts[1].isdigit() else 70
        moves = {"f": (s, s), "b": (-s, -s), "l": (-s, s), "r": (s, -s)}
        if parts[0] in moves:
            motors(*moves[parts[0]], 1)
        else:
            print("use f, b, l, r or q")
finally:
    left.speed(0)
    right.speed(0)
    print("stopped")
