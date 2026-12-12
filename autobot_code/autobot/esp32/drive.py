# drive.py - the two DC motors. Moves are timed (no encoders).
from machine import Pin, PWM
import time
import config as c


class Motor:
    def __init__(self, en, in1, in2, trim):
        self.pwm = PWM(Pin(en), freq=1000)
        self.in1 = Pin(in1, Pin.OUT)
        self.in2 = Pin(in2, Pin.OUT)
        self.trim = trim
        self.speed(0)

    def speed(self, s):
        """s goes from -100 (full backward) to 100 (full forward)."""
        self.in1.value(s > 0)
        self.in2.value(s < 0)
        s = min(100, abs(s) * self.trim)
        self.pwm.duty_u16(int(s * 655.35))


left = Motor(c.LEFT_EN, c.LEFT_IN1, c.LEFT_IN2, c.LEFT_TRIM)
right = Motor(c.RIGHT_EN, c.RIGHT_IN1, c.RIGHT_IN2, c.RIGHT_TRIM)


def motors(left_speed, right_speed):
    """Sets both motors and returns right away (used by nav.py's camera steering)."""
    left.speed(max(-100, min(100, left_speed)))
    right.speed(max(-100, min(100, right_speed)))


def halt():
    """Stops both motors and returns right away."""
    left.speed(0)
    right.speed(0)


def stop():
    halt()
    time.sleep_ms(c.PAUSE_MS)


def _go(left_speed, right_speed, ms):
    if ms <= 0:
        return
    left.speed(left_speed)
    right.speed(right_speed)
    time.sleep_ms(int(ms))
    stop()


def forward(feet):
    _go(c.SPEED, c.SPEED, feet * c.MS_PER_FOOT)


def backward(feet):
    _go(-c.SPEED, -c.SPEED, feet * c.MS_PER_FOOT)


def turn_left(degrees):
    _go(-c.SPEED, c.SPEED, degrees / 90 * c.MS_PER_90)


def turn_right(degrees):
    _go(c.SPEED, -c.SPEED, degrees / 90 * c.MS_PER_90)


MOVES = {"F": forward, "B": backward, "L": turn_left, "R": turn_right}
OPPOSITE = {"F": "B", "B": "F", "L": "R", "R": "L"}


def run(route):
    for move, amount in route:
        MOVES[move](amount)


def run_back(route):
    """Undoes a route: same moves, opposite direction, reverse order."""
    run([(OPPOSITE[move], amount) for move, amount in reversed(route)])
