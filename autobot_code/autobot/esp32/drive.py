# drive.py - the two DC motors. Moves are timed (no encoders).
from machine import Pin, PWM
import time
import config as c


def _pwm_off(pin):
    """A PWM pin that starts at 0%. Plain PWM(pin, freq) starts at 50% on the ESP32,
    which would run the motor for a moment every time drive.py is imported."""
    Pin(pin, Pin.OUT, value=0)
    try:
        return PWM(Pin(pin), freq=1000, duty_u16=0)
    except TypeError:                        # older MicroPython: no duty_u16 argument here
        p = PWM(Pin(pin), freq=1000)
        p.duty_u16(0)
        return p


class Motor:
    """A motor on a two-input driver: PWM on in1 drives forward, PWM on in2 backward."""
    def __init__(self, in1, in2, trim):
        self.in1 = _pwm_off(in1)
        self.in2 = _pwm_off(in2)
        self.trim = trim
        self.speed(0)

    def speed(self, s):
        """s goes from -100 (full backward) to 100 (full forward)."""
        duty = int(min(100, abs(s) * self.trim) * 655.35)
        self.in1.duty_u16(duty if s > 0 else 0)
        self.in2.duty_u16(duty if s < 0 else 0)


left = Motor(c.LEFT_IN1, c.LEFT_IN2, c.LEFT_TRIM)
right = Motor(c.RIGHT_IN1, c.RIGHT_IN2, c.RIGHT_TRIM)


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
