# wheel.py - the servo that turns the marble wheel.
# The wheel has two slots, 180 degrees apart. The top slot sits under the VEML6040, so the
# marble is read where it is loaded. Every 180 degree turn (either way) drops the marble in
# that slot and loads the next one, so a marble is ALWAYS loaded: turning the wheel always
# drops one. So the servo only ever goes between 0 and 180, and only moves in drop().
# It is not powered at startup, so it doesn't move then. The end it is resting at is saved
# in a file, so the next drop turns the right way even after a restart.
from machine import Pin, PWM
import time
import config as c

POS_FILE = "wheel_pos.txt"
servo = None        # made on the first drop, so the servo gets no pulses (doesn't move) before


def _load_pos():
    try:
        with open(POS_FILE) as f:
            return int(f.read())
    except (OSError, ValueError):
        return 0


def _save_pos(angle):
    with open(POS_FILE, "w") as f:
        f.write(str(angle))


def _duty(angle):
    us = 500 + angle * 2000 // 180            # 0 deg = 0.5 ms pulse, 180 deg = 2.5 ms
    return us * 65535 // 20000                # one period at 50 Hz is 20 ms


pos = _load_pos()


def drop():
    """Turns the wheel 180 degrees: the loaded marble falls out and the next one loads.
    Only call this to drop a marble on purpose."""
    global servo, pos
    pos = 180 if pos == 0 else 0
    if servo is None:
        servo = PWM(Pin(c.SERVO_PIN), freq=50, duty_u16=_duty(pos))
    else:
        servo.duty_u16(_duty(pos))
    time.sleep_ms(c.SERVO_WAIT_MS)
    _save_pos(pos)
