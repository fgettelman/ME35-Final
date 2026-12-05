# wheel.py - the servo that turns the marble wheel.
from machine import Pin, PWM
import time
import config as c

servo = PWM(Pin(c.SERVO_PIN), freq=50)


def turn_to(angle):
    us = 500 + angle * 2000 // 180            # 0 deg = 0.5 ms pulse, 180 deg = 2.5 ms
    servo.duty_u16(us * 65535 // 20000)       # one period at 50 Hz is 20 ms
    time.sleep_ms(c.SERVO_WAIT_MS)


def intake():
    turn_to(c.ANGLE_INTAKE)


def to_sensor():
    turn_to(c.ANGLE_SENSOR)


def hold():
    turn_to(c.ANGLE_HOLD)


def release():
    """Drops the marble, then gets ready for the next one."""
    turn_to(c.ANGLE_EXIT)
    time.sleep_ms(500)
    turn_to(c.ANGLE_INTAKE)
