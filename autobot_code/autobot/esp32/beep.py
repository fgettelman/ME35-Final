# beep.py - sounds on the board's speaker (BUZZER_PIN in config.py; None = silent).
#   connected()  two beeps: connected to MQTT
#   received()   one short beep: a message arrived (a command, Milan's colors, GO...)
# The speaker's PWM is made once, at one pitch, and never deinit()ed or re-pitched: the ESP32
# has only a few PWM timers, shared with the motors (1000 Hz) and the servo (50 Hz), and every
# new pitch can take another one. The two sounds differ by pattern, not pitch.
PITCH = 2000
import time
from machine import Pin, PWM
import config as c

_pwm = None


def tone(ms):
    global _pwm
    if c.BUZZER_PIN is None:
        return
    if _pwm is None:
        _pwm = PWM(Pin(c.BUZZER_PIN), freq=PITCH, duty_u16=0)
    _pwm.duty_u16(32768)        # on
    time.sleep_ms(ms)
    _pwm.duty_u16(0)            # silent, but the PWM keeps running


def connected():
    tone(150)
    time.sleep_ms(100)
    tone(250)


def received():
    tone(80)
