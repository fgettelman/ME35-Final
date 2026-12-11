# beep.py - sounds on the board's speaker (BUZZER_PIN in config.py; None = silent).
#   connected()  two rising beeps: connected to MQTT
#   received()   one short high beep: a message arrived (a command, Milan's colors, GO...)
import time
from machine import Pin, PWM
import config as c


def tone(freq, ms):
    if c.BUZZER_PIN is None:
        return
    pwm = PWM(Pin(c.BUZZER_PIN), freq=freq, duty_u16=32768)
    time.sleep_ms(ms)
    pwm.deinit()
    Pin(c.BUZZER_PIN, Pin.OUT, value=0)     # silent between beeps


def connected():
    tone(600, 150)
    tone(900, 250)


def received():
    tone(1500, 120)
