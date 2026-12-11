# find_speaker.py - finds which pin the speaker is on:  mpremote run find_speaker.py
# Beeps each free pin in turn and prints its number. When you hear the beep, put that
# number in config.py as BUZZER_PIN.
# It skips the pins already used (motors, servo, I2C) so nothing moves.
import sys
sys.path.append("/autobot")
import time
from machine import Pin, PWM
import config as c

used = {c.SERVO_PIN, c.I2C_SDA, c.I2C_SCL, c.LEFT_EN, c.LEFT_IN1, c.LEFT_IN2,
        c.RIGHT_EN, c.RIGHT_IN1, c.RIGHT_IN2}
# Output-capable pins on an ESP32 (6-11 are the flash chip, 34-39 are input-only)
candidates = [p for p in (2, 5, 12, 13, 14, 15, 16, 17, 18, 23) if p not in used]

for rounds in range(2):
    for p in candidates:
        print("pin", p, "beeping...")
        pwm = PWM(Pin(p), freq=1000, duty_u16=32768)
        time.sleep_ms(400)
        pwm.deinit()
        Pin(p, Pin.OUT, value=0)
        time.sleep_ms(1000)
    print("again..." if rounds == 0 else "done. Put the pin you heard in config.py as BUZZER_PIN")
