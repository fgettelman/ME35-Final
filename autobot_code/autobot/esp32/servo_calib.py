from machine import Pin, PWM

s = PWM(Pin(4), freq=50)
s.duty_u16(8192)    # move to the 180° end (2500 µs)