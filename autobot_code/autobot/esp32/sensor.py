# sensor.py - reads the VEML6040 and decides which color a marble is.
from machine import Pin, I2C
import time
import json
import config as c

ADDR = 0x10
i2c = I2C(0, sda=Pin(c.I2C_SDA), scl=Pin(c.I2C_SCL), freq=100000)
led = Pin(c.SENSOR_LED, Pin.OUT)

# Turn the sensor on: 160 ms per reading, measures all the time
i2c.writeto_mem(ADDR, 0x00, bytes([0x20, 0x00]))


def _read(reg):
    data = i2c.readfrom_mem(ADDR, reg, 2)
    return data[0] | (data[1] << 8)


def read_raw():
    """Returns red, green, blue, white."""
    return _read(0x08), _read(0x09), _read(0x0A), _read(0x0B)


def features():
    """Averages a few readings and returns [red share, green share, blue share, brightness]."""
    led.on()
    time.sleep_ms(200)
    r = g = b = w = 0
    for i in range(c.SAMPLES):
        time.sleep_ms(170)          # wait for a fresh reading
        R, G, B, W = read_raw()
        r += R
        g += G
        b += B
        w += W
    led.off()
    total = (r + g + b) or 1
    return [r / total, g / total, b / total, w / c.SAMPLES / c.BRIGHT_SCALE]


# Load the calibration made by calibrate.py
try:
    with open("calib.json") as f:
        CALIB = json.load(f)
except OSError:
    CALIB = {}
    print("No calib.json yet: run calibrate.py")


def color():
    """Returns the color name, or None if it doesn't look like any known color."""
    f = features()
    best, best_dist = None, 999
    for name, ref in CALIB.items():
        dist = sum((a - b) ** 2 for a, b in zip(f, ref)) ** 0.5
        if dist < best_dist:
            best, best_dist = name, dist
    print("color:", best, "distance:", round(best_dist, 3))
    if best_dist > c.MAX_DISTANCE:
        return None
    return best
