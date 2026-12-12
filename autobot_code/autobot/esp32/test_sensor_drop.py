# Each round: drop a marble in the funnel during the countdown, it reads the color,
# prints the readings, then turns the servo 180 degrees to spit the marble out and back.
from machine import Pin, I2C, PWM
import time
import json

# ---------- Settings ----------
I2C_SDA, I2C_SCL = 21, 22   # Grove port 2 (the board's I2C port)
SERVO_PIN = 4          # CHANGE to the pin your servo signal wire is on
LED_PIN = None          # pin of a white LED next to the sensor, or None if there isn't one
ROUNDS = 10
LOAD_SECONDS = 5        # countdown to drop the marble in
SAMPLES = 5             # readings averaged per marble
SERVO_WAIT_MS = 700     # time for a 180 degree turn
BRIGHT_SCALE = 10000    # same as config.py, so calib.json from calibrate.py matches
MAX_DISTANCE = 0.15     # same as config.py
ADDR = 0x10             # VEML6040 I2C address

# ---------- Sensor ----------
i2c = I2C(0, sda=Pin(I2C_SDA), scl=Pin(I2C_SCL), freq=100000)
found = i2c.scan()
print("I2C devices on SDA=%d SCL=%d: %s" % (I2C_SDA, I2C_SCL, [hex(a) for a in found]))
if ADDR not in found:
    print("VEML6040 (0x10) not found. Is it plugged into Grove port 2? Check the cable and power.")
    raise SystemExit

i2c.writeto_mem(ADDR, 0x00, bytes([0x20, 0x00]))   # on, 160 ms per reading, measures all the time
time.sleep_ms(200)
led = Pin(LED_PIN, Pin.OUT) if LED_PIN is not None else None


def read_raw():
    out = []
    for reg in (0x08, 0x09, 0x0A, 0x0B):              # red, green, blue, white
        d = i2c.readfrom_mem(ADDR, reg, 2)
        out.append(d[0] | (d[1] << 8))
    return out


def features():
    """Average of SAMPLES readings: raw [R, G, B, W] and [red share, green share, blue share, brightness]."""
    if led:
        led.on()
        time.sleep_ms(200)
    total = [0, 0, 0, 0]
    for i in range(SAMPLES):
        time.sleep_ms(170)                            # wait for a fresh reading
        total = [t + x for t, x in zip(total, read_raw())]
    if led:
        led.off()
    raw = [t // SAMPLES for t in total]
    rgb = (raw[0] + raw[1] + raw[2]) or 1
    return raw, [raw[0] / rgb, raw[1] / rgb, raw[2] / rgb, raw[3] / BRIGHT_SCALE]


# Real color names if calibrate.py has been run on this board, otherwise a rough guess
try:
    with open("calib.json") as f:
        CALIB = json.load(f)
    print("Using calib.json:", list(CALIB))
except OSError:
    CALIB = None
    print("No calib.json on the board: colors are rough guesses (run calibrate.py for real names)")


def name_color(f):
    if CALIB:
        best, best_d = None, 999
        for name, ref in CALIB.items():
            d = sum((a - b) ** 2 for a, b in zip(f, ref)) ** 0.5
            if d < best_d:
                best, best_d = name, d
        if best_d > MAX_DISTANCE:
            return "unknown (closest %s, distance %.3f)" % (best, best_d)
        return "%s (distance %.3f)" % (best, best_d)
    r, g, b = f[0], f[1], f[2]
    if max(r, g, b) - min(r, g, b) < 0.08:
        return "white/grey/black? (rough guess)"
    return {r: "reddish", g: "greenish", b: "bluish"}[max(r, g, b)] + " (rough guess)"


def show(label, raw, f):
    print("  %s raw R=%d G=%d B=%d W=%d | shares R=%.2f G=%.2f B=%.2f | brightness=%.3f"
          % (label, raw[0], raw[1], raw[2], raw[3], f[0], f[1], f[2], f[3]))


# ---------- Servo: rests at 180, turns to 0 to drop, then comes back ----------
REST_ANGLE = 180
DROP_ANGLE = 0
servo = None


def angle_to_duty(angle):
    return (500 + angle * 2000 // 180) * 65535 // 20000


def move(angle):
    global servo
    if servo is None:
        servo = PWM(Pin(SERVO_PIN), freq=50, duty_u16=angle_to_duty(angle))
    else:
        servo.duty_u16(angle_to_duty(angle))
    time.sleep_ms(SERVO_WAIT_MS)


def drop():
    move(DROP_ANGLE)    # turn to spit the marble out
    move(REST_ANGLE)    # and back, ready for the next one


# ---------- Test ----------
print("\nReading with whatever is in the slot now, for comparison:")
raw, f = features()
show("now  ", raw, f)

for n in range(1, ROUNDS + 1):
    print("\nRound %d/%d: drop a marble in the funnel" % (n, ROUNDS))
    for s in range(LOAD_SECONDS, 0, -1):
        print("  %d..." % s)
        time.sleep(1)
    raw, f = features()
    show("marble", raw, f)
    print("  color:", name_color(f))
    print("  spitting it out: servo -> %d and back to %d" % (DROP_ANGLE, REST_ANGLE))
    drop()

print("\nDone. The servo is back at %d degrees." % REST_ANGLE)