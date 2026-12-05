# calibrate.py - teach the sensor each marble color. Run it from the REPL:
#   >>> import calibrate
# Do this in the arena lighting. It saves calib.json on the ESP32.
import json
import sensor
import wheel
import config as c

data = {}
for name in c.COLORS:
    total = [0, 0, 0, 0]
    for i in range(c.CAL_MARBLES):
        wheel.intake()
        input("Put %s marble %d in the pocket, then press Enter " % (name, i + 1))
        wheel.to_sensor()
        f = sensor.features()
        print("  ", [round(x, 3) for x in f])
        total = [t + x for t, x in zip(total, f)]
        wheel.release()
    data[name] = [t / c.CAL_MARBLES for t in total]

with open("calib.json", "w") as f:
    json.dump(data, f)
print("Saved calib.json")

# How far apart the colors are. Set MAX_DISTANCE in config.py to about half the smallest one.
names = list(data)
for i in range(len(names)):
    for j in range(i + 1, len(names)):
        a, b = data[names[i]], data[names[j]]
        d = sum((x - y) ** 2 for x, y in zip(a, b)) ** 0.5
        print("%s - %s: %.3f" % (names[i], names[j], d))
