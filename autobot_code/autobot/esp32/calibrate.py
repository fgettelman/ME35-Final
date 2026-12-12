# calibrate.py - teach the sensor each marble color. Run it from the REPL:
#   >>> import calibrate
# Do this in the arena lighting. It saves calib.json on the ESP32.
# Each drop loads the next marble, so fill the supply with ONE color at a time.
import sys
sys.path.append("/autobot")

import json
import sensor
import wheel
import config as c

data = {}
for name in c.COLORS:
    total = [0, 0, 0, 0]
    for i in range(c.CAL_MARBLES):
        if i == 0:
            input("Fill the supply with %s marbles only, then press Enter " % name)
        input("%s marble %d loaded? Press Enter to read it " % (name, i + 1))
        f = sensor.features()
        print("  ", [round(x, 3) for x in f])
        total = [t + x for t, x in zip(total, f)]
        wheel.drop()                # out it goes; the next marble loads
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
