# calibrate_sort.py - teaches the sensor each marble color, reading it EXACTLY the way the robot
# does when it sorts (sorter.features(), and sorter.drop() to drop it), so what it learns matches.
# (calibrate.py is older: it uses sensor.py / wheel.py and a sensor light that is turned off in
# config.py, so it doesn't match sorter.py.)
#
# Run it in Thonny (open it from /autobot, press Run), in the ARENA lighting. Needs in /autobot:
# config.py, sorter.py (and what sorter.py needs). Saves calib.json, which sorter.py loads.
import sys
sys.path.append("/autobot")

import json
import sorter
import config as c

sorter.say = print          # no Wi-Fi/MQTT here: sorter's messages go to the shell instead

data = {}
for name in c.COLORS:
    total = [0, 0, 0, 0]
    input("\nNext: %s. Empty the funnel, put in ONLY %s marbles, then press Enter " % (name, name))
    for i in range(c.CAL_MARBLES):
        input("  %s marble %d of %d loaded? Press Enter to read it " % (name, i + 1, c.CAL_MARBLES))
        f = sorter.features()
        print("    R=%.3f G=%.3f B=%.3f bright=%.3f" % tuple(f))
        total = [t + x for t, x in zip(total, f)]
        sorter.drop()                      # out it goes; the next one loads
    data[name] = [t / c.CAL_MARBLES for t in total]

for path in ("calib.json", "/autobot/calib.json"):   # sorter.py looks in both places
    with open(path, "w") as f:
        json.dump(data, f)
print("\nSaved calib.json")

# How far apart the colors are: the closest pair is the one most likely to be mixed up.
names = list(data)
pairs = []
for i in range(len(names)):
    for j in range(i + 1, len(names)):
        a, b = data[names[i]], data[names[j]]
        pairs.append((sum((x - y) ** 2 for x, y in zip(a, b)) ** 0.5, names[i], names[j]))
pairs.sort()
print("Closest colors (bigger = easier to tell apart):")
for d, a, b in pairs[:4]:
    print("  %s - %s: %.3f" % (a, b, d))
print("MAX_DISTANCE in config.py is %.2f; about half of the smallest number above is good."
      % c.MAX_DISTANCE)
