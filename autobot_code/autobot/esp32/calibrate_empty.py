# calibrate_empty.py - teaches the sensor what the slot looks like with NO marble in it, and adds
# that as "empty" to the calib.json you already have (the marble colors are kept as they are).
# Then sorter.read_color() says "empty slot" instead of guessing a color (an empty slot used to
# read as red), and test_lanes.py goes home to be reloaded as soon as the funnel is empty.
#
# Run it in Thonny (open it from /autobot, press Run), in the ARENA lighting, with the funnel
# EMPTY. It doesn't drop anything.
import sys
sys.path.append("/autobot")

import json
import sorter
import config as c

sorter.say = print          # no Wi-Fi/MQTT here

if not sorter.CALIB:
    print("No calib.json yet: run calibrate_sort.py first (it teaches the marble colors)")
    raise SystemExit

data = dict(sorter.CALIB)
input("Empty the funnel (no marble in the slot), then press Enter ")
total = [0, 0, 0, 0]
READS = 3
for i in range(READS):
    f = sorter.features()
    print("    R=%.3f G=%.3f B=%.3f bright=%.3f" % tuple(f))
    total = [t + x for t, x in zip(total, f)]
data["empty"] = [t / READS for t in total]

for path in ("calib.json", "/autobot/calib.json"):   # sorter.py looks in both places
    with open(path, "w") as f:
        json.dump(data, f)
print("\nSaved \"empty\" in calib.json (colors kept: %s)" % ", ".join(n for n in data if n != "empty"))

# How far "empty" is from each color: if one is very close, an empty slot could pass for it.
e = data["empty"]
print("Empty slot vs each color (bigger = easier to tell apart):")
for name in data:
    if name != "empty":
        print("  %s: %.3f" % (name, sum((a - b) ** 2 for a, b in zip(e, data[name])) ** 0.5))
