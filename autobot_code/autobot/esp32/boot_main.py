# boot_main.py - copy this to the ROOT of the ESP32 as main.py (not into /autobot):
#   mpremote cp boot_main.py :main.py
# The ESP32 runs /main.py at power-on, so the robot can start on battery, unplugged.
# It runs one program from /autobot, picked by RUN:
#   "test_drive" - drive test: waits for A, B, C, L0, L1, L2, HOME, WHERE from test_drive_to_tag.py
#   "test_sort"  - one marble per S typed at the laptop
#   "test_lanes" - drawing zone: L0/L1/L2 drive to a lane of the rack under tag 4 and drop
#   "run_zones"  - the real zone run: waits for the zone colors (arena/drop) and GO, then on its own
#   "run_all"    - the WHOLE run: zone colors + GO, then drop boxes AND drawing, then the photo
#   "main"       - the old full mission (not up to date: use run_all)
# To switch, change RUN and copy this file again.
import sys
import time
from machine import Pin

# Motors off FIRST. Until a pin is set as an output it floats, and the motor driver can read
# a floating input as "on" (GPIO 14 also wiggles while the ESP32 boots). Same pins as config.py.
for _p in (14, 27, 13, 12):
    Pin(_p, Pin.OUT, value=0)

RUN = "run_zones"

# Ctrl-C in this window (plugged in) stops it before the program starts; useful for copying files.
print("Starting /autobot/%s.py in 3 s (Ctrl-C to stop)" % RUN)
time.sleep(3)

sys.path.insert(0, "/autobot")      # look in /autobot first, so "main" means /autobot/main.py
__import__(RUN)                     # importing the file runs it
