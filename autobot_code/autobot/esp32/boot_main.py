# boot_main.py - copy this to the ROOT of the ESP32 as main.py (not into /autobot):
#   mpremote cp boot_main.py :main.py
# The ESP32 runs /main.py at power-on, so the robot can start on battery, unplugged.
# It runs one program from /autobot, picked by RUN:
#   "test_drive" - drive test: waits for A, B, C, L0, L1, L2, HOME, WHERE from test_drive_to_tag.py
#   "main"       - the full mission (waits for Milan's message and GO)
# To switch, change RUN and copy this file again.
import sys
import time

RUN = "test_drive"

# Ctrl-C in this window (plugged in) stops it before the program starts; useful for copying files.
print("Starting /autobot/%s.py in 3 s (Ctrl-C to stop)" % RUN)
time.sleep(3)

sys.path.insert(0, "/autobot")      # look in /autobot first, so "main" means /autobot/main.py
__import__(RUN)                     # importing the file runs it
