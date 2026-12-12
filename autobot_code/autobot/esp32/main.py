# main.py - runs automatically when the ESP32 starts.
# Waits for GO once (pressed on the RC controller after the RC bot has transferred the
# marbles), then runs on its own: one marble per trip, read its color where it was loaded,
# take it to the spot that needs it, or drop it right away if no open spot needs it.
# Stops when every spot is filled. The RC bot keeps the supply topped up, so it never runs dry.
# The wheel only turns to drop a marble: every 180 degree turn drops the loaded marble and
# loads the next, so a marble is always loaded and the wheel never turns for anything else.
import time
import config as c
import net
import sensor
import wheel
import drive
import nav


def wait_for(topic):
    """Waits until a message has arrived on this topic and returns it."""
    while topic not in net.inbox:
        net.check()
        time.sleep_ms(50)
    return net.inbox[topic]


def make_todo(drops, grid):
    """Every spot with the colors it still needs, in order:
    zones C, B, A (one marble each), then the 3 drawing lanes (3 marbles each).
    A lane is a column of goal.jpg; marbles stack in it, so it only takes its next color."""
    todo = []
    for zone in ("C", "B", "A"):
        todo.append({"name": zone, "zone": zone, "colors": [drops[zone].lower()]})
    for col in range(3):
        todo.append({"name": "lane %d" % col, "lane": col,
                     "colors": [grid[row][col].lower() for row in c.LANE_FILL_ROWS]})
    return todo


def pick_spot(todo, color):
    """Zones first. The lanes only after all three zones are done."""
    zones_left = [s for s in todo if "zone" in s]
    for spot in zones_left or todo:
        if spot["colors"][0] == color:
            return spot
    return None


def marbles_left():
    return sum(len(s["colors"]) for s in todo)


def trip(spot):
    """Drives to the spot, drops the marble, comes back to the dock.
    If the spot can't be reached, the marble is dropped at the dock instead."""
    if "zone" in spot:
        reached = nav.to_zone(spot["zone"])
    else:
        reached = nav.to_lane(spot["lane"])
    if reached:
        wheel.drop()
        spot["colors"].pop(0)
        if not spot["colors"]:
            todo.remove(spot)
    else:
        net.status("could not reach %s" % spot["name"])

    if not nav.to_dock(dock):
        net.status("could not get back to the dock, trying again")
        nav.to_dock(dock)           # one more try; then carry on from wherever it is
        return                      # not dropped: the same marble is read again next
    if not reached:
        net.status("dropping the marble at the dock")
        wheel.drop()


# ---------- Start ----------
net.on_lost = drive.halt        # never keep driving while the connection is down
net.connect()

# The robot starts on the Loading Dock: remember that spot and heading as "home"
net.status("waiting for the camera to see the robot (is tracker.py running?)")
dock = nav.wait_for_pose()
net.status("dock at x=%d y=%d heading=%d" % tuple(int(v) for v in dock))

# Stage 0 and Stage 3 messages, and the one GO after the RC bot's run (any order)
net.status("waiting for goal colors, drop colors and GO")
grid = wait_for(c.TOPIC_GOAL)["grid"]
drops = wait_for(c.TOPIC_DROP)
todo = make_todo(drops, grid)
net.status("to-do: " + ", ".join(s["name"] + "=" + "/".join(s["colors"]) for s in todo))
wait_for(c.TOPIC_GO)            # a GO pressed earlier still counts
net.status("GO: starting")

# One marble per trip, no waiting, until every spot is filled
while todo:
    color = sensor.color()          # read where it sits: no wheel turn (that would drop it)
    spot = pick_spot(todo, color) if color else None
    if spot is None:
        net.status("%s is not needed now, dropping it (%d marbles left to place)"
                   % (color or "unknown color", marbles_left()))
        wheel.drop()
        continue

    net.status("%s -> %s" % (color, spot["name"]))
    trip(spot)

# Finished: back at the dock, take the photo
net.status("done, taking photo")
net.send(c.TOPIC_CAMERA, "capture")
