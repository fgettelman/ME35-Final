# main.py - runs automatically when the ESP32 starts.
# One marble per trip: read its color, then take it to the spot that needs it,
# or drop it right away if no open spot needs it.
import time
import config as c
import net
import sensor
import wheel
import drive


def wait_for(topic):
    """Waits until a message has arrived on this topic and returns it."""
    while topic not in net.inbox:
        net.check()
        time.sleep_ms(50)
    return net.inbox[topic]


def wait_for_go():
    for i in range(20):             # throw away any old "go" presses
        net.check()
    net.inbox.pop(c.TOPIC_GO, None)
    wait_for(c.TOPIC_GO)
    net.inbox.pop(c.TOPIC_GO, None)


def make_todo(drops, grid):
    """All 12 spots: zones C, B, A, then the 9 drawing cells, each with its color."""
    todo = []
    for zone in ("C", "B", "A"):
        todo.append({"name": zone, "color": drops[zone].lower(),
                     "route": c.ZONE_ROUTES[zone]})
    for row in range(3):
        for col in range(3):
            todo.append({"name": "cell %d,%d" % (row, col),
                         "color": grid[row][col].lower(),
                         "route": c.cell_route(row, col)})
    return todo


def pick_spot(todo, color):
    """Zones first. Drawing cells only after all three zones are done."""
    zones_left = [s for s in todo if s["name"] in ("A", "B", "C")]
    choices = zones_left if zones_left else todo
    for spot in choices:
        if spot["color"] == color:
            return spot
    return None


# ---------- Start ----------
net.connect()
wheel.intake()

# Stage 0 and Stage 3 messages
net.status("waiting for goal and drop colors")
grid = wait_for(c.TOPIC_GOAL)["grid"]
drops = wait_for(c.TOPIC_DROP)
todo = make_todo(drops, grid)
net.status("to-do: " + ", ".join(s["name"] + "=" + s["color"] for s in todo))

# One marble per trip until every spot is filled
while todo:
    net.status("ready: load one marble and press GO (%d spots left)" % len(todo))
    wait_for_go()

    wheel.to_sensor()
    color = sensor.color()
    spot = pick_spot(todo, color) if color else None

    if spot is None:
        net.status("%s is not needed now, dropping it" % color)
        wheel.release()
        continue

    net.status("%s -> %s" % (color, spot["name"]))
    wheel.hold()
    drive.run(spot["route"])
    wheel.release()
    drive.run_back(spot["route"])
    todo.remove(spot)

# Stage 4 finished: back at the dock, take the photo
net.status("done, taking photo")
net.send(c.TOPIC_CAMERA, "capture")
