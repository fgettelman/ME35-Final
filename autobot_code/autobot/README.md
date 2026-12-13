# Autobot code

## Files

| File | Where it runs | What it does |
| --- | --- | --- |
| `esp32/config.py` | ESP32 | Every setting: Wi-Fi, topics, pins, servo, navigation, drawing lanes |
| `esp32/main.py` | ESP32 | The mission. Runs automatically at power-on |
| `esp32/sensor.py` | ESP32 | VEML6040: reads a marble and names its color |
| `esp32/calibrate.py` | ESP32 | Teaches the sensor each color and saves `calib.json` |
| `esp32/wheel.py` | ESP32 | Two-slot servo wheel: each 180° turn drops the loaded marble. Only moves to drop |
| `esp32/drive.py` | ESP32 | Two DC motors (plus timed moves for testing) |
| `esp32/nav.py` | ESP32 | Drives to zones A, B, C, the 3 drawing lanes, and back to the dock using the camera's ArUco positions |
| `esp32/net.py` | ESP32 | Wi-Fi + MQTT, reconnects by itself (motors stop while offline) |
| `laptop/goal_image/` | Laptop | **Put the goal .jpg here.** `tracker.py` reads it and sends the grid to the robot |
| `laptop/goal_reader.py` | Laptop | Stage 0: goal image -> 3x3 colors -> MQTT. Used by `tracker.py`; also runs on its own |
| `laptop/make_goal.py` | Laptop | Makes a random test `goal_image/goal.jpg` like the sample |
| `laptop/make_tags.py` | Laptop | Makes the 5 ArUco tags to print at exact size: `laptop/tags/tags.pdf` |
| `laptop/tracker.py` | Laptop | Overhead camera: finds the ArUco tags, sends robot + zone positions in mm, sends the goal grid when a .jpg appears in `goal_image/`, saves `drawing.jpg` on "capture" |
| `laptop/camera.py` | Laptop | Only saves `drawing.jpg`. Not needed when `tracker.py` runs (both can't open the camera) |

## Running it for real

Two computers, one program each. Nothing else to start.

- **Robot (ESP32):** runs by itself at power-on. `/main.py` on the board is `boot_main.py`, which
  starts `/autobot/main.py`. Before the real run, set `RUN = "main"` in `boot_main.py`
  (it may be on `"test_drive"`) and copy it again: `mpremote cp boot_main.py :main.py`.
- **Laptop:** `python tracker.py` (needs `pip install "opencv-python>=4.7" paho-mqtt pillow`).
  It is the overhead camera *and* it reads the goal image. The robot can't open a .jpg itself.

Steps:

1. **Laptop:** start `python tracker.py` in `laptop/`. Check that the camera window shows the tags.
2. **Laptop:** drag Milan's goal image into `laptop/goal_image/` (any name ending in `.jpg`;
   if there are several, the newest is used). Before or after starting the tracker is fine.
   Within a second the tracker prints the 3x3 grid and sends it to the robot (`team1/goal`,
   retained, so the robot gets it even if it is turned on later). Open `goal_image/goal_check.png`
   and compare it with the image: yellow = where it found the grid, each square = the color it read.
   A white border around the grid is cropped off. If a square is wrong, see `name_color()` in
   `goal_reader.py`. Dropping in a new image sends the new grid.
3. **Robot:** put it on the Loading Dock where the camera can see its tag, and power it on.
   It saves that spot as "home".
4. **Milan** sends the drop-zone colors (`arena/drop`).
5. **RC bot** loads the marbles, then press **GO** (`team1/go`).
6. **Robot runs on its own:** zones C, B, A first, then the drawing. Each lane (column of the goal
   image) only accepts its next color; a marble no open spot needs is dropped at the dock.
7. **Laptop:** when every spot is filled the robot is back at the dock and sends "capture";
   the tracker saves `drawing.jpg`.

The robot only moves once it has the grid, the drop colors and GO, in any order.
Practice without Milan's file: `python make_goal.py` writes a random `goal_image/goal.jpg`
(`--force` to replace it). Without the tracker: `python goal_reader.py` reads and sends the newest image.

## Setup

1. Flash MicroPython on the ESP32. If `from umqtt.simple import MQTTClient` fails in the REPL,
   connect to Wi-Fi and run `import mip; mip.install("umqtt.simple")`.
2. Fill in `config.py`: Wi-Fi, broker address, Milan's drop topic, color list, pins.
3. Copy all the `esp32/` files to the board (Thonny or `mpremote cp`).
   Rename `main.py` while testing, so it doesn't start by itself.

## Test in this order

1. **Servo:** in the REPL, `import wheel; wheel.drop()`. Each call turns the wheel 180°, drops the
   loaded marble and loads the next one. A marble is always loaded, so the wheel only turns to
   drop: not at power-on, not to read. `wheel_pos.txt` on the ESP32 remembers which end (0° or
   180°) the servo is at. If the wheel is turned by hand, fix or delete that file, or the next
   drop won't move.
2. **Sensor:** the marble is read where it's loaded. `import calibrate`, in the arena lighting,
   with one color at a time in the supply (each drop loads the next marble). Then `import sensor; sensor.color()`
   with a few marbles. If good marbles come back as "unknown", raise `MAX_DISTANCE`.
3. **Driving:** `import drive; drive.forward(1)`. Measure, and fix `MS_PER_FOOT`.
   Do the same for `drive.turn_left(90)` and `MS_PER_90`. Use the TRIM values if it drifts.
   Test both uphill and downhill, because the floor slopes.
4. **Tags:** print `laptop/tags/tags.pdf` (one tag per US Letter page) at **Actual Size / 100%**,
   not "Fit to Page". Check that each black square measures `TAG_MM` (100 mm) with a ruler: the
   tracker uses it to turn pixels into mm. Cut along the dotted line, keeping the white border,
   and tape them flat.

   | ID | Tag | Where it goes |
   | --- | --- | --- |
   | 0 | ROBOT | On top of the robot, top of the page towards the robot's front |
   | 1 | ZONE B | At zone B |
   | 2 | ZONE A | At zone A |
   | 3 | ZONE C | At zone C |
   | 4 | DRAWING | At the far end of the 3-lane grid, top of the page pointing at the grid |

   Run `tracker.py`.
   The red arrow must point the way the robot's front faces; if not, change `HEADING_OFFSET`.
   Each zone should show its letter.
5. **Camera navigation:** with `tracker.py` running, in the REPL:
   `import net, nav; net.connect(); dock = nav.wait_for_pose(); nav.to_zone("C")`, then `nav.to_dock(dock)`.
   If it turns away from the zone, set `TURN_SIGN = -1`. If it wobbles or overshoots, lower
   `STEER_GAIN` / `TURN_MAX`. Tune `ZONE_STOP_MM` until the exit hole stops over the zone.
6. **Lanes:** `nav.to_lane(0)`, `nav.to_lane(1)`, `nav.to_lane(2)`. Each should stop facing the tag,
   with the exit hole over that lane. Fix `DRAW_STOP_MM` (distance from the tag) and
   `LANE_OFFSETS_MM` (sideways, + = robot's right). Check that `LANE_FILL_ROWS` matches which
   end of goal.jpg is at the tag.
7. **MQTT:** with `tracker.py` running, run `make_goal.py` (or copy a .jpg into `goal_image/`) and check `goal_check.png`. Send test messages, for example with mosquitto:
   `mosquitto_pub -h BROKER -t arena/drop -m '{"A":"red","B":"white","C":"green"}'`
   `mosquitto_pub -h BROKER -t team1/go -m go` (GO is pressed once, to start the whole run)
8. **Reconnect:** during a run, turn the Wi-Fi hotspot or broker off and on. The robot should
   stop, print "Connection lost", and carry on once it reconnects.
9. **Full run:** put `main.py` back, start `tracker.py`, then power on the robot on the dock,
   where the camera can see its marker. It saves that spot and heading as "home".

## Notes

- Ask Milan if his drop message is "retained". If it isn't, power on the robot before he sends it.
- If the robot can't reach a zone or lane in `NAV_TIMEOUT_MS`, it comes back and drops the marble at the dock.
- Keep the zone markers and the robot's marker visible to the camera (not covered by the RC bot or arms).
- GO is pressed once on the RC controller, after the RC bot has transferred the marbles. After that
  the autobot runs on its own until every spot is filled, then sends "capture". The RC bot keeps
  the supply topped up, so a marble is always loaded.
- Rejected marbles are dropped at the Loading Dock.
- The drawing takes 9 marbles: 3 per lane, stacking towards the tag, so each lane only accepts its next color.
- Zones C, B, A are filled first; the lanes open once all three are done.
