# Autobot code

## Files

| File | Where it runs | What it does |
| --- | --- | --- |
| `esp32/config.py` | ESP32 | Every setting: Wi-Fi, topics, pins, servo angles, timings, routes |
| `esp32/main.py` | ESP32 | The mission. Runs automatically at power-on |
| `esp32/sensor.py` | ESP32 | VEML6040: reads a marble and names its color |
| `esp32/calibrate.py` | ESP32 | Teaches the sensor each color and saves `calib.json` |
| `esp32/wheel.py` | ESP32 | Servo wheel: intake, sensor, hold, release |
| `esp32/drive.py` | ESP32 | Two DC motors: timed forward, backward and turns, routes |
| `esp32/net.py` | ESP32 | Wi-Fi + MQTT |
| `laptop/goal_reader.py` | Laptop | Stage 0: `goal.jpg` -> 3x3 colors -> MQTT |
| `laptop/camera.py` | Laptop | Saves `drawing.jpg` when the robot says "capture" |

## Setup

1. Flash MicroPython on the ESP32. If `from umqtt.simple import MQTTClient` fails in the REPL,
   connect to Wi-Fi and run `import mip; mip.install("umqtt.simple")`.
2. Fill in `config.py`: Wi-Fi, broker address, Milan's drop topic, color list, pins.
3. Copy all the `esp32/` files to the board (Thonny or `mpremote cp`).
   Rename `main.py` while testing, so it doesn't start by itself.

## Test in this order

1. **Servo:** in the REPL, `import wheel; wheel.to_sensor()`, then `hold()` and `release()`.
   Adjust the `ANGLE_` values until each position is right.
2. **Sensor:** `import calibrate`, in the arena lighting. Then `import sensor; sensor.color()`
   with a few marbles. If good marbles come back as "unknown", raise `MAX_DISTANCE`.
3. **Driving:** `import drive; drive.forward(1)`. Measure, and fix `MS_PER_FOOT`.
   Do the same for `drive.turn_left(90)` and `MS_PER_90`. Use the TRIM values if it drifts.
   Test both uphill and downhill, because the floor slopes.
4. **Routes:** `drive.run(c.ZONE_ROUTES["C"])` then `drive.run_back(...)`, for each zone and cell.
5. **MQTT:** run `goal_reader.py` and send test messages, for example with mosquitto:
   `mosquitto_pub -h BROKER -t arena/drop -m '{"A":"red","B":"white","C":"green"}'`
   `mosquitto_pub -h BROKER -t team1/go -m go`
6. **Full run:** put `main.py` back, start `camera.py`, power on the robot.

## Notes

- Ask Milan if his drop message is "retained". If it isn't, power on the robot before he sends it.
- Rejected marbles are dropped at the Loading Dock so the RC bot can collect them again.
- Make sure the robot doesn't drive over marbles it has already placed in the drawing.
