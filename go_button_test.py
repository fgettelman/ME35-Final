# go_button_test.py - the GO button on its own, for the CONTROLLER ESP32 (no car, no Bluetooth).
# Run it from Thonny on the controller board. It connects to Wi-Fi and the broker, then sends
# "go" on team1/go every time the button is pressed, printing each step, so you can see where a
# press gets stuck. Same pin, broker and Wi-Fi as ME35Final_Controller_Code.py.
# Needs on the board: Connect_tufts_eecs.py (Wi-Fi) and umqtt.simple
#   (one time, on Wi-Fi:  import mip; mip.install("umqtt.simple"))
# Check on the laptop:  mosquitto_sub -h 10.5.14.187 -t team1/go -v
import network
from machine import Pin
from time import sleep_ms
from umqtt.simple import MQTTClient

MQTT_BROKER = "10.5.14.187"      # arena broker (was 10.5.13.148, Mia's laptop) (same as config.py on the robot)
MQTT_TOPIC = b"team1/go"
MQTT_CLIENT_ID = "go-button-test"  # different from the robot's and the controller's IDs
BUTTON_PIN = 21                  # GPIO number; the button connects it to GND

button = Pin(BUTTON_PIN, Pin.IN, Pin.PULL_UP)
wlan = network.WLAN(network.STA_IF)
wlan.active(True)

print("1. Wi-Fi...")
if not wlan.isconnected():
    import Connect_tufts_eecs                # connects on import (same as the controller code)
    for i in range(50):
        if wlan.isconnected():
            break
        sleep_ms(200)
print("   Wi-Fi connected:", wlan.isconnected(), wlan.ifconfig()[0])

print("2. MQTT broker", MQTT_BROKER, "...")
client = MQTTClient(MQTT_CLIENT_ID, MQTT_BROKER, keepalive=30)
client.connect()
print("   MQTT connected")

print("3. Press the button (pin now reads %d: 1 = not pressed, 0 = pressed)" % button.value())
count = 0
loops = 0
while True:
    if button.value() == 0:
        count += 1
        if count == 3:                       # 3 x 20 ms pressed = a real press
            client.publish(MQTT_TOPIC, b"go")
            print("   pressed -> sent go on team1/go")
    else:
        count = 0
    loops += 1
    if loops % 500 == 0:                     # every 10 s: keep the broker connection alive
        client.ping()
    sleep_ms(20)
