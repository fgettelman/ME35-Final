# mqtt_check.py - checks Wi-Fi and MQTT step by step, nothing else (no motors).
# Run it in Thonny (open it and press Run) or:  mpremote run mqtt_check.py
# It drops any old Wi-Fi connection first, joins WIFI_SSID fresh, then connects to the broker
# the same way the RC bot does.
import sys
sys.path.append("/autobot")
import time
import network
import machine
import ubinascii
from umqtt.simple import MQTTClient
import config as c

w = network.WLAN(network.STA_IF)
w.active(True)
print("MAC address:", ubinascii.hexlify(w.config("mac"), ":").decode())
if w.isconnected():
    print("Was already on", w.config("essid"), w.ifconfig()[0], "- disconnecting")
w.disconnect()
time.sleep(1)

print("Joining", c.WIFI_SSID, "...")
w.connect(c.WIFI_SSID, c.WIFI_PASS)
for i in range(100):
    if w.isconnected():
        break
    time.sleep_ms(200)
if not w.isconnected():
    print("FAILED: could not join", c.WIFI_SSID, "(name/password, or not 2.4 GHz)")
    sys.exit()
ip, mask, gateway, dns = w.ifconfig()
print("Wi-Fi OK: network", w.config("essid"), "| robot", ip, "| gateway", gateway)

print("Connecting to broker", c.MQTT_BROKER, "port 1883 ...")
client_id = b"autobot-check-" + ubinascii.hexlify(machine.unique_id())
try:
    client = MQTTClient(client_id, c.MQTT_BROKER, port=1883, keepalive=30)
    client.connect()
except Exception as e:
    print("FAILED: broker connect:", repr(e))
    sys.exit()
client.publish(c.TOPIC_STATUS, "mqtt_check: hello from " + ip)
print("MQTT OK: sent a hello on", c.TOPIC_STATUS)
client.disconnect()
