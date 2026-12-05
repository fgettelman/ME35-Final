# net.py - Wi-Fi and MQTT.
import network
import time
import json
from umqtt.simple import MQTTClient
import config as c

inbox = {}      # topic -> last message received
client = None


def _on_message(topic, msg):
    topic = topic.decode()
    msg = msg.decode()
    try:
        msg = json.loads(msg)
    except ValueError:
        pass                    # plain text like "go"
    inbox[topic] = msg
    print("got", topic, msg)


def connect():
    global client
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    if not wlan.isconnected():
        wlan.connect(c.WIFI_SSID, c.WIFI_PASS)
        while not wlan.isconnected():
            time.sleep_ms(200)
    print("Wi-Fi connected:", wlan.ifconfig()[0])

    client = MQTTClient(c.CLIENT_ID, c.MQTT_BROKER)
    client.set_callback(_on_message)
    client.connect()
    for topic in (c.TOPIC_DROP, c.TOPIC_GOAL, c.TOPIC_GO):
        client.subscribe(topic)
    print("MQTT connected")


def check():
    """Call often: handles one waiting message, if any."""
    client.check_msg()


def send(topic, msg):
    if not isinstance(msg, str):
        msg = json.dumps(msg)
    client.publish(topic, msg)


def status(text):
    print(text)
    send(c.TOPIC_STATUS, text)
