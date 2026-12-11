# net.py - Wi-Fi and MQTT, with automatic reconnect.
import network
import time
import json
from umqtt.simple import MQTTClient
import config as c
import beep

inbox = {}          # topic -> last message received
received_at = {}    # topic -> time.ticks_ms() when it arrived
on_lost = None      # main.py sets this to drive.halt, so the robot stops while offline
client = None

TOPICS = (c.TOPIC_DROP, c.TOPIC_GOAL, c.TOPIC_GO, c.TOPIC_POSE)
_wlan = network.WLAN(network.STA_IF)
_last_ping = 0


def _on_message(topic, msg):
    topic = topic.decode()
    msg = msg.decode()
    try:
        msg = json.loads(msg)
    except ValueError:
        pass                    # plain text like "go"
    inbox[topic] = msg
    received_at[topic] = time.ticks_ms()
    if topic != c.TOPIC_POSE:   # poses arrive 10 times a second: too many to print or beep
        print("got", topic, msg)
        beep.received()


def _connect_wifi():
    _wlan.active(True)
    # The ESP32 stays on its old network through a soft reset (Thonny Stop, Ctrl-D), so
    # "already connected" may mean the wrong network: leave it and join WIFI_SSID.
    if _wlan.isconnected() and _wlan.config("essid") != c.WIFI_SSID:
        print("Wi-Fi: on %s, switching to %s" % (_wlan.config("essid"), c.WIFI_SSID))
        _wlan.disconnect()
        time.sleep_ms(500)
    while not _wlan.isconnected():
        print("Wi-Fi: connecting...")
        try:
            _wlan.disconnect()
            _wlan.connect(c.WIFI_SSID, c.WIFI_PASS)
        except OSError as e:
            print("Wi-Fi error:", e)
        for i in range(50):                     # wait up to 10 s, then try again
            if _wlan.isconnected():
                break
            time.sleep_ms(200)
    print("Wi-Fi connected:", _wlan.ifconfig()[0])


def _connect_mqtt():
    global client, _last_ping
    client = MQTTClient(c.CLIENT_ID, c.MQTT_BROKER, keepalive=c.MQTT_KEEPALIVE)
    client.set_callback(_on_message)
    client.connect()
    for topic in TOPICS:
        client.subscribe(topic)
    _last_ping = time.ticks_ms()
    print("MQTT connected")
    beep.connected()
    client.publish(c.TOPIC_STATUS, "connected to MQTT")   # the laptop beeps when it sees this


def connect():
    """Connects Wi-Fi and MQTT. Keeps trying until both work."""
    while True:
        _connect_wifi()
        try:
            _connect_mqtt()
            return
        except OSError as e:
            print("MQTT connect failed:", e)
            time.sleep_ms(1000)


def _reconnect(why):
    print("Connection lost:", why)
    if on_lost:
        on_lost()               # stop the motors before we block here
    try:
        client.sock.close()
    except Exception:
        pass
    connect()


def check():
    """Call often: handles waiting messages, keeps the connection alive, reconnects if needed."""
    global _last_ping
    if not _wlan.isconnected():
        _reconnect("Wi-Fi down")
        return
    try:
        if time.ticks_diff(time.ticks_ms(), _last_ping) > c.MQTT_KEEPALIVE * 1000 // 3:
            client.ping()
            _last_ping = time.ticks_ms()
        for i in range(10):     # check_msg handles at most one message per call
            client.check_msg()
    except OSError as e:
        _reconnect(e)


def send(topic, msg):
    if not isinstance(msg, str):
        msg = json.dumps(msg)
    while True:
        try:
            client.publish(topic, msg)
            return
        except OSError as e:
            _reconnect(e)


def status(text):
    print(text)
    send(c.TOPIC_STATUS, text)
