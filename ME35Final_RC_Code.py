# car.py - runs on the CAR ESP32 (BLE peripheral)
# Copy to the car board as main.py (or import it from main.py).

import bluetooth
import struct
import uasyncio as asyncio
from machine import Pin, PWM
from time import ticks_ms, ticks_diff

# =====================================================================
# SETTINGS - everything you may want to change is in this block
# =====================================================================

# ---------- BLE (must match controller.py) ----------
DEVICE_NAME = "RC-CAR"
SERVICE_UUID = "6e0a0001-0000-4c0e-9c52-0d1c5a7a0001"
DRIVE_UUID = "6e0a0002-0000-4c0e-9c52-0d1c5a7a0001"    # controller -> car (write)
ADV_INTERVAL_US = 100000

# ---------- Motors ----------
# Motor 1 = LEFT, Motor 2 = RIGHT.
# PIN_A is the "forward" pin and PIN_B the "backward" pin of each motor.
LEFT_PIN_A = 14
LEFT_PIN_B = 27
RIGHT_PIN_A = 12
RIGHT_PIN_B = 13
LEFT_REVERSED = False        # set True if the LEFT motor spins the wrong way
RIGHT_REVERSED = False       # set True if the RIGHT motor spins the wrong way
PWM_FREQ_HZ = 1000
MAX_SPEED_PERCENT = 100      # cap on motor speed (1-100)

# ---------- Spinner motor (MOSFET driver on servo header D4, always on) ----------
SPINNER_PIN = 4              # D4 = GPIO4 (M3 in the test code)
SPINNER_SPEED_PERCENT = 50   # 0-100. Test code said keep <= 50 until supply/heat is checked
SPINNER_FREQ_HZ = 20000      # same as the test code
SPINNER_RAMP_STEP = 5        # soft start: percent per step
SPINNER_RAMP_DELAY_MS = 40   # soft start: delay between steps

# ---------- Servo (D5, actuated by the controller button) ----------
SERVO_PIN = 5                # D5 = GPIO5
SERVO_FREQ_HZ = 50
SERVO_MIN_US = 500           # pulse width at 0 degrees (many servos: 500-1000)
SERVO_MAX_US = 2500          # pulse width at 180 degrees (many servos: 2000-2500)
SERVO_REST_ANGLE = 0         # position when the button is NOT pressed
SERVO_ACTIVE_ANGLE = 90      # position when actuated
SERVO_MODE = "hold"          # "hold"   = active only while the button is held
                             # "toggle" = each press flips between rest / active
SERVO_UPDATE_MS = 20

# ---------- Driving ----------
DRIVE_TIMEOUT_MS = 500       # stop if no drive packet arrives for this long (0 = disabled)
DRIVE_UPDATE_MS = 20         # how often the motors are updated

# ---------- Motor test (runs once at boot) ----------
MOTOR_TEST_ON_BOOT = False    # run the test first. Put the car on blocks!
MOTOR_TEST_ONLY = False      # True = do the test and stop (no BLE)
MOTOR_TEST_SPEED = 50        # percent
MOTOR_TEST_STEP_MS = 1500
MOTOR_TEST_PAUSE_MS = 700

# =====================================================================

_IRQ_CENTRAL_CONNECT = 1
_IRQ_CENTRAL_DISCONNECT = 2
_IRQ_GATTS_WRITE = 3

_FLAG_WRITE_NO_RESPONSE = 0x0004
_FLAG_WRITE = 0x0008


# ---------------------------------------------------------------------
# Motors
# ---------------------------------------------------------------------
class Motor:
    def __init__(self, pin_fwd, pin_bwd, reversed_):
        if reversed_:
            pin_fwd, pin_bwd = pin_bwd, pin_fwd
        self.fwd = PWM(Pin(pin_fwd), freq=PWM_FREQ_HZ, duty_u16=0)
        self.bwd = PWM(Pin(pin_bwd), freq=PWM_FREQ_HZ, duty_u16=0)

    def set(self, speed):
        """speed: -100 (full backward) .. 0 (stop) .. 100 (full forward)"""
        speed = max(-100, min(100, int(speed)))
        duty = abs(speed) * 65535 // 100
        if speed > 0:
            self.bwd.duty_u16(0)
            self.fwd.duty_u16(duty)
        elif speed < 0:
            self.fwd.duty_u16(0)
            self.bwd.duty_u16(duty)
        else:
            self.fwd.duty_u16(0)
            self.bwd.duty_u16(0)


class Spinner:
    """DC motor behind a MOSFET driver, fed with PWM on a servo-header pin."""

    def __init__(self, pin, freq):
        self.pwm = PWM(Pin(pin), freq=freq, duty_u16=0)

    def set(self, percent):
        percent = max(0, min(100, int(percent)))
        self.pwm.duty_u16(percent * 65535 // 100)

    async def ramp_to(self, target):
        """Soft start, like the test code (avoids a current spike at boot)."""
        p = 0
        while p + SPINNER_RAMP_STEP < target:
            p += SPINNER_RAMP_STEP
            self.set(p)
            await asyncio.sleep_ms(SPINNER_RAMP_DELAY_MS)
        self.set(target)


class Servo:
    def __init__(self, pin):
        self.pwm = PWM(Pin(pin), freq=SERVO_FREQ_HZ, duty_u16=0)
        self.period_us = 1000000 // SERVO_FREQ_HZ

    def set_angle(self, angle):
        angle = max(0, min(180, angle))
        pulse_us = SERVO_MIN_US + (SERVO_MAX_US - SERVO_MIN_US) * angle // 180
        self.pwm.duty_u16(pulse_us * 65535 // self.period_us)


def mix(throttle, steer):
    """throttle, steer in -100..100 -> (left, right) speeds.
    steer > 0 turns right (left side faster / right side slower or backward),
    steer < 0 turns left. With throttle 0 the car spins on the spot."""
    left = max(-100, min(100, throttle + steer))
    right = max(-100, min(100, throttle - steer))
    return left * MAX_SPEED_PERCENT // 100, right * MAX_SPEED_PERCENT // 100


async def motor_test(left, right):
    s = MOTOR_TEST_SPEED
    steps = [
        ("LEFT motor FORWARD", s, 0),
        ("LEFT motor BACKWARD", -s, 0),
        ("RIGHT motor FORWARD", 0, s),
        ("RIGHT motor BACKWARD", 0, -s),
        ("BOTH FORWARD (car should drive straight ahead)", s, s),
        ("BOTH BACKWARD", -s, -s),
        ("SPIN LEFT (left backward, right forward)", -s, s),
        ("SPIN RIGHT (left forward, right backward)", s, -s),
    ]
    print("=== MOTOR TEST ===")
    print("If a motor goes the wrong way, set LEFT_REVERSED / RIGHT_REVERSED.")
    for label, l, r in steps:
        print(label)
        left.set(l)
        right.set(r)
        await asyncio.sleep_ms(MOTOR_TEST_STEP_MS)
        left.set(0)
        right.set(0)
        await asyncio.sleep_ms(MOTOR_TEST_PAUSE_MS)
    print("=== MOTOR TEST DONE ===")


# ---------------------------------------------------------------------
# BLE (peripheral)
# ---------------------------------------------------------------------
class CarBLE:
    def __init__(self):
        self.ble = bluetooth.BLE()
        self.ble.active(True)
        self.ble.irq(self._irq)

        service = (
            bluetooth.UUID(SERVICE_UUID),
            (
                (bluetooth.UUID(DRIVE_UUID), _FLAG_WRITE | _FLAG_WRITE_NO_RESPONSE),
            ),
        )
        ((self.h_drive,),) = self.ble.gatts_register_services((service,))

        self.conn = None
        self.steer = 0
        self.throttle = 0
        self.button = 0              # 1 while the controller button is pressed
        self.last_cmd = ticks_ms()
        self._advertise()

    @property
    def connected(self):
        return self.conn is not None

    def command_fresh(self):
        """True while connected and drive packets are still arriving."""
        if self.conn is None:
            return False
        if DRIVE_TIMEOUT_MS > 0 and ticks_diff(ticks_ms(), self.last_cmd) > DRIVE_TIMEOUT_MS:
            return False
        return True

    def _advertise(self):
        name = DEVICE_NAME.encode()
        payload = b"\x02\x01\x06" + bytes((len(name) + 1, 0x09)) + name
        self.ble.gap_advertise(ADV_INTERVAL_US, adv_data=payload)
        print("Advertising as", DEVICE_NAME)

    def _irq(self, event, data):
        if event == _IRQ_CENTRAL_CONNECT:
            self.conn = data[0]
            self.steer = 0
            self.throttle = 0
            self.button = 0
            self.last_cmd = ticks_ms()
            print("Controller connected")
        elif event == _IRQ_CENTRAL_DISCONNECT:
            self.conn = None
            self.steer = 0
            self.throttle = 0
            self.button = 0
            print("Controller disconnected - motors stopped")
            self._advertise()
        elif event == _IRQ_GATTS_WRITE:
            handle = data[1]
            if handle == self.h_drive:
                raw = self.ble.gatts_read(handle)
                if len(raw) >= 2:
                    self.steer, self.throttle = struct.unpack("<bb", raw[:2])
                    # 3rd byte (optional) = button state
                    self.button = 1 if (len(raw) >= 3 and raw[2]) else 0
                    self.last_cmd = ticks_ms()


# ---------------------------------------------------------------------
# Tasks
# ---------------------------------------------------------------------
async def drive_task(link, left, right):
    while True:
        if not link.command_fresh():
            left.set(0)
            right.set(0)
        else:
            l, r = mix(link.throttle, link.steer)
            left.set(l)
            right.set(r)
        await asyncio.sleep_ms(DRIVE_UPDATE_MS)


async def servo_task(link, servo):
    """Moves the servo on D5 according to the controller button."""
    active = False
    last_active = None       # forces the servo to the rest position at start
    prev_pressed = 0
    while True:
        pressed = link.button if link.command_fresh() else 0

        if SERVO_MODE == "toggle":
            if pressed and not prev_pressed:     # rising edge only
                active = not active
        else:                                    # "hold"
            active = bool(pressed)
        prev_pressed = pressed

        if active != last_active:
            servo.set_angle(SERVO_ACTIVE_ANGLE if active else SERVO_REST_ANGLE)
            last_active = active
        await asyncio.sleep_ms(SERVO_UPDATE_MS)


async def main():
    left = Motor(LEFT_PIN_A, LEFT_PIN_B, LEFT_REVERSED)
    right = Motor(RIGHT_PIN_A, RIGHT_PIN_B, RIGHT_REVERSED)

    if MOTOR_TEST_ON_BOOT:
        await motor_test(left, right)
        if MOTOR_TEST_ONLY:
            return

    # Spinner motor on D4: runs from boot, independent of Bluetooth.
    spinner = Spinner(SPINNER_PIN, SPINNER_FREQ_HZ)
    await spinner.ramp_to(SPINNER_SPEED_PERCENT)
    print("Spinner running at {}%".format(SPINNER_SPEED_PERCENT))

    servo = Servo(SERVO_PIN)
    servo.set_angle(SERVO_REST_ANGLE)

    link = CarBLE()
    asyncio.create_task(drive_task(link, left, right))
    asyncio.create_task(servo_task(link, servo))
    while True:
        await asyncio.sleep(1)


try:
    asyncio.run(main())
finally:
    asyncio.new_event_loop()