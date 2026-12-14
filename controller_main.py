# main.py  (RC controller - save as main.py on the controller ESP32)
# Author: Ryan McLean
# Date: 12/13/2026
# Description: This file contains the code for the RC controller for the final project of
#              Tufts ME-35 in F26. It reads a joystick and three buttons and sends drive and
#              servo commands to the RC robot. All communication is done over MQTT.
#
#              camera/rc/drive   [x, y]   joystick, each -100..100 (x = right, y = forward)
#              camera/rc/intake  "up" / "down"
#              camera/rc/hatch   "open" / "close"  (the hatch button toggles)
#              camera/controller/go  "1"      (clicking the joystick)

import network
import time
import json
from machine import Pin, ADC
from umqtt.simple import MQTTClient
import my_secrets

#Define pins (placeholders - set to match your wiring)
JOY_X_PIN = 32              # Grove yellow wire (X). Must be ADC1 pins (32-39): ADC2 pins
JOY_Y_PIN = 39              # Grove white wire (Y).   don't work while WiFi is on.
                            # Run find_joystick_pins.py to see which pins your port uses.
INTAKE_UP_PIN = 25          # buttons are wired between the pin and GND
INTAKE_DOWN_PIN = 26        # (internal pull-ups, so pressed = 0)
HATCH_PIN = 27

#Joystick settings
JOY_X_SIGN = 1              # set to -1 if pushing right gives negative x
JOY_Y_SIGN = 1              # set to -1 if pushing forward gives negative y
DEADZONE = 8                # values within +/- this count as 0 (stick doesn't rest exactly centered)
JOY_SPAN = 17000            # raw distance from center to full tilt. The Grove Thumb Joystick only
                            # covers about 20-78% of the range, so full tilt is ~17000 from center,
                            # not ~32000. If full tilt gives less than 100, lower this.
JOY_PRESS_LEVEL = 62000     # Grove: clicking the stick drives X to maximum. Raw X above this
                            # is treated as a click (sends go), not "full right".

#Timing
LOOP_MS = 20                # how often to read the controls
MIN_SEND_MS = 30            # never send drive commands faster than this
HEARTBEAT_MS = 200          # resend the drive command at least this often, even if unchanged
                            # (the robot stops if it doesn't hear from the controller)
DEBOUNCE_MS = 200           # ignore extra presses of the same button within this time
PING_EVERY_MS = 10000       # keep the MQTT connection alive

SSID = my_secrets.SSID
PWD = my_secrets.PWD
BROKER_IP = my_secrets.camera_ip        # same broker as the camera computer
BROKER_PORT = my_secrets.camera_port
CLIENT_ID = "RC_CONTROLLER"             # must differ from every other device on the broker

TOPIC_DRIVE = "camera/rc/drive"
TOPIC_INTAKE = "camera/rc/intake"
TOPIC_HATCH = "camera/rc/hatch"
TOPIC_GO = "camera/controller/go"           # sent as "1" when the joystick is clicked

joy_x = ADC(Pin(JOY_X_PIN))
joy_y = ADC(Pin(JOY_Y_PIN))
joy_x.atten(ADC.ATTN_11DB)              # full 0-3.3 V range
joy_y.atten(ADC.ATTN_11DB)

intake_up_button = Pin(INTAKE_UP_PIN, Pin.IN, Pin.PULL_UP)
intake_down_button = Pin(INTAKE_DOWN_PIN, Pin.IN, Pin.PULL_UP)
hatch_button = Pin(HATCH_PIN, Pin.IN, Pin.PULL_UP)


# read_center()
# Inputs: adc - joystick axis
# Outputs: the axis reading at rest (0-65535)
# Description: Average a few readings at startup, so "centered" matches this joystick.
#              Don't touch (or click) the joystick while the controller boots.
def read_center(adc):
    total = 0
    for _ in range(32):
        total += adc.read_u16()
        time.sleep_ms(5)
    return total // 32


# axis_value()
# Inputs: raw - axis reading, center - its resting reading, sign - 1 or -1
# Outputs: position from -100 to 100
# Description: Scale the reading so full tilt (JOY_SPAN from center) is +/-100. The scale is
#              fixed: a growing scale would shrink after every click, when X briefly passes
#              through high readings on its way to maximum.
def axis_value(raw, center, sign):
    value = (raw - center) * 100 // JOY_SPAN
    value = max(-100, min(100, value)) * sign
    if abs(value) <= DEADZONE:
        return 0
    return value


# read_joystick()
# Inputs: None
# Outputs: ([x, y] each -100..100, clicked)
# Description: Read both axes. A click (X jumps to maximum) is reported as clicked = True,
#              with x = 0 so clicking the stick doesn't make the robot turn.
def read_joystick():
    raw_x, raw_y = joy_x.read_u16(), joy_y.read_u16()
    clicked = raw_x >= JOY_PRESS_LEVEL
    x = 0 if clicked else axis_value(raw_x, center_x, JOY_X_SIGN)
    return [x, axis_value(raw_y, center_y, JOY_Y_SIGN)], clicked


# connect_wifi()
# Inputs: None
# Outputs: True if connected
# Description: Connect to WiFi, waiting up to ~10 s.
def connect_wifi():
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    if not wlan.isconnected():
        print("Connecting to WiFi...")
        wlan.connect(SSID, PWD)
        for _ in range(20):
            if wlan.isconnected():
                break
            time.sleep_ms(500)
    if wlan.isconnected():
        print("WiFi Connected! IP:", wlan.ifconfig()[0])
        return True
    print("WiFi connection failed!")
    return False


# mqtt_connect()
# Inputs: broker, port
# Outputs: connected MQTT client, or None
# Description: Connect to the MQTT broker.
def mqtt_connect(broker, port):
    try:
        client = MQTTClient(client_id=CLIENT_ID, server=broker, port=port, keepalive=30)
        client.connect()
        print("MQTT Connected successfully!")
        return client
    except Exception as e:
        print(f"MQTT Connection failed: {e}")
        return None


# send()
# Inputs: client, topic, message
# Outputs: None
# Description: Publish one message and print it.
def send(client, topic, message):
    client.publish(topic, message)
    print(f"{topic} {message}")


#MAIN LOOP:
#
# Each pass reads the joystick and buttons:
#   - drive [x, y] is sent when it changes, and at least every HEARTBEAT_MS
#   - each button sends its command once per press (on press, not while held)
#   - clicking the joystick sends camera/controller/go 1, once per click

center_x = read_center(joy_x)
center_y = read_center(joy_y)
print(f"Joystick center: x={center_x} y={center_y}")
if not (10000 < center_x < 55000 and 10000 < center_y < 55000):
    print("WARNING: joystick center should be around 32000 (half of 3.3 V).")
    print("  Near 0 means no signal on these pins: the joystick isn't powered, or its port")
    print("  isn't on GPIO", JOY_X_PIN, "and", JOY_Y_PIN, "- run find_joystick_pins.py.")

def main():
    hatch_open = False                          # robot starts with the hatch closed
    buttons = [  # (button, name) - remembers each button's last state and press time
        {"pin": intake_up_button, "name": "intake up", "was_pressed": False, "last_press": 0},
        {"pin": intake_down_button, "name": "intake down", "was_pressed": False, "last_press": 0},
        {"pin": hatch_button, "name": "hatch", "was_pressed": False, "last_press": 0},
    ]
    click = {"was_pressed": False, "last_press": 0}   # joystick click, handled like a button

    while True:
        if not connect_wifi():
            time.sleep_ms(2000)
            continue
        client = mqtt_connect(BROKER_IP, BROKER_PORT)
        if client is None:
            time.sleep_ms(2000)
            continue

        last_drive = None
        last_sent = time.ticks_ms()
        last_ping = time.ticks_ms()
        try:
            while True:
                now = time.ticks_ms()

                # 1. Joystick -> drive
                drive, clicked = read_joystick()
                since_sent = time.ticks_diff(now, last_sent)
                if (drive != last_drive and since_sent >= MIN_SEND_MS) or since_sent >= HEARTBEAT_MS:
                    client.publish(TOPIC_DRIVE, json.dumps(drive))
                    if drive != last_drive:
                        print(f"{TOPIC_DRIVE} {drive}")
                    last_drive, last_sent = drive, now

                # 2. Buttons -> intake / hatch (once per press)
                for b in buttons:
                    pressed = b["pin"].value() == 0
                    if pressed and not b["was_pressed"] and \
                            time.ticks_diff(now, b["last_press"]) >= DEBOUNCE_MS:
                        b["last_press"] = now
                        if b["name"] == "intake up":
                            send(client, TOPIC_INTAKE, "up")
                        elif b["name"] == "intake down":
                            send(client, TOPIC_INTAKE, "down")
                        elif b["name"] == "hatch":
                            hatch_open = not hatch_open
                            send(client, TOPIC_HATCH, "open" if hatch_open else "close")
                    b["was_pressed"] = pressed

                # 3. Joystick click -> go (once per click)
                if clicked and not click["was_pressed"] and \
                        time.ticks_diff(now, click["last_press"]) >= DEBOUNCE_MS:
                    click["last_press"] = now
                    send(client, TOPIC_GO, "1")
                click["was_pressed"] = clicked

                # 4. Keep the connection alive
                if time.ticks_diff(now, last_ping) >= PING_EVERY_MS:
                    client.ping()
                    last_ping = now

                time.sleep_ms(LOOP_MS)
        except Exception as e:
            print(f"Connection lost: {e} - reconnecting")
            try:
                client.disconnect()
            except Exception:
                pass
            time.sleep_ms(1000)


main()