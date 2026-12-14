# main.py  (RC robot - save as main.py on the robot ESP32)
# Author: Ryan McLean
# Date: 12/13/2026
# Description: This file contains the code for the RC robot for the final project of
#              Tufts ME-35 in F26. It drives two motors and two servos (intake and hatch)
#              from commands sent by the RC controller. All communication is done over MQTT.
#
#              camera/rc/drive   [x, y]   each -100..100 (x = turn right, y = forward)
#              camera/rc/intake  "up" / "down"
#              camera/rc/hatch   "open" / "close"

import network
import time
import json
from machine import Pin, PWM
from umqtt.simple import MQTTClient
import my_secrets

#Define pins (placeholders - set to match your wiring)
LEFT_PINS = (12, 13)        # motor driver inputs for the left motor (a, b)
RIGHT_PINS = (14, 27)       # motor driver inputs for the right motor (a, b)
INTAKE_SERVO_PINS = (4, 5)    # the two intake servos, which move together
HATCH_SERVO_PIN = 18

LEFT_SIGN = 1               # set to -1 if a motor spins the wrong way
RIGHT_SIGN = 1

#Servo positions in degrees (placeholders - set after testing)
INTAKE_UP_ANGLE = 170       # angles for the first intake servo
INTAKE_DOWN_ANGLE = 60
INTAKE_2_MIRRORED = True    # second servo is mounted facing the first, so it turns the
                            # opposite way (gets 180 - angle). Set False if they face the same way.
INTAKE_2_TRIM = 0           # degrees added to the second servo to line it up with the first
HATCH_OPEN_ANGLE = 90
HATCH_CLOSED_ANGLE = 20

SERVO_MIN_US = 500          # pulse width for 0 degrees   (check your servo's datasheet)
SERVO_MAX_US = 2500         # pulse width for 180 degrees

#Safety
DRIVE_TIMEOUT_MS = 600      # stop the motors if no drive command arrives for this long
PING_EVERY_MS = 10000       # keep the MQTT connection alive
LOOP_MS = 20

SSID = my_secrets.SSID
PWD = my_secrets.PWD
BROKER_IP = my_secrets.camera_ip        # same broker as the camera computer
BROKER_PORT = my_secrets.camera_port
CLIENT_ID = "RC_ROBOT"                  # must differ from every other device on the broker

TOPIC_DRIVE = "camera/rc/drive"
TOPIC_INTAKE = "camera/rc/intake"
TOPIC_HATCH = "camera/rc/hatch"
TOPICS = (TOPIC_DRIVE, TOPIC_INTAKE, TOPIC_HATCH)

left_motor = (PWM(Pin(LEFT_PINS[0]), freq=1000), PWM(Pin(LEFT_PINS[1]), freq=1000))
right_motor = (PWM(Pin(RIGHT_PINS[0]), freq=1000), PWM(Pin(RIGHT_PINS[1]), freq=1000))
intake_servo_1 = PWM(Pin(INTAKE_SERVO_PINS[0]), freq=50)
intake_servo_2 = PWM(Pin(INTAKE_SERVO_PINS[1]), freq=50)
hatch_servo = PWM(Pin(HATCH_SERVO_PIN), freq=50)

last_drive_ms = time.ticks_ms()   # when the last drive command arrived
motors_moving = False


# set_motor()
# Inputs: motor - (pwm_a, pwm_b), sign - 1 or -1, speed - -100..100 (negative = backwards)
# Outputs: None
# Description: Run one motor at the given speed and direction.
def set_motor(motor, sign, speed):
    speed = max(-100, min(100, speed)) * sign
    duty = int(abs(speed) * 65535 / 100)
    motor[0].duty_u16(duty if speed > 0 else 0)
    motor[1].duty_u16(duty if speed < 0 else 0)


# drive()
# Inputs: x - turn (-100 left .. 100 right), y - speed (-100 backwards .. 100 forwards)
# Outputs: None
# Description: Mix joystick x/y into left and right motor speeds. Negative y drives both
#              motors backwards; negative x turns left (left wheel slower/backwards).
def drive(x, y):
    global motors_moving
    left = y + x
    right = y - x
    biggest = max(abs(left), abs(right), 100)       # keep both within -100..100,
    left = left * 100 // biggest                    # preserving the turn
    right = right * 100 // biggest
    set_motor(left_motor, LEFT_SIGN, left)
    set_motor(right_motor, RIGHT_SIGN, right)
    motors_moving = left != 0 or right != 0


# stop()
# Inputs: None
# Outputs: None
# Description: Stop both motors.
def stop():
    drive(0, 0)


# set_servo()
# Inputs: servo - PWM pin, angle - degrees 0..180
# Outputs: None
# Description: Move a servo to an angle.
def set_servo(servo, angle):
    angle = max(0, min(180, angle))
    pulse_us = SERVO_MIN_US + (SERVO_MAX_US - SERVO_MIN_US) * angle / 180
    servo.duty_u16(int(pulse_us * 65535 / 20000))   # 50 Hz = 20000 us period


# set_intake()
# Inputs: angle - degrees 0..180, for the first intake servo
# Outputs: None
# Description: Move both intake servos together. The second one is mirrored and trimmed
#              (see INTAKE_2_MIRRORED and INTAKE_2_TRIM) so both sides end up level.
def set_intake(angle):
    angle_2 = (180 - angle if INTAKE_2_MIRRORED else angle) + INTAKE_2_TRIM
    set_servo(intake_servo_1, angle)
    set_servo(intake_servo_2, angle_2)


# sub_cb()
# Inputs: topic, msg - an incoming MQTT message
# Outputs: None
# Description: Act on commands from the controller. Bad messages are printed and ignored.
def sub_cb(topic, msg):
    global last_drive_ms
    t, m = topic.decode(), msg.decode().strip()
    try:
        if t == TOPIC_DRIVE:
            x, y = json.loads(m)                        # expects [x, y]
            drive(int(x), int(y))
            last_drive_ms = time.ticks_ms()

        elif t == TOPIC_INTAKE:
            if m == "up":
                set_intake(INTAKE_UP_ANGLE)
            elif m == "down":
                set_intake(INTAKE_DOWN_ANGLE)
            else:
                print(f"Unknown intake command: {repr(m)}")
                return
            print(f"intake {m}")

        elif t == TOPIC_HATCH:
            if m == "open":
                set_servo(hatch_servo, HATCH_OPEN_ANGLE)
            elif m == "close":
                set_servo(hatch_servo, HATCH_CLOSED_ANGLE)
            else:
                print(f"Unknown hatch command: {repr(m)}")
                return
            print(f"hatch {m}")
    except Exception as e:
        print(f"Bad message on {t}: {repr(m)} ({e})")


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
# Description: Connect to the MQTT broker and subscribe to the controller's topics.
def mqtt_connect(broker, port):
    try:
        client = MQTTClient(client_id=CLIENT_ID, server=broker, port=port, keepalive=30)
        client.set_callback(sub_cb)
        client.connect()
        for t in TOPICS:
            client.subscribe(t)
        print("MQTT Connected successfully!")
        return client
    except Exception as e:
        print(f"MQTT Connection failed: {e}")
        return None


#MAIN LOOP:
#
# Each pass handles any waiting messages, then checks the safety timeout:
# if the controller goes quiet (out of range, crashed, dead battery), the
# motors stop on their own.

stop()
set_intake(INTAKE_UP_ANGLE)        # starting positions
set_servo(hatch_servo, HATCH_CLOSED_ANGLE)

def main():
    global last_drive_ms
    while True:
        if not connect_wifi():
            time.sleep_ms(2000)
            continue
        client = mqtt_connect(BROKER_IP, BROKER_PORT)
        if client is None:
            time.sleep_ms(2000)
            continue

        last_ping = time.ticks_ms()
        last_drive_ms = time.ticks_ms()
        try:
            while True:
                client.check_msg()                      # runs sub_cb for each message
                now = time.ticks_ms()

                if motors_moving and time.ticks_diff(now, last_drive_ms) > DRIVE_TIMEOUT_MS:
                    stop()
                    print("No drive command from the controller - stopped")

                if time.ticks_diff(now, last_ping) >= PING_EVERY_MS:
                    client.ping()
                    last_ping = now

                time.sleep_ms(LOOP_MS)
        except Exception as e:
            stop()                                      # fail safe: stop the motors
            print(f"Connection lost: {e} - reconnecting")
            try:
                client.disconnect()
            except Exception:
                pass
            time.sleep_ms(1000)


main()