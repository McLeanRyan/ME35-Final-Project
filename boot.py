import network, json, neopixel
import time
from umqtt.simple import MQTTClient
import ssl
import secrets, finalProjcolorindex, FinalProjDrive
from knn_color_classifier import ColorClassifier
from machine import Pin, PWM,  SoftI2C, ADC
from time import ticks_diff, ticks_ms
import veml6040
import math
# color sensing pins config
i2c = SoftI2C(scl = Pin(22), sda = Pin(21))
print(i2c.scan())
DEBOUNCE_MS = 200
#importing color sensor library


# servos
servo1 = PWM(Pin(4), freq=50, duty_u16=0)
servo2 = PWM(Pin(5), freq=50, duty_u16=0)
servo3 = PWM(Pin(18), freq=50, duty_u16=0)
servoCircle = PWM(Pin(19), freq=50, duty_u16=0)
servoGate = PWM(Pin(23), freq=50, duty_u16=0)



# Wi-Fi credentials
SSID = secrets.SSID
PASSWORD = secrets.PWD

# # MQTT settings

MQTT_PORT = secrets.port
CLIENT_ID = "autoBot"
# CAMERA_BROKER = "10.5.9.210"     # Ryan: image, turn, drive, drop, complete
CAMERA_BROKER = "10.5.15.204"     # Ryan: image, turn, drive, drop, complete
MILAN_BROKER  = "10.5.9.210"      # Milan: zone specs

CAMERA_TOPICS = ["camera/auto/image", "camera/auto/turn",
                 "camera/auto/drive", "camera/auto/drop", "openmv/test", "camera/auto/complete"]
MILAN_TOPICS  = ["milan/command"]
PING_EVERY = 10  # seconds; detects a silently dead connection


marbleIndex = 0
slotState = [1] * 16
fullSlotStateTotal = 16
marbleStops = [0.53 + (i * (2.36 - 0.53)) / (16 - 1) for i in range(16)]
wheelID = ["empty"] * 16
dropZone = []
command = 10
message = "0, 0"
dropAck = False
newMove = False
messagePub = b"1"
camColors = []
#------------------------------------------------------------------------------------------------
# COLOR SENSNG
#-------------------------------------------------------------------------------------------------

SETTLE_MS = 50


def read_cam_sample(clients, timeout_s=3):
    start = camSeq
    if not wait_for(clients, lambda: camSeq != start, "camera sample", timeout_s):
        return None
    return camColors

def vote_slot(clients, samples=9, min_valid=5):
    votes, valid = {}, 0
    for _ in range(samples):
        seen = read_cam_sample(clients)
        if seen is None:
            continue
        seen = set(str(c).lower() for c in seen)
        if len(seen) == 0:
            c = "empty"
        elif len(seen) == 1:
            c = list(seen)[0]
        else:
            continue                  # "blue AND black" = ambiguous, no vote
        votes[c] = votes.get(c, 0) + 1
        valid += 1
    if valid < min_valid:
        return "inconclusive", votes
    best = max(votes, key=votes.get)
    if votes[best] * 2 > valid:       # strict majority of valid samples
        return best, votes
    return "inconclusive", votes
#-------------------------------------------------------------------------------------------------
# WIFI
#-------------------------------------------------------------------------------------------------
def connect_wifi():
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    if not wlan.isconnected():
        print("Connecting to WiFi...")
        wlan.connect(SSID, PASSWORD)
        timeout = 10
        while not wlan.isconnected() and timeout > 0:
            time.sleep(1)
            timeout -= 1
        
    if wlan.isconnected():
        print("WiFi Connected! IP:", wlan.ifconfig()[0])
        return True
    else:
        print("WiFi connection failed!")
        return False

#------------------------------------------------------------------------------------------------------
# MQTT SUBSCRIPTION AND GRID INPUT
#----------------------------------------------------------------------------------------------------

colors_2d = []  # Shared variable your main loop can read
moveQueue = []
camSeq = 0         
def sub_cb(topic, msg):
    global colors_2d, dropZone, dropAck, camColors, camSeq
    print("RAW:", topic, msg)
    topic_str = topic.decode("utf-8")
    msg_str = msg.decode("utf-8")

    if topic_str == "camera/auto/image":
        colors_2d = json.loads(msg_str)
    elif topic_str == "camera/auto/turn":
        moveQueue.append(("turn", msg_str))
    elif topic_str == "camera/auto/drive":
        moveQueue.append(("drive", msg_str))
    elif topic_str == "camera/auto/drop":
        dropAck = (msg_str.strip() == "1")
    elif topic_str == "openmv/test":
        camColors = json.loads(msg.decode('utf-8'))
#         camColors = json.loads(msg_str)
        camSeq += 1
    elif topic_str == "milan/command":
        dropZone = json.loads(msg_str)
    else:
        print(f"Unhandled topic {topic_str}: {msg_str}")

    if len(moveQueue) > 10:        # don't let a backlog grow forever
        moveQueue.pop(0)

# def mqtt_connect():
#     try:
#         client = MQTTClient(
#             client_id=CLIENT_ID,
#             server=BROKER,
# #             server=MQTT_BROKER,
#             port=MQTT_PORT,
#             ssl_params={'server_hostname': MQTT_BROKER}  # Important for certificate validation
#         )
#         client.set_callback(sub_cb)
#         client.connect()
# #         client.subscribe(TOPIC_SUB) # change this to the topic you want to subscribe
#         for topic in TOPIC_SUB:
#             client.subscribe(topic.encode("utf-8"))
# #         client.subscribe(TOPIC_SUB.encode("utf-8"))
#         print("MQTT Connected successfully!")
#         return client
#     except OSError as e:
#         print(f"MQTT Connection failed: {e}")
#         return None
#     except Exception as e:
#         print(f"Unexpected error: {e}")
#         return None
def mqtt_connect(client_id, broker, topics, port=None):
    try:
        client = MQTTClient(
            client_id=client_id,
            server=broker,
            port=MQTT_PORT,
        )
        client.set_callback(sub_cb)
        client.connect()
        for t in topics:
            client.subscribe(t.encode("utf-8"))
        print("MQTT connected to", broker)
        return client
    except Exception as e:
        print("MQTT connection to", broker, "failed:", repr(e))
        return None
    
def wait_for(clients, condition, label="", timeout_s=None, on_tick=None):
    start = ticks_ms()
    last = start
    while not condition():
        for c in clients:
            try:
                c.check_msg()
            except Exception as e:
                print("check_msg error:", repr(e))
        if on_tick:
            on_tick()
        time.sleep_ms(10)
        now = ticks_ms()
        if ticks_diff(now, last) > 2000:
            print("waiting for", label)
            last = now
        if timeout_s and ticks_diff(now, start) > timeout_s * 1000:
            print("timeout waiting for", label)
            return False
    return True
def execute_move(kind, value):
    parts = value.strip("()[] ").split(",")
    if kind == "drive":
        FinalProjDrive.drive(int(float(parts[0])), int(float(parts[1])))
    elif kind == "turn":
        print("turn", float(parts[0]))   # call your turn function here

def service_motion():
    if moveQueue:
        kind, value = moveQueue.pop(0)
        try:
            execute_move(kind, value)
        except Exception as e:
            print("move failed:", repr(value), repr(e))
#-------------------------------------------------------------------------------------------------
# Marble helper functions
#-------------------------------------------------------------------------------------------------

def identifyWheel(clients, samples=6):
    global wheelID
    for i in range(16):
        servoCircle.duty_u16(int(marbleStops[i] * 65535 / 20))
        time.sleep_ms(2000)

        votes = {}
        for _ in range(samples):
            seq = camSeq
            if not wait_for(clients, lambda: camSeq != seq, "camera sample", 3):
                continue                          # no new message, skip this sample
            seen = [str(c).lower() for c in camColors]
            if not seen:
                seen = ["empty"]                  # empty list = no marble
            for c in set(seen):                   # one vote per color per message
                votes[c] = votes.get(c, 0) + 1

        if not votes:
            wheelID[i] = "inconclusive"
        else:
            ranked = sorted(votes.items(), key=lambda kv: kv[1], reverse=True)
            if len(ranked) > 1 and ranked[0][1] == ranked[1][1]:
                wheelID[i] = "inconclusive"       # tie, don't guess
            else:
                wheelID[i] = ranked[0][0]
        print("slot", i, "->", wheelID[i], votes)



def countList(colors):
    blackID, greenID, blueID, redID = 0, 0, 0, 0
    black, green, blue, red = 0, 0, 0, 0
    global wheelID
    for row in range(len(colors)):
        for col in range(len(colors)):
#             print(colors[row][col])
            if colors[row][col] == 'black':
                black = black + 1
            elif colors[row][col] == 'green':
                green = green + 1
            elif colors[row][col] == 'blue':
                blue = blue + 1
            elif colors[row][col] == 'red':
                red = red + 1
            
    for j in range(16):
        if wheelID[j] == 'black':
            blackID = blackID + 1
        elif wheelID[j] == 'green':
            greenID = greenID + 1
        elif wheelID[j] == 'blue':
            blueID = blueID + 1
        elif wheelID[j] == 'red':
            redID = redID + 1
#     print(black, blackID, green, greenID, blue, blueID)
    if (black <= blackID) and (green <= greenID) and (blue <= blueID) and(red <= redID):
        print("true")
        return True
    else:
        print("false")
        return False
def dumpColors():
    servo1.duty_u16(int(1.88*65535/20))
    time.sleep(.5)
    servo2.duty_u16(int(2.2*65535/20))
    time.sleep(.5)
    servo3.duty_u16(int(2.23*65535/20))
    time.sleep(.5)
    for i in range(15, -1, -1):
        servoCircle.duty_u16(int(marbleStops[i]*65535/20))
        time.sleep(1)
    
def increaseIndex():
    global marbleIndex
    if marbleIndex < 15:
        marbleIndex = marbleIndex + 1
    else:
        marbleIndex = 0
 

# #---------------------------------------------------------------------------------
CHUTE_OFFSET = 3
OPEN   = (2.3, 2.2, 2.23)     # per-servo open duty (ms), adjust
CLOSED = (2.5, 2.5, 2.5)

def goto(stop_index):
    servoCircle.duty_u16(int(marbleStops[stop_index] * 65535 / 20))

def sortMarbles(color, chute, limit=None):
    servo = (servo1, servo2, servo3)[chute % 3]
    k = chute % 3
    dropped = 0
    for i in range(16):
        if wheelID[i] != color:
            continue
        target = i + CHUTE_OFFSET + k
        if target > 15:
            target = i - CHUTE_OFFSET + k     # or % 16 if the wheel is continuous 360
            if target < 0:
                print("slot", i, "can't reach chute", k)
                continue
        goto(target)
        time.sleep(1)
        servo.duty_u16(int(OPEN[k] * 65535 / 20))
        time.sleep(1)
        servo.duty_u16(int(CLOSED[k] * 65535 / 20))
        time.sleep(0.5)
        wheelID[i] = "empty"
        dropped += 1
        if limit and dropped >= limit:
            break
    print("sortMarbles", color, "chute", k, "dropped", dropped)
    return dropped

# -------------------------------------------------------------------------------------------------------------
# servos, Motors, and movement
# -------------------------------------------------------------------------------------------------------------
    
# Servo Setup
def servoSetup():
    print("Set angle 1")
#     servo1.duty_u16(int(2.5*65535/20))
#     time.sleep(1)
#     servo2.duty_u16(int(2.5*65535/20))
#     time.sleep(1)
#     servo3.duty_u16(int(2.23*65535/20))
#     time.sleep(1)

    servoCircle.duty_u16(int((marbleStops[0])*65535/20))
    time.sleep(1)
    servoGate.duty_u16(int(0.5*65535/20))
    time.sleep(1)


def run_zone(camClient, clients, zone, col):
    global dropAck
    dropAck = False
#     ok = wait_for(clients, lambda: dropAck,
#                   label=f"drop ack {zone}",
#                   on_tick=service_motion,
#                   timeout_s=120)
    FinalProjDrive.drive(0, 0)
    moveQueue.clear()
#     if not ok:
#         return False
    camClient.publish("camera/auto/complete", b"1")
    return True


def main():
    #camClient.publish("camera/auto/complete", b"connected")
    global colors_2d
    servo1.duty_u16(int(2.5*65535/20))
    time.sleep(1)
    servo2.duty_u16(int(2.5*65535/20))
    time.sleep(1)
    servo3.duty_u16(int(2.23*65535/20))
    time.sleep(1)
    global wheelID, camColors
#     servoSetup()
    if not connect_wifi():
        return
    #camClient.publish("camera/auto/complete", b"connected to widi")
    camClient = mqtt_connect(b"autoBot-cam",   CAMERA_BROKER, CAMERA_TOPICS)
    milanClient = mqtt_connect(b"autoBot-milan", MILAN_BROKER,  MILAN_TOPICS)
    if not (camClient and milanClient):
        print("need both brokers, aborting")
        return
    clients = [camClient, milanClient]
    camClient.publish("camera/auto/complete", b"waiting for image")
    wait_for(clients, lambda: len(colors_2d) >= 2, "image")
    camClient.publish("camera/auto/complete", b"have image")
#     identifyWheel(clients)
    wheelID =  ["red", "blue", "green", "green", "green", "red", "blue", "black", "green", "red", "blue", "black", "green", "red", "blue", "black", "green", "green"]
    while not countList(colors_2d):
        print("bad")
        dumpColors()
        time.sleep(5)
        identifyWheel(clients)
        
    
    camClient.publish("camera/auto/complete", b"waiting for dropzone")
    wait_for(clients, lambda: dropZone != [], "dropZone")
    camClient.publish("camera/auto/complete", b"have dropzone")
    for col, zone in enumerate(["A", "B", "C"]):
        print("going to zone", zone)
        run_zone(camClient, clients, zone, col)
#         if not run_zone(camClient, clients, zone, col):
#             print("aborting at zone", zone)
#             return
      
    camClient.publish("camera/auto/complete", b"about to sort")
    if countList(colors_2d):
        for r, row in enumerate(colors_2d):
            for c, cell in enumerate(row):
                sortMarbles(cell, c, limit=1)
    else:
        print("dumping colors")
#         dumpColors()
    camClient.publish("camera/auto/complete", b"done")

if __name__ == "__main__":
    main()
            
              
              
            






