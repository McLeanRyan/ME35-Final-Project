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
# MILAN_BROKER  = "10.5.14.187"      # Milan: zone specs
MILAN_BROKER = "10.5.9.210"
LOAD_BROKER  = "10.5.9.210"  

CAMERA_TOPICS = ["camera/auto/image", "camera/auto/turn",
                 "camera/auto/drive", "camera/auto/drop", "openmv/test", "camera/auto/complete"]
MILAN_TOPICS  = ["goal"]

LOAD_TOPICS = "loaded"
PING_EVERY = 10  # seconds; detects a silently dead connection

# Drop zones, in the order the robot visits them. Zone index i = grid column i.
ZONES = ["A", "B", "C"]
DROP_ACK_TIMEOUT_S = 120   # max time to reach one zone before aborting

# Bench testing without the camera: set True to skip the wheel scan and use TEST_WHEEL.
USE_TEST_WHEEL = False
TEST_WHEEL = ["red", "blue", "green", "green", "green", "red", "blue", "black",
              "green", "red", "blue", "black", "green", "red", "blue", "black"]   # 16 slots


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
isLoaded = False
t = 0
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
    global colors_2d, dropZone, dropAck, camColors, camSeq, isLoaded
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
        # Only ever SET the ack here; run_zone() clears it at the right moments,
        # so a stray "0" can't cancel an ack that's already arrived.
        if msg_str.strip() == "1":
            dropAck = True
    elif topic_str == "openmv/test":
        camColors = json.loads(msg_str)
        camSeq += 1
    elif topic_str == "goal":
        dropZone = json.loads(msg_str)
    elif topic_str == LOAD_TOPIC:
        if m.strip().lower() in ("1", "true", "go", "loaded"):
            isLoaded = True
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

def drain(clients, ms=300):
    # Process whatever piled up on the sockets (e.g. repeated drop "1"s sent while
    # the servos were busy) so it can't leak into the next zone.
    start = ticks_ms()
    while ticks_diff(ticks_ms(), start) < ms:
        for c in clients:
            try:
                c.check_msg()
            except Exception as e:
                print("check_msg error:", repr(e))
        time.sleep_ms(10)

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

# def identifyWheel(clients, samples=6):
#     global wheelID
#     for i in range(16):
#         servoCircle.duty_u16(int(marbleStops[i] * 65535 / 20))
#         time.sleep_ms(2000)
# 
#         votes = {}
#         for _ in range(samples):
#             seq = camSeq
#             if not wait_for(clients, lambda: camSeq != seq, "camera sample", 3):
#                 continue                          # no new message, skip this sample
#             seen = [str(c).lower() for c in camColors]
#             if not seen:
#                 seen = ["empty"]                  # empty list = no marble
#             for c in set(seen):                   # one vote per color per message
#                 votes[c] = votes.get(c, 0) + 1
# 
#         if not votes:
#             wheelID[i] = "inconclusive"
#         else:
#             ranked = sorted(votes.items(), key=lambda kv: kv[1], reverse=True)
#             if len(ranked) > 1 and ranked[0][1] == ranked[1][1]:
#                 wheelID[i] = "inconclusive"       # tie, don't guess
#             else:
#                 wheelID[i] = ranked[0][0]
#         print("slot", i, "->", wheelID[i], votes)
# 
def resolve_colors(seen):
    """Turn one camera message (list of color names) into the color(s) it votes for."""
    s = set(seen)
    if not s:
        return ["empty"]
    if {"green", "blue", "black"} <= s:       # green + blue + black -> black
        return ["black"]
    if "blue" in s and ("green" in s or "black" in s):
        return ["blue"]                       # green + blue, or black + blue -> blue
    return list(s)                            # anything else: one vote per color seen


def identifyWheel(clients, samples=2):
    global wheelID
    for i in range(16):
        servoCircle.duty_u16(ms_to_duty(marbleStops[i]))
        time.sleep_ms(2000)
        drain(clients, 300)                   # discard messages sent while the wheel moved

        votes = {}
        for _ in range(samples):
            seq = camSeq
            if not wait_for(clients, lambda: camSeq != seq, "camera sample", 3):
                continue                      # no new message, skip this sample
            seen = [str(c).lower() for c in camColors]
            for c in resolve_colors(seen):
                votes[c] = votes.get(c, 0) + 1

        if not votes:
            wheelID[i] = "inconclusive"
        else:
            ranked = sorted(votes.items(), key=lambda kv: kv[1], reverse=True)
            if len(ranked) > 1 and ranked[0][1] == ranked[1][1]:
                wheelID[i] = "inconclusive"   # tie, don't guess
            else:
                wheelID[i] = ranked[0][0]
        print("slot", i, "->", wheelID[i], votes)

def countList(colors):
    blackID, greenID, blueID, redID = 0, 0, 0, 0
    black, green, blue, red = 0, 0, 0, 0
    global wheelID
    for row in range(len(colors)):
        for col in range(len(colors[row])):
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
OPEN   = (1.88, 1.9, 2.0)     # per-servo open duty (ms), adjust
CLOSED = (2.4, 2.4, 2.4)



def closeGates():
    for s, ms in zip((servo1, servo2, servo3), CLOSED):
        s.duty_u16(int(ms * 65535 / 20))
        time.sleep(1)

# def sortMarbles(color, chute, limit=None):
#     servo = (servo1, servo2, servo3)[chute % 3]
#     k = chute % 3
#     dropped = 0
#     for i in range(16):
#         if wheelID[i] != color:
#             continue
#         target = i + CHUTE_OFFSET + k
#         if target > 15:
#             # The wheel can't rotate far enough to put this slot over chute k.
#             # Skip it and try the next slot holding the same color.
#             print("slot", i, "can't reach chute", k)
#             continue
#         goto(target)
#         time.sleep(1)
#         servo.duty_u16(int(OPEN[k] * 65535 / 20))
#         time.sleep(1)
#         servo.duty_u16(int(CLOSED[k] * 65535 / 20))
#         time.sleep(0.5)
#         wheelID[i] = "empty"
#         dropped += 1
#         if limit and dropped >= limit:
#             break
#     print("sortMarbles", color, "chute", k, "dropped", dropped)
#     return dropped
SERVO_MIN_MS = 0.53
SERVO_MAX_MS = 2.45      # hard limits for the wheel; nothing is ever sent outside this
CHUTE_OFFSET = 3
LAST_STOP = 15

def ms_to_duty(ms):
    ms = max(SERVO_MIN_MS, min(SERVO_MAX_MS, ms))      # clamp every command
    return int(ms * 65535 / 20)

def goto(stop_index):
    """Move the wheel to a stop. Returns False (and does not move) if out of range."""
    if stop_index < 0 or stop_index > LAST_STOP:
        print("stop", stop_index, "out of range, not moving")
        return False
    servoCircle.duty_u16(ms_to_duty(marbleStops[stop_index]))
    
    return True

def can_reach(slot, k):
    return 0 <= slot + CHUTE_OFFSET + k <= LAST_STOP

def sortMarbles(color, chute, limit=None):
    k = chute % 3
    servo = (servo1, servo2, servo3)[k]
    color = str(color).lower()
    dropped = 0
    stranded = []

    for i in range(16):
        if wheelID[i] != color:
            continue
        if not can_reach(i, k):
            stranded.append(i)
            continue
        if limit and dropped >= limit:
            break
        if wheelID[i] == color:
            print(wheelID[i], color)


        
        goto(i + CHUTE_OFFSET + k)
#         servoCircle
        time.sleep(1)                                   # let the wheel settle
        servo.duty_u16(ms_to_duty(OPEN[k]))
# #         wiggle so it falls
#         time.sleep(.5)
#         servoCircle.duty_u16(ms_to_duty(marbleStops[i + CHUTE_OFFSET + k] + .1))
#         time.sleep(.5)
        servoCircle.duty_u16(ms_to_duty(marbleStops[i + CHUTE_OFFSET + k] - .01))
        time.sleep(1)
#         servoCircle.duty_u16(ms_to_duty(marbleStops[i + CHUTE_OFFSET + k] + .1))
#         time.sleep(.5)
#         servoCircle.duty_u16(ms_to_duty(marbleStops[i + CHUTE_OFFSET + k] - .1))
#         time.sleep(1)
        servoCircle.duty_u16(ms_to_duty(marbleStops[i + CHUTE_OFFSET + k]))
        time.sleep(1)
        servoCircle.duty_u16(ms_to_duty(marbleStops[i + CHUTE_OFFSET + k] + .01))
        time.sleep(1)
        servoCircle.duty_u16(ms_to_duty(marbleStops[i + CHUTE_OFFSET + k] - .01))
        time.sleep(1)
        servoCircle.duty_u16(ms_to_duty(marbleStops[i + CHUTE_OFFSET + k]))
        time.sleep(.5)
        servoCircle.duty_u16(ms_to_duty(marbleStops[i + CHUTE_OFFSET + k] + .01))
        time.sleep(.5)
        servoCircle.duty_u16(ms_to_duty(marbleStops[i + CHUTE_OFFSET + k]))
        time.sleep(.5)
        servo.duty_u16(ms_to_duty(CLOSED[k]))
        time.sleep(0.5)
        wheelID[i] = "empty"
        dropped += 1

    if stranded:
        print("sortMarbles", color, "chute", k, "can't reach slots", stranded)
    print("sortMarbles", color, "chute", k, "dropped", dropped)
    return dropped

def drops_for_zone(col):
    # (color, chute) pairs to drop at zone index `col`.
    # Assumes zone A/B/C = grid column 0/1/2, and grid row r is dropped through chute r.
    # Change this one function if your layout is different.
    return [(row[col], r) for r, row in enumerate(colors_2d) if col < len(row)]

# -------------------------------------------------------------------------------------------------------------
# servos, Motors, and movement
# -------------------------------------------------------------------------------------------------------------

# Servo Setup
def servoSetup():
    print("Set angle 1")
    servo1.duty_u16(int(2.5*65535/20))
    time.sleep(1)
    servo2.duty_u16(int(2.5*65535/20))
    time.sleep(1)
    servo3.duty_u16(int(2.23*65535/20))
    time.sleep(1)

    servoCircle.duty_u16(int((marbleStops[0])*65535/20))
    time.sleep(1)
    servoGate.duty_u16(int(0.5*65535/20))
    time.sleep(1)
    
    FinalProjDrive.drive(0, 0)


def run_zone(clients, zone, col):
    global dropAck
    # 1. Start clean: no stale ack, no moves left over from the previous zone.
    dropAck = False
    moveQueue.clear()
#     camClient.publish("camera/auto/complete", ("ready " + zone).encode())

    # 2. Follow drive/turn commands until the camera acks that we're at this zone.
    ok = wait_for(clients, lambda: dropAck,
                  label="drop ack " + zone,
                  on_tick=service_motion,
                  timeout_s=DROP_ACK_TIMEOUT_S)
    FinalProjDrive.drive(0, 0)              # always stop before touching the gates
    moveQueue.clear()
#     if not ok:
#         camClient.publish("camera/auto/complete", ("timeout " + zone).encode())
#         return False
# 
        # 3. Drop this zone's color (from Milan's command)
    color = dropZone[zone]
    print("zone", zone, "-> dropping one", color, "via chute", col)
    if sortMarbles(color, col, limit=1) == 0:
        print("zone", zone, "could not drop", color)
        
    servoGate.duty_u16(int(1.2*65535/20))
    time.sleep(1)
    servoGate.duty_u16(int(.5*65535/20))
    time.sleep(1)
#     finish_step(clients)
    return True
#     color = str(dropZone[zone]).lower()
#     print("at zone", zone, "dropping", color, "via chute", col)
#     n = sortMarbles(color, col)          # no limit = every marble of that color
#     if n == 0:
#         print("zone", zone, "had nothing to drop for", color)
# 
#     # 4. Discard anything that arrived while the servos were busy, then report done.
#     drain(clients)
#     dropAck = False
#     moveQueue.clear()
#     camClient.publish("camera/auto/complete", b"1")
#     print("zone", zone, "complete")
#     return True




def draw_image(clients):
    """Stage 4: one stop per image row; chute c drops column c of that row."""
    for r, row in enumerate(colors_2d):
#         if not drive_until_ack(clients, "row " + str(r)):
#             return False
        for c, cell in enumerate(row):
            if sortMarbles(cell, c, limit=1) == 0:
                print("row", r, "col", c, "missing", cell)
        finish_step(clients)
    return True
def service_all_motion():
    while moveQueue:
        kind, value = moveQueue.pop(0)
        try:
            execute_move(kind, value)
        except Exception as e:
            print("move failed:", repr(value), repr(e))
            
def drive_until_ack(clients, label):
    """Run every drive/turn command as it arrives. The last command stays in effect
    until a new one replaces it. Stops only when Ryan sends the ack. No timeout."""
    global dropAck
    dropAck = False                       # an ack from before this step doesn't count
    print("driving until ack:", label)

    wait_for(clients, lambda: dropAck, label="ack " + label,
             on_tick=service_all_motion)  # timeout_s left out = wait forever

    service_all_motion()                  # run anything that arrived with the ack
    FinalProjDrive.drive(0, 0)            # then stop before touching the gates
    moveQueue.clear()
    return True
# def drive_until_ack(clients, label):
#     """Follow drive/turn commands until Ryan acks, then stop. Returns False on timeout."""
#     global dropAck
#     dropAck = False
#     moveQueue.clear()
#     ok = wait_for(clients, lambda: dropAck, label="ack " + label,
#                   on_tick=service_motion, timeout_s=100000)
#     FinalProjDrive.drive(0, 0)              # always stop before touching the gates
#     moveQueue.clear()
#     return ok


def finish_step(clients):
    """Discard anything that arrived during servo work, then tell Ryan this stop is done."""
    global dropAck
    drain(clients)
    dropAck = False
    moveQueue.clear()
#     camClient.publish("camera/auto/complete", b"done")
#     camClient.publish(COMPLETE_TOPIC, b"1")

def sweep_gate_forever(step_ms=0.005, delay_ms=20):
    t = 0

    """Sweep the servo slowly min -> max -> min, forever. Stop it with Ctrl+C."""
    pos = SERVO_MIN_MS
    direction = 1
    print("sweep")
    while True:
        t = t + 1
        print(t)
        if t > 50000:
            return
        servoCircle.duty_u16(ms_to_duty(pos))     # no extra * 65535/20
        time.sleep_ms(delay_ms)
        pos += direction * step_ms
        if pos >= SERVO_MAX_MS:
            pos = SERVO_MAX_MS
            direction = -1
        elif pos <= SERVO_MIN_MS:
            pos = SERVO_MIN_MS
            direction = 1
def main():
#         sortMarbles("black", 1)
#         time.sleep(1)
#         sortMarbles("blue", 1)
    #camClient.publish("camera/auto/complete", b"connected")
    global colors_2d, isLoaded
    global wheelID, camColors
    closeGates()                 # all three chutes closed (servo3 used to start open)
#     servoSetup()
    if not connect_wifi():
        return
    #camClient.publish("camera/auto/complete", b"connected to widi")
    camClient = mqtt_connect(b"autoBot-cam",   CAMERA_BROKER, CAMERA_TOPICS)
    milanClient = mqtt_connect(b"autoBot-milan", MILAN_BROKER,  MILAN_TOPICS)
    loadClient = mqtt_connect(b"autoBot-load", LOAD_BROKER, LOAD_TOPICS)
    if not (camClient and milanClient):
        print("need both brokers, aborting")
        return
    clients = [camClient, milanClient, loadClient]
    
    

#     sweep_gate_forever()
        


#     wait_for(clients, lambda: isLoaded, "load signal", on_tick=sweep_gate_forever)

    
    
    
    camClient.publish("camera/auto/complete", b"waiting for image")
    wait_for(clients, lambda: len(colors_2d) >= 2, "image")
    camClient.publish("camera/auto/complete", b"have image")
    
    
    
    
    
    identifyWheel(clients)
#     wheelID =["blue", "green", "green", "green", "red", "blue", "black", "green", "green", "green", "blue","black", "black", "red", "red", "red"]
    wheelID = ["red", "red", "black", "black", "black", "black", "red", "blue", "green", "green", "green", "green", "blue","blue", "blue", "bluee"]
    while not countList(colors_2d):
        print("bad")
        dumpColors()
        closeGates()
        sweep_gate_forever()
        time.sleep(5)
        identifyWheel(clients)


    camClient.publish("camera/auto/complete", b"waiting for dropzone")
    wait_for(clients, lambda: dropZone != [], "dropZone")
    camClient.publish("camera/auto/complete", b"have dropzone")

#     for col, zone in enumerate(ZONES):
#         print("going to zone", zone)
#         if not run_zone(camClient, clients, zone, col):
#             print("aborting at zone", zone)
#             FinalProjDrive.drive(0, 0)
#             closeGates()
#             camClient.publish("camera/auto/complete", b"aborted")
#             return

 # Stage 3: drop zones A, B, C
    for col, zone in enumerate(ZONES):
#         servoGate.duty_u16(int(1.2*65535/20))
#         time.sleep(1)
#         servoGate.duty_u16(int(.5*65535/20))
#         time.sleep(1)
        print("going to zone", zone)
        if not drive_until_ack(clients, "zones"):
            abort("aborted going home")
            continue
        servoGate.duty_u16(int(.5*65535/20))
        time.sleep(1)
        color = dropZone[zone]
        sortMarbles(color, col, limit=1)
        servoGate.duty_u16(int(1.2*65535/20))
        time.sleep(1)
        camClient.publish("camera/auto/complete", b"1")

    
#         if not run_zone(clients, zone, col):
#             abort("aborted at zone " + zone)
#             return
        
        
    if not drive_until_ack(clients, "drawing"):
        abort("aborted going home")
        return

    # Stage 4: draw the image
    print("drawing")

    servoGate.duty_u16(int(.5*65535/20))
    time.sleep(1)
#     status("drawing")
    if not draw_image(clients):
        abort("aborted while drawing")
        return
    servoGate.duty_u16(int(1.2*65535/20))
    time.sleep(3)
    closeGates()
    camClient.publish("camera/auto/complete", b"1")
    
    
#     wait_for(clients, lambda: dropZone != [], "dropZone")
    if not drive_until_ack(clients, "home"):
        return

        
#     camClient.publish(COMPLETE_TOPIC, b"done")

#     camClient.publish("camera/auto/complete", b"done")

if __name__ == "__main__":
    main()

