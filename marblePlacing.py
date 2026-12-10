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

# MQTT settings
MQTT_BROKER = secrets.mqtt_url
# BROKER = "192.168.1.135"
BROKER = "10.5.9.210"
MQTT_PORT = secrets.port
CLIENT_ID = "autoBot"
TOPICS_PUB = ["group3/image", "camera/auto/turn", "camera/auto/drive"]# camera/auto/turn angle degrees
TOPIC_SUB = ["group3/image", "camera/auto/turn", "camera/auto/drive", "milans/command"]
PING_EVERY = 10  # seconds; detects a silently dead connection


marbleIndex = 0
slotState = [1] * 16
fullSlotStateTotal = 16
marbleStops = [0.53 + (i * (2.36 - 0.53)) / (16 - 1) for i in range(16)]
wheelID = ["empty"] * 16
dropZone = []

#---------------------------------------------------------------------------------

# COLOR SENSNG

sensor = veml6040.VEML6040(i2c)
sensor.trigger_measurement()

def k_nearest_neighbor(x,y,z, data, k = 5):
    distances = []
    for index, d in enumerate(data):
        dist = math.sqrt((x-d[0])**2+(y-d[1])**2+(z-d[2])**2)
        distances.append([dist,d[3]])
    
    distances.sort()
    distances = distances[:k] #get k distances
    classes = []
    for dist in distances:
        classes.append(dist[1])
#     print("k classes", classes)
    most_number_of_closest_classes = max(set(classes), key = classes.count)
    print("max classes ", most_number_of_closest_classes)
    
    return most_number_of_closest_classes

def sensing():       
    while True:
        red, green, blue, white = sensor.read_rgbw()
        
        what_class = k_nearest_neighbor(red, green, blue,  finalProjcolorindex.data, 10)
        print(what_class)
        if what_class == "red":
            return "red"
            time.sleep(1)
        elif what_class == "green": 
            return "green"
            time.sleep(1)
        elif what_class == "blue":
            return "blue"
            time.sleep(1)
        elif what_class == "black":
            return "black"
        else:
            return "inconclusive"
            time.sleep(1)
        time.sleep(0.1)
#---------------------------------------------------------------------------------
# WIFI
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

#---------------------------------------------------------------------------------

# MQTT SUBSCRIPTION AND GRID INPUT
colors_2d = []  # Shared variable your main loop can read
# get message and decode the MQTT published message to grid of strings
# def sub_cb(topic, msg):
#     # msg is received as bytes: b'[["blue", "yellow", "yellow"], ...]'
#     global colors_2d
#     colors_2d = json.loads(msg.decode('utf-8'))
#     print("First color:", colors_2d[0][0])
# latest_command = none
def sub_cb(topic, msg):
    global colors_2d, command, message, dropZone

    # Decode both topic and msg from bytes to strings
    topic_str = topic.decode("utf-8")
    msg_str = msg.decode("utf-8")

    if topic_str == "group3/image":
        colors_2d = json.loads(msg_str)
        print("First color:", colors_2d[0][0])

    elif topic_str == "camera/auto/turn":
        message = msg_str
        command = "turn"
        print("Received command:", command)
    elif topic_str == "camera/auto/drive":
        message = msg_str
        command = "drive"
        print("Received command:", command)
    elif topic_str == "milans/command":
        dropZone = json.loads(msg_str)
        print(dropZone)
        
    else:
        print(f"Unhandled topic {topic_str}: {msg_str}")

def mqtt_connect():
    try:
        client = MQTTClient(
            client_id=CLIENT_ID,
            server=BROKER,
#             server=MQTT_BROKER,
            port=MQTT_PORT,
            ssl_params={'server_hostname': MQTT_BROKER}  # Important for certificate validation
        )
        client.set_callback(sub_cb)
        client.connect()
#         client.subscribe(TOPIC_SUB) # change this to the topic you want to subscribe
        for topic in TOPIC_SUB:
            client.subscribe(topic.encode("utf-8"))
#         client.subscribe(TOPIC_SUB.encode("utf-8"))
        

        
        print("MQTT Connected successfully!")
        return client
    except OSError as e:
        print(f"MQTT Connection failed: {e}")
        return None
    except Exception as e:
        print(f"Unexpected error: {e}")
        return None
#  ---------------------------------------------------------------------------
def identifyWheel():
    global wheelID
    for i in range(16):
        wheelID[i] = sensing()
        time.sleep(1)
        servoCircle.duty_u16(int(marbleStops[i]*65535/20))
        time.sleep(1)
def countList(colors):
    blackID, greenID, blueID, redID = 0, 0, 0, 0
    black, green, blue, red = 0, 0, 0, 0
    global wheelID
    for row in range(len(colors)):
        for col in range(len(colors)):
            print(colors[row][col])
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
    print(black, blackID, green, greenID, blue, blueID)
    if (black <= blackID) and (green <= greenID) and (blue <= blueID) and(red <= redID):
        return True
    else:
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
def sortMarbles(color, col):
    global wheelID
    for i in range(16):
#         if slotState[i] == 1:
        if wheelID[i] == color:
        #     move to drop off marble
            if (i + 3 + col) > 15:
                servoCircle.duty_u16(int(marbleStops[i]*65535/20))
            else:
                servoCircle.duty_u16(int(marbleStops[i + 3 + col]*65535/20))
        #            open arm
            servoToOpen = servo1
            if col == 1:
                servoToOpen = servo2
            elif col == 2:
                servoToOpen = servo3
                
            time.sleep(1)
            servoToOpen.duty_u16(int(2.5*65535/20))
            time.sleep(1)
            servoToOpen.duty_u16(int(2.3*65535/20))
            time.sleep(1)
            servoToOpen.duty_u16(int(2.5*65535/20))
#                 slotState[i] = 0

            wheelID[i] = "empty"
#                 fullSlotStateTotal = fullSlotStateTotal - 1


    
# Servo Setup

def servoSetup():
    print("Set angle 1")
    servo1.duty_u16(int(2.5*65535/20))
    time.sleep(.5)
    servo2.duty_u16(int(2.5*65535/20))
    time.sleep(.5)
    servo3.duty_u16(int(2.5*65535/20))
    time.sleep(.5)

    servoCircle.duty_u16(int((marbleStops[0] + .3)*65535/20))
    servoGate.duty_u16(int(0.5*65535/20))
    time.sleep(1)

def move():
    client.check_msg()
    time.sleep(1) 
    if command == "drive":
        FinalProjDrive.forward(message)
    elif command == "turn":
        FinalProjDrive.hard_right()


if connect_wifi():
    client = mqtt_connect()
    if client:
#         receive the marbles

        while True:
            try:
                client.check_msg()
                time.sleep(1)
            except Exception as e:
                print(f"Checking message failed: {e}")
        while len(colors_2d) < 2:
            try:
                client.check_msg()
                time.sleep(1)
            except Exception as e:
                print(f"Checking message failed: {e}")
        print("identifying wheel")
        identifyWheel()
        wheelID = ["blue", "yellow", "yellow", "blue", "black", "black", "blue", "yellow", "yellow", "blue", "black", "black", "blue", "yellow", "yellow", "blue", "black", "black", "blue", "yellow", "yellow"]
       # go to a drop marble
#        wait for Milan to send marble zone locations 
        while dropZone == []:
            client.check_msg()
            time.sleep(1)
#         while no ack from Ryan
        move()
        sortMarbles(dropZone["A"])
#         # go to b drop
#         #         while no ack from Ryan
        move()
        sortMarbles(dropZone["B"])
        # go to c drop
#         while no ack from Ryan
        move()
        sortMarbles(dropZone["C"])
        
        
        # paint image
        if countList(colors_2d) == True:
            for row in range(len(colors_2d)):
                for col in range(len(colors_2d)):
    #                 print(colors_2d[row][col])
                    sortMarbles(colors_2d[row][col], col)
        else:
#             dump colors and start again
            print("dumping colors")
#             dumpColors()
#             get driving commands
#     while True:
#         tell camera done with da image
       
#         
# 


        
            



