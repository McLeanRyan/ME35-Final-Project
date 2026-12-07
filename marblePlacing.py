import network, json, neopixel
import time
from umqtt.simple import MQTTClient
import ssl
import secrets, colorIndex
from machine import Pin, PWM,  SoftI2C, ADC
from time import ticks_diff, ticks_ms
import veml6040
import math
# color sensing pins config
i2c = SoftI2C(scl = Pin(22), sda = Pin(21))
print(i2c.scan())
DEBOUNCE_MS = 200
#importing color sensor library


# Wi-Fi credentials
SSID = secrets.SSID
PASSWORD = secrets.PWD

# MQTT settings
MQTT_BROKER = secrets.mqtt_url
# BROKER = "192.168.1.135"
BROKER = "10.5.9.210"
MQTT_PORT = secrets.port
CLIENT_ID = "autoBot"
TOPICS_PUB = "group3/image"
TOPIC_SUB = "group3/image"
PING_EVERY = 10  # seconds; detects a silently dead connection


marbleIndex = 0
# global marbleIndex
slotState = [1] * 16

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
        
        what_class = k_nearest_neighbor(red, green, blue,  colorIndex.data, 5)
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
def sub_cb(topic, msg):
    # msg is received as bytes: b'[["blue", "yellow", "yellow"], ...]'
    global colors_2d
    colors_2d = json.loads(msg.decode('utf-8'))
    print("First color:", colors_2d[0][0])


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
        client.subscribe(TOPIC_SUB.encode("utf-8"))
        

        
        print("MQTT Connected successfully!")
        return client
    except OSError as e:
        print(f"MQTT Connection failed: {e}")
        return None
    except Exception as e:
        print(f"Unexpected error: {e}")
        return None
# check if the marble matches the needed color for the image 
def sortMarbles(color):
    global slotState
    global marbleIndex
#             if there is a marble in the slot and something to look at
    if slotState[marbleIndex] == 1:
#         correct marble image match - drop marble
        if sensing() == color:
            print("match")
            print("marble slots: ", slotState)
#                 move servo such that it drops in the correct way
#                     slot now empty and shouldnt be checked again
            slotState[marbleIndex] = 0
#                     moving to next marble
            marbleIndex = marbleIndex + 1
#       wrong marble but we havent looked at all marbles 
        elif marbleIndex < 16:
#                     rotate
            print("no match")
            print(slotState)
            marbleIndex = marbleIndex + 1
#             sortMarbles(color)
#        looked at all the marbe options and none work
        else:
            print("hi")
#             break
#             get new marbles we are out 


#---------------------------------------------------------------------------------

if connect_wifi():
    client = mqtt_connect()
    if client:
        while len(colors_2d) < 2:
            try:
                client.check_msg()
                time.sleep(1)
            except Exception as e:
                print(f"Checking message failed: {e}")
        for row in range(len(colors_2d)):
            for col in range(len(colors_2d)):
                print(colors_2d[row][col])
                sortMarbles(colors_2d[row][col])


    
            

