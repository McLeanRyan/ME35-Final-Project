import network, json, neopixel
import time
from umqtt.simple import MQTTClient
import ssl
import secrets
from machine import Pin, PWM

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
# BROKER = "10.5.9.210"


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


# def sub_cb(topic, msg):
#     print(f"Received message on topic '{topic.decode()}' : '{msg.decode()}'")


colors_2d = []  # Shared variable your main loop can read

def sub_cb(topic, msg):
    global colors_2d
    print("Message arrived!")
    colors_2d = json.loads(msg.decode('utf-8'))
    print("First color:", colors_2d[0][0])
    
def mqtt_connect():
    try:
        client = MQTTClient(
            client_id=CLIENT_ID,
            server=BROKER,
#             server=MQTT_BROKER,
# 
            port=MQTT_PORT,
            #user=MQTT_USERNAME,
            #password=MQTT_PASSWORD,
            #ssl=True,  # Enable SSL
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
def sub_cb(topic, msg):
    # msg is received as bytes: b'[["blue", "yellow", "yellow"], ...]'
    global colors_2d
    colors_2d = json.loads(msg.decode('utf-8'))
    print("First color:", colors_2d[0][0])

def sortMarbles(color_grid):
    for row in range(len(color_grid)):
        for col in range(len(color_grid)):
            print(color_grid[row] [col])
#             if seenColor = color_grid[row, col]
#     check color with color sensor
#     if color is correct
#         drop it
#         
#     else
#         rotate and check next color
#     once all colors are put down drive away
#     if never find color communicate with rc



if connect_wifi():
    client = mqtt_connect()
    if client:
        while len(colors_2d) < 2:
            try:
                client.check_msg()
                time.sleep(1)
            except Exception as e:
                print(f"Checking message failed: {e}")
        sortMarbles(colors_2d)

    
            

