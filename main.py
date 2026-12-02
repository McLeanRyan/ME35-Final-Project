from machine import Pin, SoftI2C, PWM
import time
import json
import network
import struct
import secrets
from umqtt.simple import MQTTClient 


#Steering constants
k_x = 1.3
k_y = 1.3
DEAD_ZONE = 5

x = 0
y = 0

# Wi-Fi credentials
SSID = secrets.SSID
PASSWORD = secrets.PWD

# MQTT settings
MQTT_BROKER = secrets.mqtt_url   # Your server's IP - find it from your network settings
MQTT_PORT = secrets.port # you may have to configure your port in your conf file in your broker - check with the broker
MQTT_BROKER = "10.5.15.204"
MQTT_PORT = "1883"
CLIENT_ID = "esp32_client"
TOPIC_PUB = "ME35/auto"
TOPIC_SUB = "ME35/auto"
MESSAGE = 'stop'

class GroveThumbJoystick:
    def __init__(self, channelX, channelY):
        self.adcX = ADC(Pin(channelX))
        self.adcY = ADC(Pin(channelY))

        # Configure ADC resolution and input range
        self.adcX.width(ADC.WIDTH_12BIT)
        self.adcY.width(ADC.WIDTH_12BIT)

        self.adcX.atten(ADC.ATTN_11DB)
        self.adcY.atten(ADC.ATTN_11DB)

    @property
    def value(self):
        return self.adcX.read(), self.adcY.read()

# Change these pins to match your wiring
DRIVE_JOYSTICK_X_PIN = 25
DRIVE_JOYSTICK_Y_PIN = 26

INTAKE_JOYSTICK_X_PIN = 25
INTAKE_JOYSTICK_Y_PIN = 26

drive_stick = GroveThumbJoystick(
    DRIVE_JOYSTICK_X_PIN,
    DRIVE_JOYSTICK_Y_PIN
)

intake_stick = GroveThumbJoystick(
    INTAKE_JOYSTICK_X_PIN,
    INTAKE_JOYSTICK_Y_PIN
)

def set_drive_power(x, y):
    #Arcade Drive
    left_power = (k_y * y)+(k_x * x)
    right_power = (k_y * y)-(k_x * x)
    
    if left_power < 0:
        left_power = abs(left_power)
        left_direction = 1
    else:
        left_direction = 0
        
    if right_power < 0:
        right_power = abs(right_power)
        right_direction = 1
    else:
        right_direction = 0
        
    left_power = max(left_power, 0)
    left_power = min(left_power, 100)
    
    right_power = max(right_power, 0)
    right_power = min(right_power, 100)
    
    #MQTT Publish
    try:
        client.publish("ME35/rc/drive", [left_direction, left_power, right_direction, right_power])
    except Exception as e:
        print(f"Publish failed: {e}")
        
    return None

def set_intake(x, y):
    #Servo
    
    #MQTT Publish
    try:
        client.publish("ME35/rc/intake", [])
    except Exception as e:
        print(f"Publish failed: {e}")
    return None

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

def mqtt_connect():
    try:
        client = MQTTClient(CLIENT_ID, MQTT_BROKER, MQTT_PORT, keepalive=60)
        client.connect()
        print("MQTT Connected successfully!")
        return client
    except OSError as e:
        print(f"MQTT Connection failed: {e}")
        return None
    except Exception as e:
        print(f"Unexpected error: {e}")
        return None
    
while True:
    while connect_wifi():
        client = mqtt_connect()
        while client:
            x_d, y_d = drive_stick.value
            x_i, y_i = intake_stick.value
            
            set_drive_power(x_d, y_d)
            set_intake(x_i, y_i)

