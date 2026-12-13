# Untitled - By: gracegreer - Fri Dec 11 2026
import csi
import time
import network
from mqtt import MQTTClient

# Example LAB thresholds: (L_min, L_max, A_min, A_max, B_min, B_max)
# Tune these using Tools > Machine Vision > Threshold Editor in OpenMV IDE
THRESHOLDS = [
    (16, 45, 17, 59, 18, 51),     # 1. Red
    (15, 49, -39, -14, 13, 32),    # 2. Green
    (23, 48, 4, 20, -56, -33),   # 3. Blue  (B Max at -20 isolates blue from shadows)
    (6, 14, -11, 3, 2, 16),      # 4. Black (Tight L Max & B range for the dark marble)

]


cam = csi.CSI()
cam.reset()
cam.pixformat(csi.RGB565)
cam.framesize(csi.QVGA)
cam.snapshot(time=2000)  # Let sensor settle

# Disable auto gain & auto white balance so colors stay consistent
cam.auto_gain(False)
cam.auto_whitebal(False)

clock = time.clock()



# Wi-Fi credentials
SSID="tufts_eecs"
PASSWORD="foundedin1883"


# MQTT settings
BROKER = "10.5.9.210"
CLIENT_ID = "openmv_cam_1"
TOPIC = b"openmv/test"

# 1. Connect to Wi-Fi
wlan = network.WLAN(network.STA_IF)
wlan.active(True)
wlan.connect(SSID, PASSWORD)

print("Connecting to Wi-Fi...")
while not wlan.isconnected():
    time.sleep_ms(500)


print("Wi-Fi connected:", wlan.ifconfig())

# 2. Connect to MQTT broker and publish
client = MQTTClient(CLIENT_ID, BROKER, port=1883)
client.connect()
print("Connected to MQTT broker")



import json

while True:
    clock.tick()
    img = cam.snapshot()

    blobs = img.find_blobs(
        THRESHOLDS,
        pixels_threshold=100,
        area_threshold=100,
        merge=True,
    )

    # 1. Collect ALL colors found in this frame into one list
    frame_colors = []
    for blob in blobs:
        if blob.code & 1:
            frame_colors.append("Red")
        if blob.code & 2:
            frame_colors.append("Green")
        if blob.code & 4:
            frame_colors.append("Blue")
        if blob.code & 8:
            frame_colors.append("Black")

    # 2. Publish ONCE per frame after checking all blobs
    if frame_colors:
        msg = json.dumps(frame_colors).encode()
        print("Publishing:", msg)
        client.publish(TOPIC, msg)

    # 3. Pace the loop so you don't flood the Wi-Fi socket or subscriber
    time.sleep_ms(1000)

    
    
client.disconnect()
