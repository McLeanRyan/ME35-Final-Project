# Untitled - By: gracegreer - Fri Dec 11 2026
import csi
import time
import network
from mqtt import MQTTClient
from machine import LED



# Example LAB thresholds: (L_min, L_max, A_min, A_max, B_min, B_max)
# Tune these using Tools > Machine Vision > Threshold Editor in OpenMV IDE
THRESHOLDS = [
    (31, 42, 22, 46, 15, 42),     # 1. Red
    (22, 51, -41, -13, 10, 37),    # 2. Green
    (14, 35, -12, 12, -55, 13),   # 3. Blue  (B Max at -20 isolates blue from shadows)
    (5, 25, -10, 3, 1, 16),      # 4. Black (Tight L Max & B range for the dark marble)

]

cam = csi.CSI()
cam.reset()
cam.pixformat(csi.RGB565)
cam.framesize(csi.QVGA)
cam.snapshot(time=2000)  # Let sensor settle

# # Disable auto gain & auto white balance so colors stay consistent
# cam.auto_gain(True)
# cam.auto_whitebal(True)
# cam.auto_exposure(True)

cam.auto_gain(False, gain_db=24)           # Increase gain (try 8 to 24 dB; higher = brighter but noisier)
cam.auto_exposure(False, exposure_us=150000) # Increase exposure time in microseconds (e.g., 20000 to 60000)
cam.auto_whitebal(True)

clock = time.clock()



# Wi-Fi credentials
SSID=secrets.wifi
PASSWORD=secrets.pass


# MQTT settings
BROKER = secrets.broker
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



#     # 2. Publish ONCE per frame after checking all blobs
    if frame_colors:
        msg = json.dumps(frame_colors).encode()
        print("Publishing:", msg)
        client.publish(TOPIC, msg)

    # 3. Pace the loop so you don't flood the Wi-Fi socket or subscriber
    time.sleep_ms(1000)



client.disconnect()
