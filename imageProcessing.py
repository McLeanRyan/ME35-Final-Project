import cv2
# import matplotlib.colors as mcolors
import numpy as np
import math
import time
import paho.mqtt.client as mqtt
import json

BROKER = "10.5.9.210"
# BROKER = "192.168.1.135"
PORT = 1883
TOPIC = "camera/auto/image"

colors = { 
    "black" : [27, 27, 27],
    "blue" : [24, 24, 255],
    "green" :[27, 255, 27], 
    "red": [255, 24, 24]
}



def findColors():

    # Load image (OpenCV loads in BGR by default)
    # image = cv2.imread("goal.jpg")
    image = cv2.imread("goal.jpg")
    # maybe optional
    img_bgr = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)


    # create expected grid
    rows, cols = 3, 3  # Set your grid size
    height, width, _ = img_bgr.shape
    cell_h, cell_w = height // rows, width // cols
    buffer = 20
    cell_h = cell_h - buffer
    cell_w = cell_w  - buffer
    color_grid = []

    # read in colors
    for r in range(rows):
        row_colors = []
        for c in range(cols):
            # Define cell boundaries
            y1, y2 = r * (cell_h + buffer), (r + 1) * (cell_h + buffer)
            x1, x2 = c * (cell_w + buffer), (c + 1) * (cell_w + buffer)
            
            # Extract the cell and compute average color (ignoring borders if needed)
            cell = img_bgr[y1:y2, x1:x2]
            avg_color = np.mean(cell, axis=(0, 1)).astype(int)
            
            row_colors.append(tuple(avg_color))
        color_grid.append(row_colors)
    names = []
    # Print results (Row, Col -> (R, G, B)) BGR
    for r_idx, row in enumerate(color_grid):
        clean_row = np.array(row).tolist()
        print(f"Row {r_idx}: {clean_row}")

            
        # Find the closest color name for every cell in the row
        row_names = [
            min(colors, key=lambda name: math.dist(cell_bgr, colors[name]))
            for cell_bgr in clean_row
        ]
        # print(f"Row {r_idx} Names: {row_names}")
        names.append(row_names)


    return names



# spin thing and drop if it reads correct color 

# payload = str(findColors())
payload = json.dumps(findColors())
# print(payload)

client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
client.connect(BROKER, PORT, 60)
print("Connected")

# Start background network loop
client.loop_start()

try:
    while True:
        # payload = "22.5"
        info = client.publish(TOPIC, payload, qos=1)
        info.wait_for_publish()
        print(f"Published: {payload}")
        time.sleep(2)
except KeyboardInterrupt:
    client.loop_stop()
    client.disconnect()
