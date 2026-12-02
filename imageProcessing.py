import cv2
# import matplotlib.colors as mcolors
import numpy as np
import math

colors = { 
    "yellow" : [224, 255, 255], #bgr
    "black" : [100, 100, 100],
    "blue" : [173, 216, 230],
}
# yellow = [224, 255, 255], #bgr
# black = [0, 0, 0],
# blue = [230, 216, 173],



# receive image through MQTT

# Load image (OpenCV loads in BGR by default)
# image = cv2.imread("goal.jpg")
image = cv2.imread("zones.png")
# maybe optional
img_bgr = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)


# create expected grid
rows, cols = 3, 3  # Set your grid size
height, width, _ = img_bgr.shape
cell_h, cell_w = height // rows, width // cols

color_grid = []

# read in colors
for r in range(rows):
    row_colors = []
    for c in range(cols):
        # Define cell boundaries
        y1, y2 = r * cell_h, (r + 1) * cell_h
        x1, x2 = c * cell_w, (c + 1) * cell_w
        
        # Extract the cell and compute average color (ignoring borders if needed)
        cell = img_bgr[y1:y2, x1:x2]
        avg_color = np.mean(cell, axis=(0, 1)).astype(int)
        
        row_colors.append(tuple(avg_color))
    color_grid.append(row_colors)
 
# Print results (Row, Col -> (R, G, B)) BGR
for r_idx, row in enumerate(color_grid):
    clean_row = np.array(row).tolist()
    print(f"Row {r_idx}: {clean_row}")

        
    # Find the closest color name for every cell in the row
    row_names = [
        min(colors, key=lambda name: math.dist(cell_bgr, colors[name]))
        for cell_bgr in clean_row
    ]
    
    print(f"Row {r_idx} Names: {row_names}")

    # # Find the closest color name using math.dist()
    # closest_color = min(yellow, key=lambda name: math.dist(row, yellow))
    # print(closest_color)  # Output: yellow

# create an array as it reads colors

# color sensing values to match up


# spin thing and drop if it reads correct color 



