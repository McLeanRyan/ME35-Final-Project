# Untitled - By: gracegreer - Fri Dec 11 2026
import csi
import time

# Example LAB thresholds: (L_min, L_max, A_min, A_max, B_min, B_max)
# Tune these using Tools > Machine Vision > Threshold Editor in OpenMV IDE
THRESHOLDS = [
    (30, 80, 15, 127, 15, 127),     # 1. Red    (blob.code == 1)
    (30, 85, -128, -15, 10, 60),    # 2. Green  (blob.code == 2)
    (25, 75, -20, 30, -128, -22),   # 3. Blue   (blob.code == 4)
    (0, 22, -12, 12, -18, 12),      # 4. Black  (blob.code == 8)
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

while True:
    clock.tick()
    img = cam.snapshot()

    blobs = img.find_blobs(
        THRESHOLDS,
        pixels_threshold=100,
        area_threshold=100,
        merge=True,
    )

    for blob in blobs:
        colors = []
        if blob.code & 1:
            colors.append("Red")
        if blob.code & 2:
            colors.append("Green")
        if blob.code & 4:
            colors.append("Blue")
        if blob.code & 8:
            colors.append("Black")
        print("Detected:", colors, "cx:", blob.cx, "cy:", blob.cy)



    print("FPS:", clock.fps())
