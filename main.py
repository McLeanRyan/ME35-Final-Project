# main.py
# Author: Ryan McLean
# Date: 12/8/2026
# Description: This file contains the main code for the camera computer for the final project of 
#              Tufts ME-35 in F26. This code controls the camera and sends autonomous controls to 
#              the auto bot. It also processes the target image. All communication is done over MQTT.

from track_april_tag import AprilTagTracker
import secrets
import time
import paho.mqtt.client as mqtt

#Define AprilTag IDs
ROBOT_ID = 4
HOME_ID = 0
DRAW_ID = 10
Z1_ID = 1
Z2_ID = 8
Z3_ID = 9

ROBOT_POS = {0, 0}
HOME_POS = {0, 0}
DRAW_POS = {0, 0}
Z1_POS = {0, 0}
Z2_POS = {0, 0}
Z3_POS = {0, 0}

HEADING_REF = 0

SSID = secrets.SSID
PWD = secrets.PWD
MILAN_IP = secrets.milan_ip
MILAN_PORT = secrets.milan_port
CAMERA_IP = secrets.camera_ip
CAMERA_PORT = secrets.camera_port
CLIENT_ID = "CAMERA"

tracker = AprilTagTracker("calibration.yaml", camera = 1, width = 1920, height = 1080, mjpeg = True, 
                          flip = True, show = True)

# save_goals()
# Inputs: None
# Outputs: None
# Description: Extract position of the goal positions via AprilTags and OpenCV
def save_goals():
    HOME_POS =  tracker.wait_for_tag(HOME_ID, timeout = 2)
    DRAW_POS =  tracker.wait_for_tag(DRAW_ID, timeout = 2)
    Z1_POS = tracker.wait_for_tag(Z1_ID, timeout = 2)
    Z2_POS = tracker.wait_for_tag(Z2_ID, timeout = 2)
    Z3_POS = tracker.wait_for_tag(Z3_ID, timeout = 2)

    HEADING_REF = HOME_POS[1]
    return None

def mqtt_connect(broker, port):
    try:
        # paho-mqtt 2.x requires a callback API version; 1.x does not accept it.
        try:
            client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=CLIENT_ID)
        except AttributeError:
            client = mqtt.Client(client_id=CLIENT_ID)

        client.connect(broker, port, keepalive=60)
        client.loop_start()  # background thread handles network traffic

        # umqtt's connect() blocks until the broker accepts; mimic that here.
        timeout = 10
        while not client.is_connected() and timeout > 0:
            time.sleep(0.1)
            timeout -= 0.1
        if not client.is_connected():
            client.loop_stop()
            raise OSError("broker did not accept the connection")

        print("MQTT Connected successfully!")
        return client
    except OSError as e:
        print(f"MQTT Connection failed: {e}")
        return None
    except Exception as e:
        print(f"Unexpected error: {e}")
        return None

def set_motor_action():
    ROBOT_POS = tracker.wait_for_tag(ROBOT_ID, timeout = 2)

    

    return None