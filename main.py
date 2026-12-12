# main.py
# Author: Ryan McLean
# Date: 12/8/2026
# Description: This file contains the main code for the camera computer for the final project of
#              Tufts ME-35 in F26. This code controls the camera and sends autonomous controls to
#              the auto bot. It also processes the target image. All communication is done over MQTT.

from track_april_tag import AprilTagTracker
import my_secrets
import time
import paho.mqtt.client as mqtt

#Define AprilTag IDs
ROBOT_ID = 4
HOME_ID = 0
DRAW_ID = 10
Z1_ID = 1
Z2_ID = 8
Z3_ID = 9

ROBOT_POS = None
HOME_POS = None
DRAW_POS = None
Z1_POS = None
Z2_POS = None
Z3_POS = None

HEADING_REF = 0
MIDLINE = 0

SSID = my_secrets.SSID
PWD = my_secrets.PWD
MILAN_IP = my_secrets.milan_ip
MILAN_PORT = my_secrets.milan_port
CAMERA_IP = my_secrets.camera_ip
CAMERA_PORT = my_secrets.camera_port
CLIENT_ID = "CAMERA"

tracker = AprilTagTracker("calibration.yaml", camera = 1, width = 1920, height = 1080, mjpg = True,
                          flip = True, show = True)

# save_goals()
# Inputs: None
# Outputs: None
# Description: Extract position of the goal positions via AprilTags and OpenCV
def save_goals():
    global HOME_POS, DRAW_POS, Z1_POS, Z2_POS, Z3_POS, HEADING_REF, MIDLINE

    HOME_POS = tracker.wait_for_tag(HOME_ID, timeout = 2)
    DRAW_POS = tracker.wait_for_tag(DRAW_ID, timeout = 2)
    Z1_POS = tracker.wait_for_tag(Z1_ID, timeout = 2)
    Z2_POS = tracker.wait_for_tag(Z2_ID, timeout = 2)
    Z3_POS = tracker.wait_for_tag(Z3_ID, timeout = 2)

    HEADING_REF = HOME_POS.heading
    MIDLINE = (HOME_POS.y + Z3_POS.y)/2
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

def set_motor_action(target_x, target_y, client):
    DRIVE_THRESHOLD = 20

    ROBOT_POS = tracker.wait_for_tag(ROBOT_ID, timeout = 2)


    # Align X
    theta = HEADING_REF - ROBOT_POS.heading
    client.publish("camera/auto/turn", theta)

    while abs(ROBOT_POS.x-target_x) > DRIVE_THRESHOLD:
        client.publish("camera/auto/drive", 30)
        ROBOT_POS = tracker.wait_for_tag(ROBOT_ID, timeout = 2)

    client.publish("camera/auto/drive", 0)

    #Align Y
    theta = HEADING_REF + 90 - ROBOT_POS.heading
    client.publish("camera/auto/turn", theta)

    while abs(ROBOT_POS.y-target_y) > DRIVE_THRESHOLD:
        client.publish("camera/auto/drive", 30)
        ROBOT_POS = tracker.wait_for_tag(ROBOT_ID, timeout = 2)

    client.publish("camera/auto/drive", 0)

    return None

# camera/auto/drop 1
# camera/auto/complete 1

#MAIN LOOP:
#
# Mission:
#   Wait until camera/controller/go 1 AND the Milan command have both arrived
#   Drive to drop A (Z1) + drop, wait for camera/auto/complete 1
#   Drive to drop B (Z2) + drop, wait for camera/auto/complete 1
#   Drive to drop C (Z3) + drop, wait for camera/auto/complete 1
#   Drive to draw (DRAW) + drop, wait for camera/auto/complete 1
#   Drive home
#   If camera/auto/complete -1 arrives at any point: return home, then send camera/auto/drop -1
#
# The loop never blocks: each pass handles new MQTT messages, reads the robot's
# pose once, and takes at most one small action. That's what lets an abort
# take effect while the robot is driving.

import json
import math
import os
import queue

import cv2                  # used by findColors()
import numpy as np          # used by findColors()

# ---- MQTT settings ---------------------------------------------------------
# Two brokers:
#   camera broker - the robot (camera/auto/...) and the controller (camera/controller/go)
#   Milan broker  - only the Milan start command
# All robot commands are published on the camera broker.

# Camera broker topics
TOPIC_GO = "camera/controller/go"
TOPIC_COMPLETE = "camera/auto/complete"
TOPIC_DROP = "camera/auto/drop"
TOPIC_DRIVE = "camera/auto/drive"
TOPIC_TURN = "camera/auto/turn"   # spin speed, not an angle: robot spins in place at this
                                  # signed speed (+ = CCW/left) until told 0
TOPIC_IMAGE = "camera/auto/image" # findColors result for goal.jpg, as JSON
CAMERA_SUBSCRIBE = [TOPIC_GO, TOPIC_COMPLETE]

# Milan broker topics
TOPIC_MILAN = "milan/command"   # TODO: set to the topic Milan actually publishes on
MILAN_SUBSCRIBE = [TOPIC_MILAN]

COMMAND_QOS = 1                 # broker confirms each command (a lost "drive 0" would be bad)

# ---- Driving settings ------------------------------------------------------
LOOP_HZ = 20                    # loop passes per second
DRIVE_SPEED = 30                # value sent on camera/auto/drive while driving
DRIVE_THRESHOLD = 20            # px: close enough along an axis
HEADING_TOL = 6                 # deg: stop spinning once facing within this
DRIFT_TOL = 12                  # deg: stop and re-turn if heading drifts this far while driving
TURN_SPEED_FAST = 25            # spin speed when far from the target heading
TURN_SPEED_SLOW = 12            # spin speed within SLOW_ZONE of it (less overshoot)
SLOW_ZONE = 30                  # deg
SPIN_DIRECTION = 1              # set to -1 if the robot spins the wrong way
SETTLE_TIME = 0.3               # s: heading must stay within HEADING_TOL this long before driving
TURN_WARN_AFTER = 8.0           # s: warn if a turn takes longer than this
MAX_PASSES = 3                  # X-then-Y passes allowed to get both axes within DRIVE_THRESHOLD
ROBOT_MAX_AGE = 0.3             # s: older robot poses count as "robot not visible"


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}")


def wrap_deg(a):
    """Wrap an angle into (-180, 180]."""
    a = (a + 180.0) % 360.0 - 180.0
    return 180.0 if a == -180.0 else a


# ---- Robot commands --------------------------------------------------------
# Each value is only sent when it changes, so the loop can call these every
# pass without flooding the broker.
last_speed = None   # last drive value sent
last_spin = None    # last spin value sent


def send_drive(client, speed, force=False):
    global last_speed
    if force or speed != last_speed:
        client.publish(TOPIC_DRIVE, speed, qos=COMMAND_QOS)
        last_speed = speed


def send_spin(client, speed, force=False):
    """Spin in place: positive = counter-clockwise (left) as seen by the
    camera, negative = clockwise, 0 = stop spinning."""
    global last_spin
    speed *= SPIN_DIRECTION
    if force or speed != last_spin:
        client.publish(TOPIC_TURN, speed, qos=COMMAND_QOS)
        last_spin = speed


def stop_robot(client, force=False):
    send_spin(client, 0, force)
    send_drive(client, 0, force)


def send_drop(client, value):
    client.publish(TOPIC_DROP, value, qos=COMMAND_QOS)


# ---- Navigation ------------------------------------------------------------
# Same idea as set_motor_action: line up along X (direction HEADING_REF),
# then along Y (HEADING_REF + 90). For each leg: turn to face the target
# along that axis, drive, stop when close enough. Called once per loop pass;
# the dict below remembers where it is between passes.
#
# Turning is steered by the camera, not the wheel encoders: the robot spins
# while the camera watches its heading, slows down near the target heading,
# and stops once it's facing the right way. Wheel slip can't build up.

def new_trip(name, pose):
    return {"name": name, "x": pose.x, "y": pose.y,
            "leg": 0,               # 0 = aligning X, 1 = aligning Y
            "turning": True,        # True = turning to face, False = driving
            "facing_since": None,   # when the heading first came within HEADING_TOL
            "turn_started": None,   # for the "turn is taking too long" warning
            "passes": 1,
            "robot_lost": False}


def axis_error(trip, robot, leg):
    """Signed distance to the target along the X (leg 0) or Y (leg 1) axis."""
    axis = math.radians(HEADING_REF + 90 * leg)
    return (trip["x"] - robot.x) * math.cos(axis) - (trip["y"] - robot.y) * math.sin(axis)


def start_turning(client, trip, now):
    stop_robot(client)
    trip["turning"], trip["facing_since"], trip["turn_started"] = True, None, now


def drive_step(client, trip, robot, now):
    """Take one navigation step. Returns True once the robot has arrived."""
    # Can't see the robot: stop and wait
    if robot is None:
        stop_robot(client)
        trip["turning"], trip["facing_since"] = True, None
        if not trip["robot_lost"]:
            log("robot not visible - stopped")
            trip["robot_lost"] = True
        return False
    if trip["robot_lost"]:
        log("robot visible again")
        trip["robot_lost"] = False

    error = axis_error(trip, robot, trip["leg"])

    # Close enough on this axis
    if abs(error) <= DRIVE_THRESHOLD:
        start_turning(client, trip, now)
        if trip["leg"] == 0:
            trip["leg"] = 1
            log(f"{trip['name']}: X aligned, now aligning Y")
            return False
        # Y done. The robot may have drifted in X on the way, so check again
        if abs(axis_error(trip, robot, 0)) > DRIVE_THRESHOLD and trip["passes"] < MAX_PASSES:
            trip["leg"], trip["passes"] = 0, trip["passes"] + 1
            log(f"{trip['name']}: drifted in X, correcting")
            return False
        log(f"arrived at {trip['name']} ({robot.x:.0f}, {robot.y:.0f})")
        return True

    # Which way to face: along the axis toward the target (forward or reversed)
    axis = HEADING_REF + 90 * trip["leg"]
    desired = axis if error > 0 else axis + 180
    heading_error = wrap_deg(desired - robot.heading)

    # Driving: keep going while on course, otherwise stop and turn again
    if not trip["turning"]:
        if abs(heading_error) <= DRIFT_TOL:
            send_drive(client, DRIVE_SPEED)
            return False
        start_turning(client, trip, now)              # drifted or overshot

    # Turning, steered by the camera
    if trip["turn_started"] is None:
        trip["turn_started"] = now
    if abs(heading_error) <= HEADING_TOL:
        send_spin(client, 0)
        if trip["facing_since"] is None:
            trip["facing_since"] = now
        elif now - trip["facing_since"] >= SETTLE_TIME:   # still facing after settling: go
            trip["turning"] = False
            send_drive(client, DRIVE_SPEED)
        return False

    trip["facing_since"] = None
    speed = TURN_SPEED_FAST if abs(heading_error) > SLOW_ZONE else TURN_SPEED_SLOW
    send_drive(client, 0)
    send_spin(client, speed if heading_error > 0 else -speed)
    if now - trip["turn_started"] > TURN_WARN_AFTER:
        log(f"turn taking long: still {heading_error:+.0f} deg off - is the robot spinning?")
        trip["turn_started"] = now                    # warn again later
    return False


# ---- Setup helpers ---------------------------------------------------------
def setup_mqtt(client, events, topics):
    """Subscribe to `topics` and put incoming messages into the shared queue
    (paho calls these from its own thread). Resubscribes after any reconnect.
    Both broker connections use this, so all messages end up in one queue."""

    def on_connect(c, userdata, *args):        # works with paho 1.x and 2.x
        for t in topics:
            c.subscribe(t)

    def on_message(c, userdata, msg):
        events.put((msg.topic, msg.payload.decode(errors="replace").strip()))

    client.on_connect = on_connect
    client.on_message = on_message
    on_connect(client, None)                     # already connected by mqtt_connect()


def goals_ready():
    missing = [name for name, pos in (("HOME", HOME_POS), ("DRAW", DRAW_POS),
                                      ("Z1", Z1_POS), ("Z2", Z2_POS), ("Z3", Z3_POS))
               if pos is None]
    if missing:
        log("Goal positions not set: " + ", ".join(missing))
        log("Either those tags weren't visible, or save_goals() isn't updating the globals "
            "(it needs: global HOME_POS, DRAW_POS, Z1_POS, Z2_POS, Z3_POS, HEADING_REF, MIDLINE).")
        return False
    return True

colors = { 
    "yellow" : [243, 219, 138], #bgr
    "black" : [62, 62, 62],
    "blue" : [156, 211, 244],
}



def findColors(file):

    # Load image (OpenCV loads in BGR by default)
    # image = cv2.imread("goal.jpg")
    image = cv2.imread(file)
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



# ---- Goal image ------------------------------------------------------------
GOAL_IMAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "goal.jpg")


def send_goal_image(client):
    """Run findColors on goal.jpg and publish the result as JSON on
    camera/auto/image. Returns True if it was sent."""
    if cv2.imread(GOAL_IMAGE) is None:
        log(f"Can't read the goal image: {GOAL_IMAGE}")
        return False
    try:
        names = findColors(GOAL_IMAGE)    # 3x3 list of colour names, row by row
    except Exception as e:
        log(f"findColors failed on goal.jpg: {type(e).__name__}: {e}")
        return False

    payload = json.dumps(names)
    info = client.publish(TOPIC_IMAGE, payload, qos=COMMAND_QOS)
    try:
        info.wait_for_publish(5.0)        # make sure it's out before the robot starts
    except Exception:
        pass
    log(f"sent {payload} on {TOPIC_IMAGE}")
    return True


# ---- The state machine -----------------------------------------------------
#   IDLE       waiting for go + Milan command
#   DRIVING    driving to the current drop point
#   DROPPING   drop sent, waiting for complete 1
#   RETURNING  all drops done, driving home
#   ABORTING   complete -1 received, driving home

def run(client, milan_client, tracker):
    """client: camera broker (robot commands + go/complete).
    milan_client: Milan broker (Milan start command)."""
    events = queue.Queue()
    setup_mqtt(client, events, CAMERA_SUBSCRIBE)
    setup_mqtt(milan_client, events, MILAN_SUBSCRIBE)
    stop_robot(client, force=True)

    state = "IDLE"
    log("STATE -> IDLE")
    go_received = milan_received = False
    plan = []           # list of (name, pose) drop points for this run
    step = 0            # index into plan
    trip = None         # current navigation (see new_trip)

    def set_state(new_state, note=""):
        nonlocal state
        state = new_state
        log(f"STATE -> {state}" + (f"  ({note})" if note else ""))

    try:
        while True:
            now = time.time()

            # 1. Handle every message that has arrived
            while not events.empty():
                topic, payload = events.get()

                if topic in (TOPIC_GO, TOPIC_MILAN):
                    if state != "IDLE":
                        log(f"{topic} ignored: a run is already in progress")
                    elif topic == TOPIC_GO and payload == "1":
                        go_received = True
                        log("go received")
                    elif topic == TOPIC_MILAN:
                        milan_received = True
                        log(f"Milan command received: {payload!r}")

                elif topic == TOPIC_COMPLETE and payload == "1":
                    if state == "DROPPING":
                        step += 1
                        if step < len(plan):
                            trip = new_trip(*plan[step])
                            set_state("DRIVING", f"to {plan[step][0]}")
                        else:
                            trip = new_trip("home", HOME_POS)
                            set_state("RETURNING", "all drops done")
                    else:
                        log(f"complete 1 ignored in state {state}")

                elif topic == TOPIC_COMPLETE and payload == "-1":
                    if state in ("DRIVING", "DROPPING"):
                        stop_robot(client, force=True)
                        trip = new_trip("home", HOME_POS)
                        set_state("ABORTING", "complete -1 received")
                    else:
                        log(f"complete -1 ignored in state {state}")

            # 2. Start a run once both start commands are in
            if state == "IDLE" and go_received and milan_received:
                go_received = milan_received = False     # next run needs fresh commands
                plan = [("drop A (Z1)", Z1_POS), ("drop B (Z2)", Z2_POS),
                        ("drop C (Z3)", Z3_POS), ("draw", DRAW_POS)]
                step = 0
                trip = new_trip(*plan[0])
                set_state("DRIVING", f"to {plan[0][0]}")

            # 3. Drive, if this state involves driving
            if state in ("DRIVING", "RETURNING", "ABORTING"):
                robot = tracker.get_pose(ROBOT_ID, max_age=ROBOT_MAX_AGE)
                arrived = drive_step(client, trip, robot, now)

                if arrived and state == "DRIVING":
                    send_drop(client, 1)
                    set_state("DROPPING", f"at {plan[step][0]}, waiting for complete")
                elif arrived and state == "RETURNING":
                    set_state("IDLE", "run complete")
                elif arrived and state == "ABORTING":
                    send_drop(client, -1)
                    set_state("IDLE", "aborted run ended at home")

            time.sleep(max(0.0, 1.0 / LOOP_HZ - (time.time() - now)))
    finally:
        # Never leave the robot moving: send both stops and wait until they've gone out
        for topic in (TOPIC_TURN, TOPIC_DRIVE):
            info = client.publish(topic, 0, qos=COMMAND_QOS)
            try:
                info.wait_for_publish(1.0)
            except Exception:
                pass


def close_mqtt(c):
    if c is not None:
        c.loop_stop()
        c.disconnect()


def main():
    client = mqtt_connect(CAMERA_IP, CAMERA_PORT)          # camera broker
    if client is None:
        raise SystemExit("No connection to the camera broker - not starting.")
    milan_client = mqtt_connect(MILAN_IP, MILAN_PORT)      # Milan broker
    if milan_client is None:
        close_mqtt(client)
        raise SystemExit("No connection to the Milan broker - not starting.")
    try:
        with tracker:                                    # starts the camera, always releases it
            save_goals()
            if not goals_ready():
                raise SystemExit(1)
            if not send_goal_image(client):
                raise SystemExit("Could not send the goal image result - not starting.")
            log(f"Goals saved. HEADING_REF = {HEADING_REF:.1f} deg. "
                f"Waiting for {TOPIC_GO} 1 and {TOPIC_MILAN}.")
            run(client, milan_client, tracker)
    except KeyboardInterrupt:
        log("Stopped by user")
    except RuntimeError as e:                            # e.g. camera failure
        log(f"Error: {e}")
    finally:
        close_mqtt(client)
        close_mqtt(milan_client)


if __name__ == "__main__":
    main()