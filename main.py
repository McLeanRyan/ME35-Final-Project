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
TOPIC_DRIVE = "camera/auto/drive" # "left, right" wheel speeds; negative = that wheel backwards.
                                  # The robot keeps doing this until the next command:
                                  #   "s, s" = straight, "-s, s" = turn left, "s, -s" = turn right,
                                  #   "0, 0" = stop
TOPIC_IMAGE = "camera/auto/image" # findColors result for goal.jpg, as JSON
CAMERA_SUBSCRIBE = [TOPIC_GO, TOPIC_COMPLETE]

# Milan broker topics
TOPIC_MILAN = "goal"   # TODO: set to the topic Milan actually publishes on
MILAN_SUBSCRIBE = [TOPIC_MILAN]

COMMAND_QOS = 1                 # broker confirms each command (a lost "drive 0" would be bad)

# ---- Driving settings ------------------------------------------------------
LOOP_HZ = 20                    # loop passes per second
DRIVE_SPEED = 60                # value sent on camera/auto/drive while driving
DRIVE_THRESHOLD = 20            # px: close enough along an axis
HEADING_TOL = 6                 # deg: stop spinning once facing within this
DRIFT_TOL = 12                  # deg: stop and re-turn if heading drifts this far while driving
TURN_SPEED_FAST = 60            # spin speed when far from the target heading
TURN_SPEED_SLOW = 40            # spin speed within SLOW_ZONE of it (less overshoot)
SLOW_ZONE = 30                  # deg
SPIN_DIRECTION = 1              # set to -1 if the robot turns the wrong way
SETTLE_TIME = 0.3               # s: heading must stay within HEADING_TOL this long before driving
TURN_WARN_AFTER = 8.0           # s: warn if a turn takes longer than this
MAX_PASSES = 3                  # X-then-Y passes allowed to get both axes within DRIVE_THRESHOLD
ROBOT_MAX_AGE = 0.3             # s: older robot poses count as "robot not visible"
LINE_TOL = 20                   # px: allowed sideways distance from the lane (or from the line
                                #     straight into a target) before steering back toward it
LOOKAHEAD = 200                 # px: how gently to steer back (aim this far ahead on the line)
MAX_STEER = 35                  # deg: steepest angle used to get back to the line
ROBOT_HEADING_OFFSET = 180      # deg: which way the robot drives on "s, s", relative to its tag's
                                # x-axis. 180 = it drives toward the tag's back. If the robot turns
                                # correctly but then drives away from the target, change 0 <-> 180.

BACKUP_SPEED = 40               # reverse speed when backing out of a zone after a drop

PHOTO_DIR = os.path.dirname(os.path.abspath(__file__))   # where end-of-run photos are saved

# The tracker reports the robot's heading as the direction "s, s" drives it
if hasattr(tracker, "heading_offsets"):
    tracker.heading_offsets[ROBOT_ID] = ROBOT_HEADING_OFFSET
else:
    print("WARNING: tracker has no heading_offsets - ROBOT_HEADING_OFFSET is not applied")


def enable_clean_frames(tracker):
    """Keep each camera frame before anything is drawn on it, so a clean photo
    can be saved at the end of a run. Needed when the tracker has no snapshot()
    of its own: wraps the tracker's per-frame step to store the frame first."""
    if hasattr(tracker, "snapshot") or not hasattr(tracker, "_process"):
        return
    process = tracker._process

    def process_and_keep(frame, t_cap):
        tracker.clean_frame = frame            # raw camera frame, nothing drawn on it
        process(frame, t_cap)

    tracker._process = process_and_keep


enable_clean_frames(tracker)


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}")


def wrap_deg(a):
    """Wrap an angle into (-180, 180]."""
    a = (a + 180.0) % 360.0 - 180.0
    return 180.0 if a == -180.0 else a


# ---- Robot commands --------------------------------------------------------
# Every command is one "left, right" message on camera/auto/drive. A command is only
# sent when it changes, so the loop can call these every pass without
# flooding the broker; the robot keeps doing the last command it got.
last_motion = None   # last (left, right) sent


def send_motion(client, left, right, force=False):
    """Send "left, right" wheel speeds (negative = that wheel backwards)."""
    global last_motion
    if force or (left, right) != last_motion:
        client.publish(TOPIC_DRIVE, f"{left}, {right}", qos=COMMAND_QOS)
        last_motion = (left, right)


def send_drive(client, speed):
    """Drive straight: both wheels at speed (negative = reverse)."""
    send_motion(client, speed, speed)


def send_spin(client, speed):
    """Turn in place: positive = counter-clockwise (left) as seen by the
    camera, so the left wheel goes backwards and the right wheel forwards."""
    s = speed * SPIN_DIRECTION
    send_motion(client, -s, s)


def stop_robot(client, force=False):
    send_motion(client, 0, 0, force)


def send_drop(client, value):
    client.publish(TOPIC_DROP, value, qos=COMMAND_QOS)


# ---- Navigation ------------------------------------------------------------
# Every trip follows the lane - the line halfway between the top row of tags
# (home, draw) and the row of drop zones - so the robot never cuts across a zone:
#   1. drive up/down to the lane          (skipped if already on it)
#   2. drive along the lane until level with the target
#   3. turn and drive up/down into the target
# Each leg: turn to face along that direction, drive, stop when close enough.
# On the lane, and on the way into the target, the robot also holds its line:
# if it drifts sideways more than LINE_TOL it aims back toward the line.
# After a drop, the robot first backs straight out to the lane (no turning
# inside the zone), so the next trip's first turn happens on the lane.
# After the last leg it re-checks the sideways position and corrects it if the
# robot drifted (MAX_PASSES). Called once per loop pass; the dict below
# remembers where the trip is between passes.
#
# Turning is steered by the camera, not the wheel encoders: the robot is sent a
# turn command ("-s, s" or "s, -s") and keeps turning while the camera watches its heading;
# the camera slows it near the target heading and sends "0, 0" once it's facing
# the right way. Wheel slip can't build up.

ALONG, ACROSS = 0, 1   # leg directions: along the lane, or up/down across it


def lane_y():
    """Lane height: halfway between the top row of tags and the row of zones."""
    top_row = (HOME_POS.y + DRAW_POS.y) / 2
    zone_row = (Z1_POS.y + Z2_POS.y + Z3_POS.y) / 3
    return (top_row + zone_row) / 2


def lane_axis_deg():
    """Heading of 'along the lane'. Uses the home tag (HEADING_REF), picking
    whichever of its two axes is closer to the image's horizontal."""
    a = math.radians(HEADING_REF)
    return HEADING_REF if abs(math.cos(a)) >= abs(math.sin(a)) else HEADING_REF - 90


def new_trip(name, pose, back_out=False):
    """back_out=True: the robot is in a zone after a drop, so it first reverses
    straight out to the lane before turning."""
    tx, ty = pose.x, pose.y
    # (direction, target x, target y, description, hold the line?, reverse?)
    legs = [(ACROSS, tx, MIDLINE, "to the lane", False, False),
            (ALONG, tx, MIDLINE, "along the lane", True, False),
            (ACROSS, tx, ty, f"into {name}", True, False)]
    if back_out:
        legs.insert(0, (ACROSS, tx, MIDLINE, "backing out to the lane", False, True))
    return {"name": name, "x": tx, "y": ty,
            "legs": legs,
            "leg": 0,               # index into legs
            "turning": True,        # True = turning to face, False = driving
            "facing_since": None,   # when the heading first came within HEADING_TOL
            "turn_started": None,   # for the "turn is taking too long" warning
            "passes": 1,
            "robot_lost": False}


def axis_error(robot, direction, tx, ty):
    """Signed distance from the robot to (tx, ty), measured along the lane
    (ALONG) or across it (ACROSS)."""
    a = math.radians(lane_axis_deg() + 90 * direction)
    return (tx - robot.x) * math.cos(a) - (ty - robot.y) * math.sin(a)   # image y is down


def side_offset(robot, axis_deg, tx, ty):
    """Signed sideways distance from the robot to the line through (tx, ty)
    running along axis_deg (positive = the line is to the left of +axis)."""
    p = math.radians(axis_deg + 90)
    return (tx - robot.x) * math.cos(p) - (ty - robot.y) * math.sin(p)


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

    direction, tx, ty, what, hold_line, reverse = trip["legs"][trip["leg"]]
    error = axis_error(robot, direction, tx, ty)

    # Close enough on this leg: move on to the next one
    if abs(error) <= DRIVE_THRESHOLD:
        start_turning(client, trip, now)
        trip["leg"] += 1
        if trip["leg"] < len(trip["legs"]):
            log(f"{trip['name']}: next leg - {trip['legs'][trip['leg']][3]}")
            return False
        # Last leg done. The robot may have drifted sideways on the way in, so check
        if abs(axis_error(robot, ALONG, trip["x"], trip["y"])) > DRIVE_THRESHOLD \
                and trip["passes"] < MAX_PASSES:
            trip["legs"] += [(ALONG, trip["x"], trip["y"], "sideways correction", False, False),
                             (ACROSS, trip["x"], trip["y"], f"into {trip['name']}", True, False)]
            trip["passes"] += 1
            log(f"{trip['name']}: drifted sideways, correcting")
            return False
        log(f"arrived at {trip['name']} ({robot.x:.0f}, {robot.y:.0f})")
        return True

    # Which way to face: along this leg's direction, toward the target (forward or reversed)
    axis = lane_axis_deg() + 90 * direction
    steer = 0.0
    if hold_line:
        # Drifted off the line? Aim back toward it, more steeply the further off it is
        off = side_offset(robot, axis, tx, ty)
        if abs(off) > LINE_TOL:
            steer = max(-MAX_STEER, min(MAX_STEER, math.degrees(math.atan2(off, LOOKAHEAD))))
    desired = axis + steer if error > 0 else axis + 180 - steer
    if reverse:
        desired += 180          # backing out: the robot faces away from where it's going
    heading_error = wrap_deg(desired - robot.heading)
    speed_now = -BACKUP_SPEED if reverse else DRIVE_SPEED

    # Driving: keep going while on course, otherwise stop and turn again
    if not trip["turning"]:
        if abs(heading_error) <= DRIFT_TOL:
            send_drive(client, speed_now)
            return False
        start_turning(client, trip, now)              # drifted or overshot

    # Turning, steered by the camera
    if trip["turn_started"] is None:
        trip["turn_started"] = now
    if abs(heading_error) <= HEADING_TOL:
        stop_robot(client)
        if trip["facing_since"] is None:
            trip["facing_since"] = now
        elif now - trip["facing_since"] >= SETTLE_TIME:   # still facing after settling: go
            trip["turning"] = False
            send_drive(client, speed_now)
        return False

    trip["facing_since"] = None
    speed = TURN_SPEED_FAST if abs(heading_error) > SLOW_ZONE else TURN_SPEED_SLOW
    send_spin(client, speed if heading_error > 0 else -speed)
    if now - trip["turn_started"] > TURN_WARN_AFTER:
        log(f"turn taking long: still {heading_error:+.0f} deg off - is the robot spinning?")
        send_spin(client, speed if heading_error > 0 else -speed)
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
    "black" : [27, 27, 27],
    "blue" : [24, 24, 255],
    "green" :[27, 255, 27], 
    "red": [255, 24, 24]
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


# ---- End-of-run photo ------------------------------------------------------
def save_final_photo(tracker, label):
    """Save a clean photo of the field - no tag outlines or labels - when a run
    ends, as final_<label>_<date>_<time>.jpg next to this file."""
    time.sleep(0.5)                                  # let the robot come to rest first
    path = os.path.join(PHOTO_DIR, f"final_{label}_{time.strftime('%Y%m%d_%H%M%S')}.jpg")
    try:
        if hasattr(tracker, "snapshot"):
            saved = tracker.snapshot(path) is not None
        else:
            # Older tracker: use the frame kept by enable_clean_frames(), and
            # un-mirror and lens-correct it the same way the live view does
            frame = getattr(tracker, "clean_frame", None)
            saved = frame is not None
            if saved:
                frame = frame.copy()
                if getattr(tracker, "flip", False):
                    frame = cv2.flip(frame, 1)
                frame = cv2.undistort(frame, tracker.K, tracker.dist, None, tracker.new_K)
                if not cv2.imwrite(path, frame):
                    raise OSError(f"could not write {path}")
        if not saved:
            log("No camera frame available - final photo not saved")
            return None
    except Exception as e:
        log(f"Could not save the final photo: {type(e).__name__}: {e}")
        return None
    log(f"Saved photo of the final state: {path}")
    return path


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
                        # The robot is in the drop zone: back out to the lane first
                        step += 1
                        if step < len(plan):
                            trip = new_trip(*plan[step], back_out=True)
                            set_state("DRIVING", f"backing out, then to {plan[step][0]}")
                        else:
                            trip = new_trip("home", HOME_POS, back_out=True)
                            set_state("RETURNING", "all drops done - backing out, then home")
                    else:
                        log(f"complete 1 ignored in state {state}")

                elif topic == TOPIC_COMPLETE and payload == "-1":
                    if state in ("DRIVING", "DROPPING"):
                        stop_robot(client, force=True)
                        # Aborted during a drop: the robot is in the zone, so back out first
                        trip = new_trip("home", HOME_POS, back_out=(state == "DROPPING"))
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
                    save_final_photo(tracker, "run")
                    set_state("IDLE", "run complete")
                elif arrived and state == "ABORTING":
                    send_drop(client, -1)
                    save_final_photo(tracker, "aborted")
                    set_state("IDLE", "aborted run ended at home")

            time.sleep(max(0.0, 1.0 / LOOP_HZ - (time.time() - now)))
    finally:
        # Never leave the robot moving: send stop and wait until it has gone out
        info = client.publish(TOPIC_DRIVE, "0, 0", qos=COMMAND_QOS)
        try:
            info.wait_for_publish(1.0)
        except Exception:
            pass


def close_mqtt(c):
    if c is not None:
        c.loop_stop()
        c.disconnect()


def main():
    global MIDLINE                                     # set from the tag rows below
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
            # The lane the robot drives along: halfway between the top row of
            # tags and the row of zones (replaces save_goals' MIDLINE)
            MIDLINE = lane_y()
            log(f"Lane (MIDLINE) at y = {MIDLINE:.0f}: top row y = "
                f"{(HOME_POS.y + DRAW_POS.y) / 2:.0f}, zone row y = "
                f"{(Z1_POS.y + Z2_POS.y + Z3_POS.y) / 3:.0f}")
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