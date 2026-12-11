#!/usr/bin/env python3
"""
AprilTag tracker for use from another Python program.

It opens the camera once and keeps detecting tags in a background thread,
so your control program can ask for any tag's latest position and heading
at any moment, without waiting for a frame.

Quick start (from your control program)
---------------------------------------
    from track_apriltag import AprilTagTracker

    tracker = AprilTagTracker("calibration.yaml", camera=0,
                              width=1920, height=1080, mjpg=True, flip=True,
                              show=True)          # show=True opens a live window
    tracker.start()

    pose = tracker.get_pose(4)                    # tag number
    if pose is not None:
        print(pose.x, pose.y, pose.heading, pose.age)

    tracker.stop()

or, so the camera is always released even if your program crashes:

    with AprilTagTracker("calibration.yaml", camera=0, flip=True) as tracker:
        while True:
            pose = tracker.get_pose(4)
            ...

Results
-------
get_pose(tag_id) returns a TagPose, or None if that tag hasn't been seen
within `max_age` seconds (default 0.5). A TagPose has:
    x, y      position of the tag's centre, in pixels of the undistorted image
              (origin top-left, x to the right, y down)
    heading   degrees in (-180, 180]; 0 = tag upright (its top edge pointing
              to the image's right), positive = counter-clockwise on screen.
              Note: the official printed AprilTag images read about +/-180 deg
              when the page is upright (OpenCV treats them as upside down);
              use heading_offsets to correct for how a tag is mounted.
    t, age    capture time (time.time()) and seconds since then
    frame     frame number, to tell whether you've seen this pose before
    size_px   average edge length in pixels

Test from the command line:
    python track_apriltag.py --calib calibration.yaml --camera 0 --flip --tag 4
"""

import argparse
import math
import os
import sys
import threading
import time
from dataclasses import dataclass

import cv2
import numpy as np

TAG_FAMILIES = {
    "36h11": cv2.aruco.DICT_APRILTAG_36h11,  # the usual default
    "25h9": cv2.aruco.DICT_APRILTAG_25h9,
    "16h5": cv2.aruco.DICT_APRILTAG_16h5,
    "36h10": cv2.aruco.DICT_APRILTAG_36h10,
}


@dataclass
class TagPose:
    tag_id: int
    x: float
    y: float
    heading: float
    t: float
    frame: int
    size_px: float
    corners: np.ndarray       # 4x2, undistorted pixels, OpenCV corner order

    @property
    def age(self):
        """Seconds since the frame this pose came from was captured."""
        return time.time() - self.t


def _wrap(deg):
    """Wrap an angle into (-180, 180]."""
    deg = (deg + 180.0) % 360.0 - 180.0
    return 180.0 if deg == -180.0 else deg


def _diagonal_intersection(c):
    """Tag centre = where its diagonals cross (correct even when viewed at an angle)."""
    p, r = c[0], c[2] - c[0]
    q, s = c[1], c[3] - c[1]
    denom = r[0] * s[1] - r[1] * s[0]
    if abs(denom) < 1e-9:
        return c.mean(axis=0)
    t = ((q - p)[0] * s[1] - (q - p)[1] * s[0]) / denom
    return p + t * r


def _heading(c):
    """Tag x-axis direction from all four edges, CCW positive (image y is down)."""
    vx = (c[1] - c[0]) + (c[2] - c[3])           # top + bottom edges
    vy = (c[0] - c[3]) + (c[1] - c[2])           # left + right edges (tag's "up")
    v = vx + np.array([-vy[1], vy[0]])           # rotate "up" to x, in image coords
    return math.degrees(math.atan2(-v[1], v[0]))


class AprilTagTracker:
    """
    Background AprilTag tracker. Thread-safe: call get_pose / get_all from
    anywhere while it runs.

    calib           calibration .yaml from calibrate_camera.py
    camera          camera index (0, 1, ...) or a video file path (for testing)
    width, height   requested camera resolution; must match the calibration
    mjpg            ask the camera for MJPG (often needed for 1080p on USB webcams)
    flip            mirror frames left-right first (for cameras that mirror)
    family          tag family, default "36h11"
    smoothing       0 = raw (default, lowest lag); up to 0.95 = steadier but laggier
    heading_offsets {tag_id: degrees} subtracted from that tag's heading, e.g.
                    {4: 180} so a tag mounted "upside down" reads 0 when your
                    robot faces the image's right
    show            open a live window with the detections (Windows/Linux)
    backend         OpenCV capture backend, e.g. cv2.CAP_DSHOW if the camera
                    is slow to open on Windows (default: OpenCV's choice)
    """

    def __init__(self, calib, camera=0, width=None, height=None, mjpg=False,
                 flip=False, family="36h11", smoothing=0.0, heading_offsets=None,
                 show=False, backend=None):
        self.calib_path, self.camera = calib, camera
        self.width, self.height, self.mjpg = width, height, mjpg
        self.flip, self.show, self.backend = flip, show, backend
        self.smoothing = float(np.clip(smoothing, 0.0, 0.95))
        self.heading_offsets = dict(heading_offsets or {})

        self._load_calibration(calib)
        if family not in TAG_FAMILIES:
            raise ValueError(f"unknown tag family {family!r}; use one of {list(TAG_FAMILIES)}")
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self._detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(TAG_FAMILIES[family]), params)

        self._lock = threading.Lock()
        self._new_frame = threading.Condition(self._lock)
        self._poses = {}
        self._frame_no = -1
        self._latest_view = None
        self._thread = None
        self._running = False
        self.error = None          # set if the camera thread fails
        self.fps = 0.0             # measured processing rate

    # ------------------------------------------------------------------ setup
    def _load_calibration(self, path):
        fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
        if not fs.isOpened():
            raise FileNotFoundError(f"could not open calibration file: {path}")
        self.K = fs.getNode("camera_matrix").mat()
        self.dist = fs.getNode("distortion_coefficients").mat()
        self.size = (int(fs.getNode("image_width").real()),
                     int(fs.getNode("image_height").real()))
        fs.release()
        w, h = self.size
        # Camera matrix of the undistorted image (cropped to valid pixels);
        # all reported positions are in this image.
        self.new_K, _ = cv2.getOptimalNewCameraMatrix(self.K, self.dist, (w, h), 0, (w, h))
        self._maps = None  # undistortion maps, built only if a view is needed

    def _open_camera(self):
        src = self.camera
        is_file = isinstance(src, str) and not src.isdigit()
        if not is_file:
            src = int(src)
        cap = cv2.VideoCapture(src) if self.backend is None or is_file else \
            cv2.VideoCapture(src, self.backend)
        if not cap.isOpened():
            raise RuntimeError(f"could not open camera/source {self.camera!r}")
        if not is_file:
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)   # don't hand out stale frames
            if self.mjpg:
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            if self.width and self.height:
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        ok, frame = cap.read()
        if not ok:
            cap.release()
            raise RuntimeError("camera opened but gave no frame")
        h, w = frame.shape[:2]
        if (w, h) != self.size:
            cap.release()
            raise RuntimeError(
                f"camera gives {w}x{h} but the calibration is for {self.size[0]}x{self.size[1]}. "
                "Pass width/height (and mjpg=True if needed) to match, or recalibrate.")
        return cap, frame, is_file

    # -------------------------------------------------------------- lifecycle
    def start(self, timeout=5.0):
        """Open the camera and start tracking. Raises if the camera can't be
        opened or its resolution doesn't match the calibration."""
        if self._running:
            return self
        cap, first, is_file = self._open_camera()   # errors surface here, in your thread
        self._running = True
        self.error = None
        self._thread = threading.Thread(target=self._run, args=(cap, first, is_file),
                                        name="AprilTagTracker", daemon=True)
        self._thread.start()
        self.wait_for_frame(timeout)
        return self

    def stop(self):
        """Stop tracking and release the camera."""
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=3.0)
            self._thread = None

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc):
        self.stop()

    @property
    def running(self):
        return self._running and self._thread is not None and self._thread.is_alive()

    # ------------------------------------------------------------- queries
    def get_pose(self, tag_id, max_age=0.5):
        """
        Latest pose of one tag, or None if it hasn't been seen in the last
        `max_age` seconds. Raises RuntimeError if the camera has failed, so a
        dead camera can't be mistaken for "tag not visible".
        """
        self._check_alive()
        with self._lock:
            pose = self._poses.get(int(tag_id))
        if pose is None or (max_age is not None and pose.age > max_age):
            return None
        return pose

    def get_all(self, max_age=0.5):
        """{tag_id: TagPose} for every tag seen in the last `max_age` seconds."""
        self._check_alive()
        with self._lock:
            poses = dict(self._poses)
        return {i: p for i, p in poses.items() if max_age is None or p.age <= max_age}

    def wait_for_tag(self, tag_id, timeout=5.0, max_age=0.5):
        """Block until the tag is visible (returns its pose) or timeout (None)."""
        end = time.time() + timeout
        while time.time() < end:
            pose = self.get_pose(tag_id, max_age)
            if pose is not None:
                return pose
            self.wait_for_frame(timeout=max(0.0, end - time.time()))
        return None

    def wait_for_frame(self, timeout=1.0):
        """Block until the next frame has been processed. Returns its number."""
        self._check_alive()
        with self._new_frame:
            n = self._frame_no
            self._new_frame.wait_for(lambda: self._frame_no != n or not self._running,
                                     timeout=timeout)
            return self._frame_no

    def latest_view(self):
        """Latest undistorted frame with detections drawn (only when
        show=True); None otherwise. Handy if you'd rather display it yourself."""
        with self._lock:
            return None if self._latest_view is None else self._latest_view.copy()

    def _check_alive(self):
        if self.error is not None:
            raise RuntimeError(f"tracker stopped: {self.error}")
        if not self._running:
            raise RuntimeError("tracker is not running; call start() first")

    # ------------------------------------------------------- worker thread
    def _run(self, cap, first_frame, is_file):
        file_period = 1.0 / (cap.get(cv2.CAP_PROP_FPS) or 30.0) if is_file else 0.0
        pending, failures = first_frame, 0
        t_prev = next_due = time.monotonic()
        try:
            while self._running:
                if pending is not None:
                    ok, frame, pending = True, pending, None
                else:
                    ok, frame = cap.read()
                if not ok:
                    if is_file:
                        self.error = "end of video file"
                        break
                    failures += 1
                    if failures >= 30:           # ~0.3 s of nothing: give up
                        self.error = "camera stopped delivering frames"
                        break
                    time.sleep(0.01)
                    continue
                failures = 0
                self._process(frame, time.time())

                now = time.monotonic()
                self.fps = 0.9 * self.fps + 0.1 / max(now - t_prev, 1e-6)
                t_prev = now
                if is_file:  # play files back in real time, like a camera
                    next_due += file_period
                    time.sleep(max(0.0, next_due - time.monotonic()))
        except Exception as e:  # report it to the caller instead of dying silently
            self.error = f"{type(e).__name__}: {e}"
        finally:
            cap.release()
            if self.show:
                try:
                    cv2.destroyWindow("apriltag tracker")
                except cv2.error:
                    pass
            with self._new_frame:
                self._running = False
                self._new_frame.notify_all()

    def _process(self, frame, t_cap):
        if self.flip:
            frame = cv2.flip(frame, 1)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self._detector.detectMarkers(gray)

        found = {}
        if ids is not None:
            for tag_id, c in zip(ids.ravel(), corners):
                # Detect on the raw frame, then undistort just the 4 corners
                # (faster than undistorting the whole image, and as accurate)
                und = cv2.undistortPoints(c.reshape(-1, 1, 2), self.K, self.dist,
                                          P=self.new_K).reshape(4, 2).astype(np.float64)
                center = _diagonal_intersection(und)
                heading = _wrap(_heading(und) - self.heading_offsets.get(int(tag_id), 0.0))
                edges = np.linalg.norm(np.roll(und, -1, axis=0) - und, axis=1)
                found[int(tag_id)] = (center, heading, und, float(edges.mean()))

        view = self._draw(frame, found) if self.show else None

        with self._new_frame:
            self._frame_no += 1
            for tag_id, (center, heading, und, size) in found.items():
                old = self._poses.get(tag_id)
                if self.smoothing > 0 and old is not None and t_cap - old.t < 0.5:
                    a = self.smoothing
                    center = a * np.array([old.x, old.y]) + (1 - a) * center
                    heading = _wrap(old.heading + (1 - a) * _wrap(heading - old.heading))
                self._poses[tag_id] = TagPose(tag_id, float(center[0]), float(center[1]),
                                              float(heading), t_cap, self._frame_no, size, und)
            if view is not None:
                self._latest_view = view
            self._new_frame.notify_all()

        if self.show:
            cv2.imshow("apriltag tracker", view)
            cv2.waitKey(1)

    def _draw(self, frame, found):
        if self._maps is None:
            w, h = self.size
            self._maps = cv2.initUndistortRectifyMap(self.K, self.dist, None, self.new_K,
                                                     (w, h), cv2.CV_16SC2)
        view = cv2.remap(frame, self._maps[0], self._maps[1], cv2.INTER_LINEAR)
        s = max(1, view.shape[1] // 960)
        for tag_id, (center, heading, und, size) in found.items():
            cv2.polylines(view, [und.astype(np.int32)], True, (0, 255, 0), 2 * s)
            cx, cy = center
            rad = math.radians(heading + self.heading_offsets.get(tag_id, 0.0))
            tip = (int(cx + 0.75 * size * math.cos(rad)), int(cy - 0.75 * size * math.sin(rad)))
            cv2.arrowedLine(view, (int(cx), int(cy)), tip, (255, 128, 0), 2 * s, tipLength=0.25)
            cv2.circle(view, (int(cx), int(cy)), 4 * s, (255, 0, 255), -1)
            label = f"id {tag_id} ({cx:.0f}, {cy:.0f}) {heading:+.1f} deg"
            font, fs = cv2.FONT_HERSHEY_SIMPLEX, 0.6 * s
            (tw, th), base = cv2.getTextSize(label, font, fs, s)
            x = int(np.clip(und[:, 0].min(), 4 * s, view.shape[1] - tw - 4 * s))
            y = int(und[:, 1].min()) - 10 * s
            if y - th < 4 * s:
                y = int(und[:, 1].max()) + th + 10 * s
            cv2.rectangle(view, (x - 4 * s, y - th - 4 * s), (x + tw + 4 * s, y + base + 4 * s),
                          (30, 30, 30), -1)
            cv2.putText(view, label, (x, y), font, fs, (255, 255, 255), s, cv2.LINE_AA)
        cv2.putText(view, f"{self.fps:.0f} fps", (10, 30 * s), cv2.FONT_HERSHEY_SIMPLEX,
                    0.7 * s, (0, 255, 0), 2 * s)
        return view


# --------------------------------------------------------------------------- #
# Command-line test: print one tag's pose (or all tags) a few times a second
# --------------------------------------------------------------------------- #
def main():
    p = argparse.ArgumentParser(description="AprilTag tracker test")
    p.add_argument("--calib", required=True, help="calibration .yaml")
    p.add_argument("--camera", default="0", help="camera index or video file")
    p.add_argument("--width", type=int)
    p.add_argument("--height", type=int)
    p.add_argument("--mjpg", action="store_true")
    p.add_argument("--flip", action="store_true", help="un-mirror the camera image")
    p.add_argument("--family", default="36h11", choices=TAG_FAMILIES)
    p.add_argument("--smoothing", type=float, default=0.0)
    p.add_argument("--tag", type=int, help="tag number to report (default: all tags)")
    p.add_argument("--rate", type=float, default=5.0, help="prints per second")
    p.add_argument("--no-display", action="store_true")
    args = p.parse_args()

    tracker = AprilTagTracker(args.calib, args.camera, args.width, args.height, args.mjpg,
                              args.flip, args.family, args.smoothing,
                              show=not args.no_display)
    try:
        tracker.start()
    except RuntimeError as e:
        sys.exit(str(e))
    print("Tracking. Ctrl+C to stop.")
    try:
        while True:
            time.sleep(1.0 / args.rate)
            if args.tag is not None:
                pose = tracker.get_pose(args.tag)
                print(f"tag {args.tag}: " + ("not visible" if pose is None else
                      f"x={pose.x:8.2f}  y={pose.y:8.2f}  heading={pose.heading:+7.2f} deg  "
                      f"age={pose.age * 1000:5.0f} ms"))
            else:
                poses = tracker.get_all()
                print("  ".join(f"[{i}] ({q.x:.1f}, {q.y:.1f}) {q.heading:+.1f}"
                                for i, q in sorted(poses.items())) or "no tags visible")
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        print(e)
    finally:
        tracker.stop()


if __name__ == "__main__":
    main()