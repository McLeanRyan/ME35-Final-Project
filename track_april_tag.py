#!/usr/bin/env python3
"""
Track AprilTags and coloured objects (e.g. tape on the floor) with a
calibrated camera. Reports 2D positions (pixels) and in-plane angles (degrees).

Pipeline (one stage per class/function, so each can be swapped independently):

    FrameSource -> CameraModel.undistort -> TagDetector -> measure_tag
                -> TagTracker (smoothing / ID bookkeeping) -> draw + CSV log
                -> track_color (per ColorRange)            -> draw + CSV log

Usage
-----
    # tags only, live camera
    python track_apriltag.py --calib calibration.yaml --source 0 --flip

    # tags + a colour picked by dragging boxes over the tape (saved to tape.json)
    python track_apriltag.py --calib calibration.yaml --source 0 --flip --pick-color tape

    # reuse the saved colour, with sliders to fine-tune it live (S saves)
    python track_apriltag.py --calib calibration.yaml --source 0 --flip \
        --color-file tape.json --tune

    # a preset or an explicit HSV range (OpenCV HSV: H 0-179, S 0-255, V 0-255)
    python track_apriltag.py --calib calibration.yaml --source 0 --color blue
    python track_apriltag.py --calib calibration.yaml --source 0 \
        --color "tape=20,100,100,35,255,255"

    # a single image (prints the measurements, saves an annotated copy)
    python track_apriltag.py --calib calibration.yaml --source photo.jpg \
        --color-file tape.json --save annotated.jpg

    # use the colour tracker from your own code
    from track_apriltag import load_color, track_color
    blobs, mask = track_color(frame_bgr, load_color("tape.json"))

Conventions
-----------
* Pixel coordinates are in the UNDISTORTED image: origin top-left, x to the
  right, y down. Lens distortion is removed first, so positions are
  consistent across the frame (not bent near the edges).
* Tag rotation is in degrees, in (-180, 180]: 0 = tag upright (its top edge
  points to the image's right), positive = counter-clockwise on screen.
* Colour blobs report the direction of their LONG axis in (-90, 90]: a strip
  of tape has no front or back, so 0 = horizontal on screen, +90 = vertical,
  positive = counter-clockwise. For roundish blobs (elongation near 1) the
  angle is meaningless.
* Keys: Q or ESC quits; SPACE pauses; with --tune, S saves the tuned colour.
"""

import argparse
import csv
import json
import math
import os
import sys
import time
from dataclasses import dataclass, field

import cv2
import numpy as np

IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff"}

TAG_FAMILIES = {
    "36h11": cv2.aruco.DICT_APRILTAG_36h11,  # the usual default
    "25h9": cv2.aruco.DICT_APRILTAG_25h9,
    "16h5": cv2.aruco.DICT_APRILTAG_16h5,
    "36h10": cv2.aruco.DICT_APRILTAG_36h10,
}


# --------------------------------------------------------------------------- #
# 1. Camera model: load calibration, remove lens distortion
# --------------------------------------------------------------------------- #
class CameraModel:
    def __init__(self, calib_path, alpha=0.0):
        fs = cv2.FileStorage(calib_path, cv2.FILE_STORAGE_READ)
        if not fs.isOpened():
            sys.exit(f"Could not open calibration file: {calib_path}")
        self.K = fs.getNode("camera_matrix").mat()
        self.dist = fs.getNode("distortion_coefficients").mat()
        self.size = (int(fs.getNode("image_width").real()),
                     int(fs.getNode("image_height").real()))
        fs.release()

        w, h = self.size
        # new_K is the camera matrix of the undistorted image; use it for any
        # later geometry (e.g. solvePnP) on undistorted pixel coordinates.
        self.new_K, _ = cv2.getOptimalNewCameraMatrix(self.K, self.dist, (w, h), alpha, (w, h))
        # Build the pixel lookup once; remap per frame is fast enough for video.
        self.map1, self.map2 = cv2.initUndistortRectifyMap(
            self.K, self.dist, None, self.new_K, (w, h), cv2.CV_16SC2)

    def check_frame(self, frame):
        h, w = frame.shape[:2]
        if (w, h) != self.size:
            sys.exit(f"Frame is {w}x{h} but the calibration is for "
                     f"{self.size[0]}x{self.size[1]}. Use a calibration made at "
                     "this resolution (or set the camera to match).")

    def undistort(self, frame):
        return cv2.remap(frame, self.map1, self.map2, cv2.INTER_LINEAR)


# --------------------------------------------------------------------------- #
# 2. Detection
# --------------------------------------------------------------------------- #
class TagDetector:
    def __init__(self, family="36h11"):
        dictionary = cv2.aruco.getPredefinedDictionary(TAG_FAMILIES[family])
        params = cv2.aruco.DetectorParameters()
        # Sub-pixel corner refinement: steadier positions and angles
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(dictionary, params)

    def detect(self, image):
        """Returns a list of (tag_id, corners[4x2]). Corner order is the tag's
        own top-left, top-right, bottom-right, bottom-left."""
        gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        if ids is None:
            return []
        return [(int(i), c.reshape(4, 2).astype(np.float64))
                for i, c in zip(ids.ravel(), corners)]


# --------------------------------------------------------------------------- #
# 3. Measurement: corners -> position + 2D rotation
# --------------------------------------------------------------------------- #
@dataclass
class TagMeasurement:
    tag_id: int
    center: np.ndarray        # (x, y) in undistorted pixels
    angle_deg: float          # in-plane rotation, CCW positive, (-180, 180]
    corners: np.ndarray       # 4x2
    size_px: float            # mean edge length; handy as a rough distance cue


def diagonal_intersection(c):
    """Centre of the tag = where its diagonals cross. Unlike the mean of the
    corners, this stays correct when the tag is viewed at an angle."""
    p, r = c[0], c[2] - c[0]
    q, s = c[1], c[3] - c[1]
    denom = r[0] * s[1] - r[1] * s[0]
    if abs(denom) < 1e-9:
        return c.mean(axis=0)
    t = ((q - p)[0] * s[1] - (q - p)[1] * s[0]) / denom
    return p + t * r


def measure_tag(tag_id, corners):
    center = diagonal_intersection(corners)
    # Direction of the tag's x-axis: average its top and bottom edges, which
    # cancels most of the skew from viewing the tag at an angle.
    v = (corners[1] - corners[0]) + (corners[2] - corners[3])
    # Image y points down, so negate it to make counter-clockwise positive.
    angle = math.degrees(math.atan2(-v[1], v[0]))
    edges = np.linalg.norm(np.roll(corners, -1, axis=0) - corners, axis=1)
    return TagMeasurement(tag_id, center, angle, corners, float(edges.mean()))


# --------------------------------------------------------------------------- #
# 4. Tracking: per-ID smoothing and lost-tag handling
# --------------------------------------------------------------------------- #
@dataclass
class TrackState:
    center: np.ndarray
    angle_deg: float
    last_seen: float
    measurement: TagMeasurement = field(repr=False, default=None)


class TagTracker:
    """
    Keeps one track per tag ID. Smoothing is an exponential moving average:
    smoothing=0 means raw values, closer to 1 means steadier but laggier.
    Angles are averaged on the unit circle so 179 deg -> -179 deg doesn't
    swing through zero.
    """

    def __init__(self, smoothing=0.5, forget_after=0.5):
        self.a = float(np.clip(smoothing, 0.0, 0.99))
        self.forget_after = forget_after  # seconds without a detection
        self.tracks = {}

    def update(self, measurements, now):
        for m in measurements:
            t = self.tracks.get(m.tag_id)
            if t is None or now - t.last_seen > self.forget_after:
                self.tracks[m.tag_id] = TrackState(m.center.copy(), m.angle_deg, now, m)
                continue
            t.center = self.a * t.center + (1 - self.a) * m.center
            old, new = math.radians(t.angle_deg), math.radians(m.angle_deg)
            x = self.a * math.cos(old) + (1 - self.a) * math.cos(new)
            y = self.a * math.sin(old) + (1 - self.a) * math.sin(new)
            t.angle_deg = math.degrees(math.atan2(y, x))
            t.last_seen, t.measurement = now, m

        for tag_id in [k for k, t in self.tracks.items() if now - t.last_seen > self.forget_after]:
            del self.tracks[tag_id]
        return {k: t for k, t in self.tracks.items() if t.last_seen == now}


# --------------------------------------------------------------------------- #
# 5. Colour tracking
# --------------------------------------------------------------------------- #
# Two kinds of colour definition, interchangeable everywhere:
#   ColorRange - an HSV box (presets, or numbers you type). Simple, but hue is
#                unreliable for pale/washed-out colours.
#   ColorModel - learned from example pixels (--pick-color). It works in Lab
#                colour space, comparing colour separately from brightness, so
#                it copes with pale tape, shadows, and similar shades
#                (e.g. blue vs purple) much better.
# OpenCV HSV: H 0-179 (half-degrees), S 0-255, V 0-255.
COLOR_PRESETS = {
    #          h_lo s_lo v_lo h_hi s_hi v_hi   (h_lo > h_hi wraps through 0)
    "red":    (170, 100, 70, 10, 255, 255),
    "orange": (8, 120, 90, 22, 255, 255),
    "yellow": (22, 90, 90, 38, 255, 255),
    "green":  (40, 70, 50, 85, 255, 255),
    "blue":   (95, 100, 50, 130, 255, 255),
    "purple": (130, 60, 50, 165, 255, 255),
}


class PreparedFrame:
    """A frame downscaled once for colour work, with HSV/Lab made on demand
    and shared by every colour tracked in that frame."""

    def __init__(self, image_bgr, scale=1.0):
        self.scale = scale
        self.bgr = image_bgr if scale == 1.0 else cv2.resize(
            image_bgr, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        self._hsv = self._lab = None

    @property
    def hsv(self):
        if self._hsv is None:
            self._hsv = cv2.cvtColor(self.bgr, cv2.COLOR_BGR2HSV)
        return self._hsv

    @property
    def lab(self):
        if self._lab is None:
            self._lab = cv2.cvtColor(self.bgr, cv2.COLOR_BGR2LAB)
        return self._lab


@dataclass
class ColorRange:
    """An HSV colour range. If h_lo > h_hi the hue range wraps through 0
    (needed for red, which sits at both ends of OpenCV's hue scale)."""
    name: str
    h_lo: int
    s_lo: int
    v_lo: int
    h_hi: int
    s_hi: int
    v_hi: int

    def mask(self, frame):
        hsv = frame.hsv
        lo_sv, hi_sv = (self.s_lo, self.v_lo), (self.s_hi, self.v_hi)
        if self.h_lo <= self.h_hi:
            return cv2.inRange(hsv, (self.h_lo, *lo_sv), (self.h_hi, *hi_sv))
        return cv2.bitwise_or(cv2.inRange(hsv, (self.h_lo, *lo_sv), (179, *hi_sv)),
                              cv2.inRange(hsv, (0, *lo_sv), (self.h_hi, *hi_sv)))

    def display_bgr(self):
        """A representative colour for drawing this range's blobs."""
        h = ((self.h_lo + ((self.h_hi - self.h_lo) % 180) / 2) % 180)
        s = max(self.s_lo, 160) if self.s_hi > 100 else 0
        v = 255 if self.v_hi > 128 else 60
        return tuple(int(c) for c in
                     cv2.cvtColor(np.uint8([[[h, s, v]]]), cv2.COLOR_HSV2BGR)[0, 0])

    def describe(self):
        return f"HSV H {self.h_lo}-{self.h_hi}  S {self.s_lo}-{self.s_hi}  V {self.v_lo}-{self.v_hi}"

    def sliders(self):
        return [("h_lo", 179), ("s_lo", 255), ("v_lo", 255),
                ("h_hi", 179), ("s_hi", 255), ("v_hi", 255)]

    def to_dict(self):
        return {"type": "hsv", "name": self.name, "h_lo": self.h_lo, "s_lo": self.s_lo,
                "v_lo": self.v_lo, "h_hi": self.h_hi, "s_hi": self.s_hi, "v_hi": self.v_hi}

    @classmethod
    def from_dict(cls, d):
        return cls(d["name"], *(int(d[k]) for k in ("h_lo", "s_lo", "v_lo", "h_hi", "s_hi", "v_hi")))

    @classmethod
    def parse(cls, spec):
        """'blue', 'tape=blue', or 'tape=h_lo,s_lo,v_lo,h_hi,s_hi,v_hi'."""
        name, _, value = spec.partition("=")
        if not value:
            name, value = spec, spec
        value = value.strip().lower()
        if value in COLOR_PRESETS:
            return cls(name.strip(), *COLOR_PRESETS[value])
        try:
            nums = [int(v) for v in value.split(",")]
            assert len(nums) == 6
        except (ValueError, AssertionError):
            sys.exit(f"--color '{spec}': use a preset ({', '.join(COLOR_PRESETS)}) "
                     "or name=h_lo,s_lo,v_lo,h_hi,s_hi,v_hi")
        return cls(name.strip(), *nums)


@dataclass
class ColorModel:
    """
    A colour learned from example pixels, in OpenCV's 8-bit Lab space
    (L = brightness 0-255; a, b = colour, 128 = neutral grey).

    It holds one cluster per example box, so different shades of the same
    tape (a faded strip, one in shadow) are each covered tightly. A pixel
    matches if its colour (a, b) is within `tolerance` standard deviations of
    ANY cluster (an ellipse fitted to that box's pixels), and its brightness L
    is within that cluster's range and within [l_min, l_max].

    Raise `tolerance` to catch more of the tape; lower it if other things
    start to match.
    """
    name: str
    clusters: list            # dicts: a, b, cov_aa, cov_ab, cov_bb, l_lo, l_hi
    tolerance: float = 3.0
    l_min: int = 0
    l_max: int = 255

    def mask(self, frame):
        lab = frame.lab
        A = lab[..., 1].astype(np.float32)
        B = lab[..., 2].astype(np.float32)
        L = lab[..., 0]
        t2 = self.tolerance ** 2
        out = np.zeros(L.shape, bool)
        for c in self.clusters:
            det = c["cov_aa"] * c["cov_bb"] - c["cov_ab"] ** 2
            ia, ib, iab = c["cov_bb"] / det, c["cov_aa"] / det, -c["cov_ab"] / det
            da, db = A - c["a"], B - c["b"]
            out |= ((ia * da * da + 2 * iab * da * db + ib * db * db) <= t2) & \
                   (L >= max(c["l_lo"], self.l_min)) & (L <= min(c["l_hi"], self.l_max))
        return out.astype(np.uint8) * 255

    def display_bgr(self):
        # The colour itself, brightened so it stands out as a drawing colour
        a = np.mean([c["a"] for c in self.clusters]) - 128
        b = np.mean([c["b"] for c in self.clusters]) - 128
        n = math.hypot(a, b)
        boost = 1.0 if n < 1e-3 else max(1.0, 45 / n)
        lab = np.uint8([[[170, np.clip(128 + a * boost, 0, 255), np.clip(128 + b * boost, 0, 255)]]])
        return tuple(int(v) for v in cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)[0, 0])

    def describe(self):
        parts = [f"(a {c['a']:.0f}, b {c['b']:.0f}, L {c['l_lo']}-{c['l_hi']})" for c in self.clusters]
        return f"Lab colour, {len(self.clusters)} shade(s) {' '.join(parts)}, tolerance {self.tolerance:.1f}"

    # Sliders: tolerance in tenths, plus overall brightness limits
    def sliders(self):
        return [("tolerance_x10", 100), ("l_min", 255), ("l_max", 255)]

    def get(self, key):
        return int(round(self.tolerance * 10)) if key == "tolerance_x10" else getattr(self, key)

    def set(self, key, value):
        if key == "tolerance_x10":
            self.tolerance = max(0.1, value / 10.0)
        else:
            setattr(self, key, value)

    def to_dict(self):
        r = lambda v: round(float(v), 4)
        return {"type": "lab", "name": self.name, "tolerance": self.tolerance,
                "l_min": self.l_min, "l_max": self.l_max,
                "clusters": [{k: (int(v) if k in ("l_lo", "l_hi") else r(v)) for k, v in c.items()}
                             for c in self.clusters]}

    @classmethod
    def from_dict(cls, d):
        clusters = d.get("clusters") or [{k: d[k] for k in ("a", "b", "cov_aa", "cov_ab",
                                                             "cov_bb", "l_lo", "l_hi")}]
        return cls(d["name"], clusters, float(d.get("tolerance", 3.0)),
                   int(d.get("l_min", 0)), int(d.get("l_max", 255)))


def _slider_get(color, key):
    return color.get(key) if hasattr(color, "get") else getattr(color, key)


def _slider_set(color, key, value):
    if hasattr(color, "set"):
        color.set(key, value)
    else:
        setattr(color, key, value)


def save_color(color, path):
    with open(path, "w") as f:
        json.dump(color.to_dict(), f, indent=2)


def load_color(path):
    """Load a ColorRange or ColorModel saved by --pick-color / --tune."""
    with open(path) as f:
        d = json.load(f)
    d.setdefault("name", os.path.splitext(os.path.basename(path))[0])
    return ColorModel.from_dict(d) if d.get("type") == "lab" else ColorRange.from_dict(d)


# Older files and code may call ColorRange.load / .save
ColorRange.load = staticmethod(load_color)
ColorRange.save = save_color
ColorModel.load = staticmethod(load_color)
ColorModel.save = save_color


@dataclass
class ColorBlob:
    color: str
    index: int                # 0 = largest blob of this colour in the frame
    center: np.ndarray        # (x, y) centroid in pixels
    angle_deg: float          # long-axis direction, (-90, 90], CCW positive
    length_px: float          # long side of the minimum-area rectangle
    width_px: float           # short side
    area_px: float            # area enclosed by the blob's outline
    contour: np.ndarray = field(repr=False, default=None)
    box: np.ndarray = field(repr=False, default=None)   # 4x2 rotated rectangle

    @property
    def elongation(self):
        return self.length_px / max(self.width_px, 1e-6)


def track_color(image_bgr, color, min_area=200, max_blobs=None, kernel=5,
                bridge=None, scale=1.0, prepared=None):
    """
    Find regions of one colour.

    image_bgr : BGR image (ideally the undistorted frame)
    color     : ColorRange or ColorModel
    min_area  : ignore blobs enclosing fewer than this many pixels (full-size px)
    max_blobs : keep only the N largest (None = all)
    kernel    : speck-removal filter size in full-size px (0 = off)
    bridge    : close gaps up to about this many full-size px, joining pieces
                of torn or overlapping tape into one blob (default = kernel).
                A tape outline that becomes closed is reported as the whole
                shape: its centre is the shape's centre, its area the area inside.
    scale     : process at this fraction of full size (0.5 is several times
                faster and plenty for tape); results are in full-size pixels
    prepared  : a PreparedFrame to share between colours (must match `scale`)

    Returns (blobs sorted largest first, binary mask at the processing scale).
    """
    frame = prepared if prepared is not None else PreparedFrame(image_bgr, scale)
    scale = frame.scale
    mask = color.mask(frame)

    def ellipse(px):
        k = max(1, int(round(px * scale)))
        return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)) if k > 1 else None

    k_open = ellipse(kernel or 0)
    k_close = ellipse(kernel if bridge is None else bridge)
    if k_open is not None:
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k_open)     # remove specks
    if k_close is not None:
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k_close)   # bridge gaps

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    inv = 1.0 / scale
    blobs = []
    for c in contours:
        if cv2.contourArea(c) * inv * inv < min_area:
            continue
        # Back to full-size pixel coordinates (+0.5 offsets keep pixel centres aligned)
        c = ((c.astype(np.float64) + 0.5) * inv - 0.5).astype(np.int32) if scale != 1.0 else c
        m = cv2.moments(c)
        if m["m00"] <= 0:
            continue
        center = np.array([m["m10"] / m["m00"], m["m01"] / m["m00"]])
        # Principal axis from second moments (image coords, y down) -> flip for CCW
        theta = 0.5 * math.atan2(2 * m["mu11"], m["mu20"] - m["mu02"])
        angle = -math.degrees(theta)
        angle = (angle + 90.0) % 180.0 - 90.0          # -> [-90, 90)
        if angle == -90.0:
            angle = 90.0                                 # -> (-90, 90]
        rect = cv2.minAreaRect(c)
        length, width = max(rect[1]), min(rect[1])
        blobs.append(ColorBlob(color.name, 0, center, angle, length, width,
                               float(m["m00"]), c, cv2.boxPoints(rect)))

    blobs.sort(key=lambda b: -b.area_px)
    if max_blobs:
        blobs = blobs[:max_blobs]
    for i, b in enumerate(blobs):
        b.index = i
    return blobs, mask


def _learn_cluster(lab, bg, min_contrast, l_margin):
    """One colour cluster from the Lab pixels of one example box."""
    # 1. Drop background-looking pixels: far from the image's median colour
    #    (brightness counts half, so shading on the floor isn't mistaken for tape)
    d = np.sqrt((0.5 * (lab[:, 0] - bg[0])) ** 2 + (lab[:, 1] - bg[1]) ** 2 +
                (lab[:, 2] - bg[2]) ** 2)
    fg = d > min_contrast
    if fg.sum() >= max(50, 0.02 * len(lab)):
        # Keep the clearly-coloured core: edge pixels blend with the floor
        core = d >= max(min_contrast, 0.6 * np.percentile(d[fg], 90))
        lab = lab[core if core.sum() >= 50 else fg]

    # 2. Main colour in the box: start at the median colour, keep pixels near it
    ab = lab[:, 1:]
    center = np.median(ab, axis=0)
    for _ in range(3):
        near = np.linalg.norm(ab - center, axis=1) <= 10
        if near.sum() < 20:
            break
        center = np.median(ab[near], axis=0)
    sel = lab[np.linalg.norm(ab - center, axis=1) <= 10]
    if len(sel) < 20:
        sel = lab

    cov = np.cov(sel[:, 1:].T) + np.eye(2) * 1.5 ** 2   # floor on the spread (noise)
    mean = sel[:, 1:].mean(axis=0)
    L = sel[:, 0]
    return {"a": float(mean[0]), "b": float(mean[1]), "cov_aa": float(cov[0, 0]),
            "cov_ab": float(cov[0, 1]), "cov_bb": float(cov[1, 1]),
            "l_lo": int(max(0, np.percentile(L, 2) - l_margin)),
            "l_hi": int(min(255, np.percentile(L, 98) + l_margin))}


def pick_color(image_bgr, rects, name="color", min_contrast=18.0, l_margin=50,
               tolerance=3.0):
    """
    Learn a ColorModel from example regions of an image.

    rects : list of (x, y, w, h) boxes over the colour you want, one per
            example. They can be rough - a box drawn around a whole tape square
            is fine: inside each box, pixels that look like the background (the
            image's most common colour, usually the floor) and the blended
            pixels along the tape's edges are ignored. Each box becomes its own
            shade, so box every differently-lit or faded piece of the tape.
    """
    lab_img = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2LAB).astype(np.float64)
    boxes = [(x, y, w, h) for x, y, w, h in rects if w > 0 and h > 0]
    if not boxes:
        raise ValueError("no pixels selected")
    bg = np.median(lab_img.reshape(-1, 3)[::7], axis=0)
    clusters = [_learn_cluster(lab_img[y:y + h, x:x + w].reshape(-1, 3), bg,
                               min_contrast, l_margin) for x, y, w, h in boxes]
    return ColorModel(name, clusters, tolerance)


def interactive_pick(image_bgr, name):
    """Let the user drag boxes over the colour; returns a ColorModel."""
    title = f"pick '{name}': drag a box over the colour, ENTER to add it; ESC when done"
    print(title)
    view, scale = image_bgr, 1.0
    if image_bgr.shape[1] > 1600:  # keep the picker window on screen
        scale = 1600 / image_bgr.shape[1]
        view = cv2.resize(image_bgr, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    rects = cv2.selectROIs(title, view, showCrosshair=False)
    cv2.destroyWindow(title)
    rects = [tuple(int(round(v / scale)) for v in r) for r in np.asarray(rects).reshape(-1, 4)]
    if not rects:
        sys.exit("No region selected; nothing to track.")
    return pick_color(image_bgr, rects, name)


class ColorTuner:
    """Sliders for one colour, plus a window showing what it matches."""

    def __init__(self, color):
        self.color = color
        self.win = f"tune '{color.name}' (S = save)"
        cv2.namedWindow(self.win, cv2.WINDOW_NORMAL)
        for key, top in color.sliders():
            cv2.createTrackbar(key, self.win, int(_slider_get(color, key)), top, lambda _v: None)

    def update(self, mask):
        for key, _ in self.color.sliders():
            _slider_set(self.color, key, cv2.getTrackbarPos(key, self.win))
        cv2.imshow(self.win, mask)

    def save(self):
        path = f"{self.color.name}.json"
        save_color(self.color, path)
        print(f"Saved {self.color.name}: {self.color.describe()} -> {path}")


# --------------------------------------------------------------------------- #
# 6. Output: drawing and logging
# --------------------------------------------------------------------------- #
def put_label(img, label, x_left, y_top, y_bottom, scale, center_at=None):
    """White text on a dark box, kept inside the image: above the object if
    there's room, otherwise below it. With center_at=(x, y), the label is
    centred just below that point instead."""
    font, fs, thick = cv2.FONT_HERSHEY_SIMPLEX, 0.6 * scale, max(1, scale)
    (tw, th), base = cv2.getTextSize(label, font, fs, thick)
    pad = 4 * scale
    if center_at is not None:
        x_left = center_at[0] - tw / 2
    x = int(np.clip(x_left, pad, img.shape[1] - tw - pad))
    if center_at is not None:
        y = int(center_at[1]) + 14 * scale + th
    else:
        y = int(y_top) - 8 * scale - base
    if y - th - pad < 0:
        y = int(y_bottom) + th + 8 * scale + pad
    y = int(min(y, img.shape[0] - base - pad))
    cv2.rectangle(img, (x - pad, y - th - pad), (x + tw + pad, y + base + pad), (30, 30, 30), -1)
    cv2.putText(img, label, (x, y), font, fs, (255, 255, 255), thick, cv2.LINE_AA)


def draw_tag(img, tag_id, track):
    m = track.measurement
    scale = max(1, img.shape[1] // 960)
    cv2.polylines(img, [m.corners.astype(np.int32)], True, (0, 255, 0), 2 * scale)
    cv2.circle(img, tuple(m.corners[0].astype(int)), 5 * scale, (0, 0, 255), -1)  # tag's top-left

    cx, cy = track.center
    cv2.circle(img, (int(cx), int(cy)), 4 * scale, (255, 0, 255), -1)
    # Heading arrow along the tag's x-axis (undo the y-flip for drawing)
    length = 0.75 * m.size_px
    rad = math.radians(track.angle_deg)
    tip = (int(cx + length * math.cos(rad)), int(cy - length * math.sin(rad)))
    cv2.arrowedLine(img, (int(cx), int(cy)), tip, (255, 128, 0), 2 * scale, tipLength=0.25)

    label = f"id {tag_id}  ({cx:.1f}, {cy:.1f}) px  {track.angle_deg:+.1f} deg"
    put_label(img, label, m.corners[:, 0].min(), m.corners[:, 1].min(),
              m.corners[:, 1].max(), scale)


def draw_blob(img, blob, color_bgr):
    scale = max(1, img.shape[1] // 960)
    # Outline: dark halo + the colour itself, so it shows on the tape and the floor
    cv2.drawContours(img, [blob.contour], -1, (0, 0, 0), 5 * scale)
    cv2.drawContours(img, [blob.contour], -1, color_bgr, 2 * scale)
    cx, cy = blob.center
    if blob.elongation > 1.5:   # axis line only where the angle means something
        rad, half = math.radians(blob.angle_deg), blob.length_px / 2
        d = np.array([math.cos(rad), -math.sin(rad)]) * half
        p0, p1 = (blob.center - d).astype(int), (blob.center + d).astype(int)
        cv2.line(img, tuple(p0), tuple(p1), (0, 0, 0), 4 * scale)
        cv2.line(img, tuple(p0), tuple(p1), (255, 255, 255), 2 * scale)
    cv2.circle(img, (int(cx), int(cy)), 6 * scale, (0, 0, 0), -1)
    cv2.circle(img, (int(cx), int(cy)), 4 * scale, (255, 255, 255), -1)
    if blob.elongation > 1.5:
        label = f"{blob.color}#{blob.index}  ({cx:.1f}, {cy:.1f}) px  {blob.angle_deg:+.1f} deg"
        put_label(img, label, blob.box[:, 0].min(), blob.box[:, 1].min(),
                  blob.box[:, 1].max(), scale)
    else:
        # Roundish/square shape: no meaningful direction, short label under the centre
        label = f"{blob.color}#{blob.index} ({cx:.0f}, {cy:.0f})"
        put_label(img, label, 0, 0, 0, scale, center_at=(cx, cy))


class CsvLogger:
    FIELDS = ["time_s", "frame", "kind", "id", "x_px", "y_px", "angle_deg",
              "raw_x_px", "raw_y_px", "raw_angle_deg", "size_px",
              "length_px", "width_px", "area_px"]

    def __init__(self, path):
        self.f = open(path, "w", newline="") if path else None
        if self.f:
            self.w = csv.DictWriter(self.f, fieldnames=self.FIELDS)
            self.w.writeheader()

    def log_tag(self, t, frame_no, tag_id, track):
        if not self.f:
            return
        m = track.measurement
        self.w.writerow({"time_s": f"{t:.4f}", "frame": frame_no, "kind": "tag", "id": tag_id,
                         "x_px": f"{track.center[0]:.2f}", "y_px": f"{track.center[1]:.2f}",
                         "angle_deg": f"{track.angle_deg:.2f}",
                         "raw_x_px": f"{m.center[0]:.2f}", "raw_y_px": f"{m.center[1]:.2f}",
                         "raw_angle_deg": f"{m.angle_deg:.2f}", "size_px": f"{m.size_px:.1f}"})

    def log_blob(self, t, frame_no, b):
        if not self.f:
            return
        self.w.writerow({"time_s": f"{t:.4f}", "frame": frame_no, "kind": f"color:{b.color}",
                         "id": b.index, "x_px": f"{b.center[0]:.2f}", "y_px": f"{b.center[1]:.2f}",
                         "angle_deg": f"{b.angle_deg:.2f}", "length_px": f"{b.length_px:.1f}",
                         "width_px": f"{b.width_px:.1f}", "area_px": f"{b.area_px:.0f}"})

    def close(self):
        if self.f:
            self.f.close()


# --------------------------------------------------------------------------- #
# 7. Frame source + main loop
# --------------------------------------------------------------------------- #
def open_source(args):
    """Yields (frame, timestamp_seconds). Camera index, video file, or image."""
    src = args.source
    if os.path.splitext(src)[1].lower() in IMAGE_EXTS:
        img = cv2.imread(src)
        if img is None:
            sys.exit(f"Could not read image: {src}")
        yield img, 0.0
        return

    cap = cv2.VideoCapture(int(src) if src.isdigit() else src)
    if not cap.isOpened():
        sys.exit(f"Could not open source: {src}")
    is_camera = src.isdigit()
    if is_camera:
        if args.mjpg:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        if args.width and args.height:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    start, n = time.monotonic(), 0
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            # Live: wall-clock time. File: time from the frame count.
            yield frame, (time.monotonic() - start) if is_camera else n / fps
            n += 1
    finally:
        cap.release()


def size_arg(text, reference):
    """'70' -> 70 pixels; '2.5%' -> 2.5% of `reference` (frame width or area)."""
    text = str(text).strip()
    try:
        if text.endswith("%"):
            return float(text[:-1]) / 100.0 * reference
        return float(text)
    except ValueError:
        sys.exit(f"Bad size '{text}': use a number of pixels or a percentage like 2.5%")


def main():
    p = argparse.ArgumentParser(description="AprilTag + colour tracking with a calibrated camera")
    p.add_argument("--calib", required=True, help="calibration .yaml from calibrate_camera.py")
    p.add_argument("--source", default="0", help="camera index, video file, or image file")
    p.add_argument("--family", default="36h11", choices=TAG_FAMILIES, help="tag family")
    p.add_argument("--no-tags", action="store_true", help="skip AprilTag detection")
    p.add_argument("--smoothing", type=float, default=0.5,
                   help="tag smoothing: 0 = raw, up to 0.99 = heavier (default 0.5)")
    p.add_argument("--alpha", type=float, default=0.0,
                   help="undistortion: 0 = crop black borders, 1 = keep full view")

    g = p.add_argument_group("colour tracking")
    g.add_argument("--color", action="append", default=[], metavar="SPEC",
                   help=f"preset ({', '.join(COLOR_PRESETS)}), or name=preset, or "
                        "name=h_lo,s_lo,v_lo,h_hi,s_hi,v_hi. Repeatable.")
    g.add_argument("--color-file", action="append", default=[], metavar="JSON",
                   help="colour range saved by --pick-color or --tune. Repeatable.")
    g.add_argument("--pick-color", metavar="NAME",
                   help="drag boxes over a colour in the first frame; saves NAME.json")
    g.add_argument("--tune", action="store_true",
                   help="sliders to adjust the first colour live (S saves it)")
    g.add_argument("--min-area", default="200",
                   help="ignore colour blobs enclosing less than this: pixels, or a "
                        "percentage of the frame area like 0.3%% (default 200)")
    g.add_argument("--max-blobs", type=int, default=None,
                   help="keep only the N largest blobs per colour")
    g.add_argument("--kernel", default="5",
                   help="speck-removal filter size: pixels, or %% of frame width (default 5; 0 = off)")
    g.add_argument("--bridge", default=None,
                   help="join pieces of tape separated by gaps up to about this size: pixels, "
                        "or %% of frame width like 2.5%% (default = --kernel). About 2.5x the "
                        "tape width closes tape outlines such as squares into whole shapes.")
    g.add_argument("--color-scale", type=float, default=None,
                   help="process colours at this fraction of full size; results stay in "
                        "full-size pixels (default: 0.5 if the frame is wider than 1280 px, else 1)")
    g.add_argument("--show-mask", action="store_true",
                   help="show each colour's mask in its own window")

    p.add_argument("--csv", help="write measurements to this CSV file")
    p.add_argument("--save", help="save the annotated output (image, or video for video input)")
    p.add_argument("--no-display", action="store_true", help="don't open a window")
    p.add_argument("--width", type=int, help="camera width, e.g. 1920")
    p.add_argument("--height", type=int, help="camera height, e.g. 1080")
    p.add_argument("--mjpg", action="store_true", help="request MJPG from the camera")
    p.add_argument("--flip", action="store_true",
                   help="mirror frames left-right first (if the camera image is mirrored; "
                        "tags can't be decoded in a mirrored image)")
    args = p.parse_args()

    colors = [ColorRange.parse(s) for s in args.color]
    colors += [load_color(f) for f in args.color_file]
    if (args.pick_color or args.tune) and args.no_display:
        sys.exit("--pick-color and --tune need a display window.")

    cam = CameraModel(args.calib, args.alpha)
    detector = None if args.no_tags else TagDetector(args.family)
    tracker = TagTracker(smoothing=args.smoothing)
    logger = CsvLogger(args.csv)
    is_image = os.path.splitext(args.source)[1].lower() in IMAGE_EXTS
    writer, paused, frame_no, tuner = None, False, 0, None

    try:
        for frame, t in open_source(args):
            if args.flip:
                frame = cv2.flip(frame, 1)  # undo a mirrored camera picture
            if frame_no == 0:
                cam.check_frame(frame)

            view = cam.undistort(frame)

            if frame_no == 0 and args.pick_color:
                picked = interactive_pick(view, args.pick_color)
                save_color(picked, f"{picked.name}.json")
                print(f"Picked {picked.name}: {picked.describe()} -> {picked.name}.json")
                colors.insert(0, picked)
            if frame_no == 0 and args.tune:
                if not colors:
                    sys.exit("--tune needs a colour: add --color, --color-file or --pick-color.")
                tuner = ColorTuner(colors[0])

            # --- AprilTags
            visible = {}
            if detector is not None:
                measurements = [measure_tag(i, c) for i, c in detector.detect(view)]
                visible = tracker.update(measurements, t) if not is_image else {
                    m.tag_id: TrackState(m.center, m.angle_deg, t, m) for m in measurements}

            # --- Colours (measured before anything is drawn on the frame)
            cscale = args.color_scale or (0.5 if view.shape[1] > 1280 else 1.0)
            prepared = PreparedFrame(view, cscale) if colors else None
            color_results = []
            for cr in colors:
                h_v, w_v = view.shape[:2]
                blobs, mask = track_color(
                    view, cr, size_arg(args.min_area, w_v * h_v), args.max_blobs,
                    size_arg(args.kernel, w_v),
                    None if args.bridge is None else size_arg(args.bridge, w_v),
                    prepared=prepared)
                color_results.append((cr, blobs, mask))

            # --- Draw, log, print
            for tag_id, track in sorted(visible.items()):
                draw_tag(view, tag_id, track)
                logger.log_tag(t, frame_no, tag_id, track)
                if is_image:
                    print(f"tag {tag_id}: x={track.center[0]:.2f} px  "
                          f"y={track.center[1]:.2f} px  rotation={track.angle_deg:+.2f} deg")
            if is_image and detector is not None and not visible:
                print("No tags found.")

            for cr, blobs, mask in color_results:
                bgr = cr.display_bgr()
                for b in blobs:
                    draw_blob(view, b, bgr)
                    logger.log_blob(t, frame_no, b)
                    if is_image:
                        print(f"{b.color}#{b.index}: x={b.center[0]:.2f} px  y={b.center[1]:.2f} px  "
                              f"angle={b.angle_deg:+.2f} deg  length={b.length_px:.1f} px  "
                              f"width={b.width_px:.1f} px  area={b.area_px:.0f} px")
                if is_image and not blobs:
                    print(f"{cr.name}: no blobs found.")
                if args.show_mask and not args.no_display:
                    cv2.imshow(f"mask: {cr.name}",
                               cv2.resize(mask, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_NEAREST))
                if tuner is not None and cr is tuner.color:
                    tuner.update(mask)

            if args.save:
                if is_image:
                    cv2.imwrite(args.save, view)
                else:
                    if writer is None:
                        h, w = view.shape[:2]
                        writer = cv2.VideoWriter(args.save, cv2.VideoWriter_fourcc(*"mp4v"), 30, (w, h))
                    writer.write(view)

            if not args.no_display:
                cv2.imshow("apriltag tracking", view)
                key = cv2.waitKey(0 if is_image and tuner is None else 1) & 0xFF
                while paused and key not in (ord(" "), ord("q"), 27):
                    key = cv2.waitKey(50) & 0xFF
                if key in (ord("q"), 27):
                    break
                if key == ord(" "):
                    paused = not paused
                if key == ord("s") and tuner is not None:
                    tuner.save()
            frame_no += 1
    finally:
        logger.close()
        if writer is not None:
            writer.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()