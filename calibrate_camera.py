#!/usr/bin/env python3
"""
Camera calibration with OpenCV using a chessboard pattern.

Workflow
--------
1. Print a chessboard and measure one square's size.
2. Check that your photos are detected and that the board size is right:
       python calibrate_camera.py detect --images "calib_images/*.jpg" --debug-dir debug
   This prints the board size OpenCV actually sees (use it for --cols/--rows)
   and writes annotated images to ./debug so you can see what went wrong.
3. Capture 15-30 photos from different angles/distances, covering the whole
   frame (corners and edges too). Use your own photos, or:
       python calibrate_camera.py capture --camera 0 --out calib_images
   (SPACE = save frame when the board is detected, Q/ESC = quit)
   To calibrate at a specific resolution, capture at that resolution:
       python calibrate_camera.py capture --width 1920 --height 1080 --mjpg \
           --out calib_1080p
   A calibration only applies to the resolution (and zoom/focus) it was made at.
4. Calibrate:
       python calibrate_camera.py calibrate --images "calib_images/*.jpg" \
           --cols 9 --rows 6 --square 25.0 --output calibration.yaml
5. Check the result by undistorting an image:
       python calibrate_camera.py undistort --calib calibration.yaml \
           --input some_photo.jpg --output some_photo_undistorted.jpg

Notes
-----
* --cols / --rows are the number of INNER corners (where four squares meet),
  i.e. squares minus one. A board of 10 x 7 squares is --cols 9 --rows 6.
  Getting this wrong is the #1 reason the board "isn't detected".
* Use a board with one even and one odd count (e.g. 9 x 6) so its orientation
  is unambiguous.
* --square is the edge length of one square in whatever unit you want the
  translation vectors in (mm is common). The intrinsics don't depend on it.
* A mean reprojection error below ~0.5 px is good; above ~1 px usually means
  blurry images, bad detections, or too little variety in board poses.
"""

import argparse
import glob
import os
import sys

import cv2
import numpy as np

SUBPIX_CRITERIA = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.001)
CLASSIC_FLAGS = (cv2.CALIB_CB_ADAPTIVE_THRESH
                 + cv2.CALIB_CB_NORMALIZE_IMAGE
                 + cv2.CALIB_CB_FAST_CHECK)
SB_FLAGS = cv2.CALIB_CB_NORMALIZE_IMAGE + cv2.CALIB_CB_EXHAUSTIVE

# Detection runs on a copy downscaled to this size (longest side). The classic
# detector gets extremely slow, and less reliable, on 12+ megapixel photos.
DEFAULT_MAX_DIM = 1600
CLASSIC_MAX_DIM = 640


# --------------------------------------------------------------------------- #
# Detection
# --------------------------------------------------------------------------- #
def make_object_points(cols, rows, square):
    """3D coordinates of the chessboard corners in the board's own frame (z=0)."""
    objp = np.zeros((rows * cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square
    return objp


def to_gray(img):
    return img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


def downscale(gray, max_dim):
    scale = min(1.0, max_dim / max(gray.shape[:2]))
    if scale == 1.0:
        return gray, 1.0
    small = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    return small, scale


def subpix_window(corners, cols):
    """Pick a cornerSubPix half-window that stays inside one square."""
    pts = corners.reshape(-1, 2)
    spacing = np.median(np.linalg.norm(np.diff(pts, axis=0)[: cols - 1], axis=1))
    half = int(np.clip(spacing * 0.3, 3, 15))
    return (half, half)


def detect_board(img, pattern_size, max_dim=DEFAULT_MAX_DIM):
    """
    Find chessboard corners robustly.

    Tries, on a downscaled copy:
      1. findChessboardCornersSB (sector-based; handles blur, noise, uneven
         lighting and boards with no white margin much better)
      2. classic findChessboardCorners
      3. both again after local contrast equalisation (CLAHE), for glare/shadows
    then maps the corners back and refines them on the full-resolution image.

    Returns (corners as float32 Nx1x2, method name) or (None, None).
    """
    gray = to_gray(img)
    clahe = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8))

    def sb(g):
        return cv2.findChessboardCornersSB(g, pattern_size, SB_FLAGS)

    def classic(g):
        return cv2.findChessboardCorners(g, pattern_size, CLASSIC_FLAGS)

    # The classic detector can take 10-20 s to *give up* on a noisy image
    # above ~1000 px, so it only ever runs on a small copy.
    classic_dim = min(max_dim, CLASSIC_MAX_DIM)
    attempts = [
        ("SB", max_dim, False, sb),
        ("classic", classic_dim, False, classic),
        ("SB+CLAHE", max_dim, True, sb),
        ("classic+CLAHE", classic_dim, True, classic),
    ]
    for name, dim, equalise, fn in attempts:
        g, scale = downscale(gray, dim)
        if equalise:
            g = clahe.apply(g)
        found, corners = fn(g)
        if found and corners is not None:
            corners = corners.reshape(-1, 1, 2).astype(np.float32) / scale
            win = subpix_window(corners, pattern_size[0])
            corners = cv2.cornerSubPix(gray, corners, win, (-1, -1), SUBPIX_CRITERIA)
            return corners, name
    return None, None


def guess_board_size(img, max_dim=DEFAULT_MAX_DIM):
    """
    Ask OpenCV how many inner corners the visible board has, regardless of
    what the user typed. Returns (cols, rows) or None.
    """
    small, _ = downscale(to_gray(img), max_dim)
    for g in (small, cv2.createCLAHE(3.0, (8, 8)).apply(small)):
        found, corners, meta = cv2.findChessboardCornersSBWithMeta(
            g, (3, 3), SB_FLAGS + cv2.CALIB_CB_LARGER)
        if found and meta is not None:
            rows, cols = meta.shape[:2]
            return (max(cols, rows), min(cols, rows))
    return None


def draw_debug(img, pattern_size, corners, label):
    vis = img.copy() if img.ndim == 3 else cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    if corners is not None:
        cv2.drawChessboardCorners(vis, pattern_size, corners, True)
    thickness = max(2, vis.shape[1] // 600)
    cv2.putText(vis, label, (20, 30 * thickness), cv2.FONT_HERSHEY_SIMPLEX,
                thickness * 0.7, (0, 255, 0) if corners is not None else (0, 0, 255),
                thickness)
    return vis


# --------------------------------------------------------------------------- #
# Calibration file I/O
# --------------------------------------------------------------------------- #
def save_calibration(path, K, dist, image_size, rms, per_view_errors):
    fs = cv2.FileStorage(path, cv2.FILE_STORAGE_WRITE)
    fs.write("image_width", int(image_size[0]))
    fs.write("image_height", int(image_size[1]))
    fs.write("camera_matrix", K)
    fs.write("distortion_coefficients", dist)
    fs.write("rms_reprojection_error", float(rms))
    fs.write("per_view_errors", np.asarray(per_view_errors, dtype=np.float64))
    fs.release()


def load_calibration(path):
    fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
    if not fs.isOpened():
        sys.exit(f"Could not open calibration file: {path}")
    K = fs.getNode("camera_matrix").mat()
    dist = fs.getNode("distortion_coefficients").mat()
    size = (int(fs.getNode("image_width").real()),
            int(fs.getNode("image_height").real()))
    fs.release()
    return K, dist, size


def parse_size(text):
    try:
        w, h = (int(v) for v in text.lower().split("x"))
        return (w, h)
    except ValueError:
        sys.exit(f"--resize must look like 1440x1080, got: {text}")


def resize_keeping_aspect(img, target, path):
    """
    Scale an image to exactly `target` (w, h). Refuses if that would change the
    aspect ratio: squashing a 4:3 photo into 16:9 changes the geometry, and the
    calibration would describe a camera that doesn't exist.
    """
    h, w = img.shape[:2]
    tw, th = target
    if abs(w / h - tw / th) > 0.01:
        sys.exit(
            f"{os.path.basename(path)} is {w}x{h} (aspect {w / h:.3f}) but --resize "
            f"{tw}x{th} has aspect {tw / th:.3f}.\n"
            "Resizing can't turn a photo into a different aspect ratio without "
            "distorting it. Capture real frames at that resolution instead "
            "(e.g. `capture --width 1920 --height 1080`), or resize to a size "
            f"with the same shape, e.g. {round(th * w / h)}x{th}.")
    if (w, h) == (tw, th):
        return img
    interp = cv2.INTER_AREA if tw < w else cv2.INTER_CUBIC
    return cv2.resize(img, (tw, th), interpolation=interp)


def list_images(pattern):
    paths = sorted(glob.glob(pattern))
    if not paths:
        sys.exit(f"No images matched: {pattern}\n"
                 "(Quote the pattern so your shell doesn't expand it, e.g. \"imgs/*.jpg\".)")
    return paths


# --------------------------------------------------------------------------- #
# Commands
# --------------------------------------------------------------------------- #
def cmd_detect(args):
    """Diagnose detection: per-image result, detected board size, debug images."""
    pattern = (args.cols, args.rows)
    paths = list_images(args.images)
    if args.debug_dir:
        os.makedirs(args.debug_dir, exist_ok=True)

    ok, sizes = 0, {}
    for path in paths:
        img = cv2.imread(path)
        if img is None:
            print(f"[unreadable] {path}")
            continue
        if args.flip:
            img = cv2.flip(img, 1)
        corners, method = detect_board(img, pattern, args.max_dim)
        if corners is not None:
            ok += 1
            label = f"found {pattern[0]}x{pattern[1]} ({method})"
        else:
            guess = guess_board_size(img, args.max_dim)
            if guess:
                sizes[guess] = sizes.get(guess, 0) + 1
                label = f"NOT FOUND as {pattern[0]}x{pattern[1]}; board looks like {guess[0]}x{guess[1]}"
            else:
                label = "NOT FOUND (no chessboard visible to OpenCV)"
        print(f"{'[ ok ]' if corners is not None else '[FAIL]'} {os.path.basename(path)}: {label}")

        if args.debug_dir:
            out = os.path.join(args.debug_dir, os.path.splitext(os.path.basename(path))[0] + "_debug.jpg")
            cv2.imwrite(out, draw_debug(img, pattern, corners, label))

    print(f"\nDetected in {ok}/{len(paths)} images with --cols {args.cols} --rows {args.rows}.")
    if sizes:
        (c, r), n = max(sizes.items(), key=lambda kv: kv[1])
        print(f"Failed images mostly show a {c}x{r} inner-corner board ({n} images).")
        print(f"Try: --cols {c} --rows {r}")
    if ok < len(paths):
        print("\nIf no size was suggested for an image, OpenCV can't see a board in it. "
              "Common causes: part of the board is cut off by the frame edge, "
              "strong glare, motion/focus blur, or the board is very small in the shot.")
    if args.debug_dir:
        print(f"Annotated images written to {args.debug_dir}/")


def cmd_capture(args):
    """Grab calibration frames from a live camera."""
    os.makedirs(args.out, exist_ok=True)
    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        sys.exit(f"Could not open camera {args.camera}")

    if args.mjpg:
        # Many USB webcams only deliver 1080p at a usable frame rate in MJPG mode
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    if args.width and args.height:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)

    # The camera may silently pick a different mode, so check a real frame
    ok, frame = cap.read()
    if not ok:
        sys.exit("Could not read a frame from the camera.")
    actual = (frame.shape[1], frame.shape[0])
    print(f"Camera is delivering {actual[0]}x{actual[1]}")
    if args.width and args.height and actual != (args.width, args.height):
        cap.release()
        sys.exit(f"Requested {args.width}x{args.height} but the camera gave "
                 f"{actual[0]}x{actual[1]}. Try adding --mjpg, or check which "
                 "resolutions your camera supports.")

    # Don't mix resolutions in one folder: calibration needs them all the same
    for old in glob.glob(os.path.join(args.out, "*.jpg")):
        im = cv2.imread(old)
        if im is not None and (im.shape[1], im.shape[0]) != actual:
            cap.release()
            sys.exit(f"{args.out}/ already has {im.shape[1]}x{im.shape[0]} images "
                     f"(e.g. {os.path.basename(old)}). Use a new --out folder "
                     f"for {actual[0]}x{actual[1]}.")
        break

    pattern = (args.cols, args.rows)
    saved = len(glob.glob(os.path.join(args.out, "*.jpg")))
    hint, frame_no = "", 0
    print("SPACE: save frame (only when board detected)   Q/ESC: quit")

    while True:
        ok, frame = cap.read()
        if not ok:
            print("Failed to read frame; stopping.")
            break
        if args.flip:
            frame = cv2.flip(frame, 1)  # undo the camera's mirroring before saving
        frame_no += 1

        # Fast check for the live preview, on a small copy
        small, scale = downscale(to_gray(frame), 800)
        found, corners = cv2.findChessboardCorners(small, pattern, CLASSIC_FLAGS)
        if not found:
            found, corners = cv2.findChessboardCornersSB(small, pattern, SB_FLAGS)
        if found:
            hint = ""
        elif frame_no % 30 == 0:  # occasionally check whether the size is wrong
            guess = guess_board_size(frame, 800)
            hint = (f"board looks like {guess[0]}x{guess[1]} - restart with "
                    f"--cols {guess[0]} --rows {guess[1]}"
                    if guess and guess != pattern else "")

        preview = frame.copy()
        if found:
            cv2.drawChessboardCorners(preview, pattern,
                                      corners.reshape(-1, 1, 2) / scale, True)
        status = f"saved: {saved}  board: {'YES' if found else 'no'}"
        cv2.putText(preview, status, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                    (0, 255, 0) if found else (0, 0, 255), 2)
        if hint:
            cv2.putText(preview, hint, (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 200, 255), 2)
        cv2.imshow("capture", preview)

        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            break
        if key == ord(" ") and found:
            path = os.path.join(args.out, f"calib_{saved:03d}.jpg")
            cv2.imwrite(path, frame)  # save the clean frame, not the preview
            saved += 1
            print(f"Saved {path}")

    cap.release()
    cv2.destroyAllWindows()
    print(f"Done. {saved} images in {args.out}")


def cmd_calibrate(args):
    paths = list_images(args.images)
    pattern = (args.cols, args.rows)
    objp = make_object_points(args.cols, args.rows, args.square)
    if args.debug_dir:
        os.makedirs(args.debug_dir, exist_ok=True)

    target = parse_size(args.resize) if args.resize else None

    obj_points, img_points, used = [], [], []
    image_size, failed_guesses = None, {}

    for path in paths:
        img = cv2.imread(path)
        if img is None:
            print(f"[skip] unreadable: {path}")
            continue
        if args.flip:
            img = cv2.flip(img, 1)

        if target:
            img = resize_keeping_aspect(img, target, path)

        size = (img.shape[1], img.shape[0])  # (width, height)
        if image_size is None:
            image_size = size
        elif size != image_size:
            print(f"[skip] size {size} != {image_size}: {path}")
            continue

        corners, method = detect_board(img, pattern, args.max_dim)
        if corners is None:
            guess = guess_board_size(img, args.max_dim)
            if guess:
                failed_guesses[guess] = failed_guesses.get(guess, 0) + 1
            extra = f" (board looks like {guess[0]}x{guess[1]})" if guess else ""
            print(f"[skip] board not found: {path}{extra}")
            continue

        obj_points.append(objp)
        img_points.append(corners)
        used.append(path)
        print(f"[ ok ] {path}  ({method})")

        if args.debug_dir:
            out = os.path.join(args.debug_dir, os.path.splitext(os.path.basename(path))[0] + "_corners.jpg")
            cv2.imwrite(out, draw_debug(img, pattern, corners, method))
        if args.show:
            cv2.imshow("corners", cv2.resize(draw_debug(img, pattern, corners, method),
                                             None, fx=0.5, fy=0.5))
            cv2.waitKey(300)

    if args.show:
        cv2.destroyAllWindows()

    if len(used) < 3:
        msg = f"Only {len(used)} usable images; need at least 3 (10+ recommended)."
        if failed_guesses:
            (c, r), _ = max(failed_guesses.items(), key=lambda kv: kv[1])
            msg += (f"\nYour board appears to have {c}x{r} inner corners, "
                    f"but you passed --cols {args.cols} --rows {args.rows}."
                    f"\nTry: --cols {c} --rows {r}")
        sys.exit(msg)

    print(f"\nCalibrating with {len(used)}/{len(paths)} images...")
    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(
        obj_points, img_points, image_size, None, None)

    # Per-image reprojection error (RMS in pixels) to spot bad images
    per_view = []
    for objp_i, imgp_i, rvec, tvec in zip(obj_points, img_points, rvecs, tvecs):
        proj, _ = cv2.projectPoints(objp_i, rvec, tvec, K, dist)
        # reshape: corner arrays are (N,1,2) in OpenCV 4 but may be (N,2) in OpenCV 5
        diff = imgp_i.reshape(-1, 2) - proj.reshape(-1, 2)
        per_view.append(float(np.sqrt(np.mean(np.sum(diff ** 2, axis=1)))))

    print("\nPer-image reprojection error (px):")
    for path, err in sorted(zip(used, per_view), key=lambda t: -t[1]):
        flag = "  <-- consider removing" if err > 1.0 else ""
        print(f"  {err:6.3f}  {os.path.basename(path)}{flag}")

    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    print(f"\nRMS reprojection error: {rms:.4f} px")
    print(f"Image size: {image_size[0]} x {image_size[1]}")
    print(f"fx={fx:.2f}  fy={fy:.2f}  cx={cx:.2f}  cy={cy:.2f}")
    print("Camera matrix:\n", K)
    print("Distortion (k1 k2 p1 p2 k3):\n", dist.ravel())

    save_calibration(args.output, K, dist, image_size, rms, per_view)
    print(f"\nSaved calibration to {args.output}")


def cmd_undistort(args):
    K, dist, calib_size = load_calibration(args.calib)
    img = cv2.imread(args.input)
    if img is None:
        sys.exit(f"Could not read image: {args.input}")
    if args.flip:
        img = cv2.flip(img, 1)

    h, w = img.shape[:2]
    if (w, h) != calib_size:
        print(f"Warning: image is {w}x{h} but calibration was done at "
              f"{calib_size[0]}x{calib_size[1]}; results will be wrong "
              "unless the camera matrix is rescaled.")

    # alpha=0 -> crop to valid pixels only; alpha=1 -> keep all source pixels
    new_K, roi = cv2.getOptimalNewCameraMatrix(K, dist, (w, h), args.alpha, (w, h))
    out = cv2.undistort(img, K, dist, None, new_K)

    if args.crop:
        x, y, rw, rh = roi
        if rw > 0 and rh > 0:
            out = out[y:y + rh, x:x + rw]

    cv2.imwrite(args.output, out)
    print(f"Saved undistorted image to {args.output}")

    if args.show:
        cv2.imshow("original", img)
        cv2.imshow("undistorted", out)
        cv2.waitKey(0)
        cv2.destroyAllWindows()


# --------------------------------------------------------------------------- #
# CLI
# --------------------------------------------------------------------------- #
def main():
    p = argparse.ArgumentParser(description="OpenCV chessboard camera calibration")
    sub = p.add_subparsers(dest="command", required=True)

    def add_flip_arg(sp):
        sp.add_argument("--flip", action="store_true",
                        help="mirror images left-right first (for cameras that "
                             "deliver a mirrored picture)")

    def add_board_args(sp):
        sp.add_argument("--cols", type=int, default=8,
                        help="INNER corners per row = squares across minus 1 (default 8)")
        sp.add_argument("--rows", type=int, default=6,
                        help="INNER corners per column = squares down minus 1 (default 6)")

    def add_detect_args(sp):
        sp.add_argument("--max-dim", type=int, default=DEFAULT_MAX_DIM,
                        help=f"downscale longest side to this for detection (default {DEFAULT_MAX_DIM})")
        sp.add_argument("--debug-dir", help="write annotated detection images here")

    d = sub.add_parser("detect", help="check detection and find the right board size")
    d.add_argument("--images", required=True,
                   help='glob pattern, quoted, e.g. "calib_images/*.jpg"')
    add_board_args(d)
    add_flip_arg(d)
    add_detect_args(d)
    d.set_defaults(func=cmd_detect)

    c = sub.add_parser("capture", help="capture calibration images from a camera")
    c.add_argument("--camera", type=int, default=0, help="camera index")
    c.add_argument("--out", default="calib_images", help="output folder")
    c.add_argument("--width", type=int, help="requested frame width, e.g. 1920")
    c.add_argument("--height", type=int, help="requested frame height, e.g. 1080")
    c.add_argument("--mjpg", action="store_true",
                   help="ask the camera for MJPG (often needed for 1080p on USB webcams)")
    add_board_args(c)
    add_flip_arg(c)
    c.set_defaults(func=cmd_capture)

    k = sub.add_parser("calibrate", help="calibrate from a set of images")
    k.add_argument("--images", required=True,
                   help='glob pattern, quoted, e.g. "calib_images/*.jpg"')
    k.add_argument("--square", type=float, default=1.0,
                   help="square size in your chosen unit (e.g. mm)")
    k.add_argument("--output", default="calibration.yaml",
                   help="output file (.yaml/.yml/.xml/.json)")
    k.add_argument("--show", action="store_true", help="show detected corners")
    k.add_argument("--resize", metavar="WxH",
                   help="resize every image to this size first, e.g. 1440x1080 "
                        "(must keep the photos' aspect ratio)")
    add_board_args(k)
    add_flip_arg(k)
    add_detect_args(k)
    k.set_defaults(func=cmd_calibrate)

    u = sub.add_parser("undistort", help="undistort an image with a saved calibration")
    u.add_argument("--calib", default="calibration.yaml")
    u.add_argument("--input", required=True)
    u.add_argument("--output", default="undistorted.jpg")
    u.add_argument("--alpha", type=float, default=0.0,
                   help="0 = crop invalid pixels, 1 = keep all (default 0)")
    u.add_argument("--crop", action="store_true", help="crop to the valid ROI")
    u.add_argument("--show", action="store_true")
    add_flip_arg(u)
    u.set_defaults(func=cmd_undistort)

    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()