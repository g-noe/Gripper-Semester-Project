#!/usr/bin/env python
"""
Take one picture with the camera, to test its settings.

Each run saves a new image (named with the date and time) in OUTPUT_DIR and
prints the resolution / fps the camera actually accepted.

Requirements:  pip install opencv-python
"""

import os
import sys
import time
from datetime import datetime

import cv2

# ============================ CONSTANTS TO EDIT ============================
CAMERA_INDEX = 1              # index of the camera (may change with the USB hub)
CAMERA_BACKEND = cv2.CAP_DSHOW if sys.platform.startswith("win") else cv2.CAP_ANY

CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_FPS = 30
USE_MJPEG = True              # needed for high resolutions / fps over USB 2.0

WARMUP_S = 2.0                # let auto-exposure / white balance settle
DISCARD_FRAMES = 5            # frames thrown away before the picture is kept

# Optional manual settings (None = leave on automatic / driver default)
AUTO_EXPOSURE = None          # DirectShow: 0.25 = manual, 0.75 = auto | V4L2 (Linux): 1 = manual, 3 = auto
EXPOSURE = None               # driver dependent (DirectShow: log2 seconds, e.g. -5; V4L2: units of 100 us)
BRIGHTNESS = None
CONTRAST = None
SATURATION = None
GAIN = None
AUTOFOCUS = None              # 0 = off, 1 = on (ignored by fixed-focus cameras)
FOCUS = None                  # only used if autofocus is off and the camera supports it

OUTPUT_DIR = "camera_tests"
IMAGE_FORMAT = "png"          # png (lossless) or jpg
# ===========================================================================

OPTIONAL_SETTINGS = {
    "auto exposure": (cv2.CAP_PROP_AUTO_EXPOSURE, AUTO_EXPOSURE),
    "exposure": (cv2.CAP_PROP_EXPOSURE, EXPOSURE),
    "brightness": (cv2.CAP_PROP_BRIGHTNESS, BRIGHTNESS),
    "contrast": (cv2.CAP_PROP_CONTRAST, CONTRAST),
    "saturation": (cv2.CAP_PROP_SATURATION, SATURATION),
    "gain": (cv2.CAP_PROP_GAIN, GAIN),
    "autofocus": (cv2.CAP_PROP_AUTOFOCUS, AUTOFOCUS),
    "focus": (cv2.CAP_PROP_FOCUS, FOCUS),
}


def main():
    cap = cv2.VideoCapture(CAMERA_INDEX, CAMERA_BACKEND)
    if not cap.isOpened():
        print(f"Failed to open camera index {CAMERA_INDEX}. Try another CAMERA_INDEX.")
        return 1

    if USE_MJPEG:
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAMERA_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAMERA_HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, CAMERA_FPS)

    for name, (prop, value) in OPTIONAL_SETTINGS.items():
        if value is not None:
            ok = cap.set(prop, value)
            print(f"Setting {name} = {value}: {'accepted' if ok else 'NOT supported'}")

    # Warm-up: keep grabbing frames so exposure settles, then keep the last one
    t0 = time.time()
    frame = None
    n = 0
    while time.time() - t0 < WARMUP_S or n < DISCARD_FRAMES:
        ok, f = cap.read()
        if ok:
            frame = f
            n += 1
        elif time.time() - t0 > WARMUP_S + 5:
            break

    if frame is None:
        print("No frame received from the camera.")
        cap.release()
        return 1

    # What the camera really uses
    h, w = frame.shape[:2]
    print(f"Requested : {CAMERA_WIDTH}x{CAMERA_HEIGHT} @ {CAMERA_FPS} fps")
    print(f"Actual    : {w}x{h} @ {cap.get(cv2.CAP_PROP_FPS):.1f} fps")
    for name, (prop, _) in OPTIONAL_SETTINGS.items():
        print(f"  {name}: {cap.get(prop)}")

    os.makedirs(OUTPUT_DIR, exist_ok=True)
    name = datetime.now().strftime("%Y-%m-%d_%H-%M-%S") + f"_{w}x{h}." + IMAGE_FORMAT
    path = os.path.join(OUTPUT_DIR, name)
    cv2.imwrite(path, frame)
    print(f"Picture saved: {path}")

    cap.release()
    return 0


if __name__ == "__main__":
    sys.exit(main())
