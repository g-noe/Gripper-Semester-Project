#!/usr/bin/env python
"""
video_angle_sync_homography2.py - post-processing of one run of force_test2.py (2 motors,
several load cells), for joints whose moving part can ALSO TILT towards / away from the
camera.

Same as video_angle_sync_homography.py (which is for force_test.py), except for reading
the new CSV, the choice of the force event used for the synchronization
(SYNC_FORCE_EVENT) and the plots (all the load cells on one graph). The in-plane angle
is measured exactly as in video_angle_sync_homography.py.

Same job as video_angle_sync2.py (joint angle in every video frame + synchronization
with the force CSV), but the moving part is tracked with a HOMOGRAPHY instead of
rotation + translation only, so that an out-of-plane tilt does not disturb the
IN-PLANE angle. Only the in-plane angle is measured, not the out-of-plane one.

INPUT: the run folder written by force_test2.py, containing
    force_test_2.csv   one row per load cell value: position_number, motor1_target_deg,
                       motor2_target_deg, load_cell, raw_value, motor_stopped, phase, time_s
    video_1.mp4, video_2.mp4, ...      (video_n = position number n)

OUTPUT (in the same folder; OUTPUT_SUFFIX = "_homography" is added to the names so
the results of video_angle_sync2.py are NOT overwritten):
    joint_angles_homography.csv   one line per video frame:
                                  position_number, frame_index, video_time_s, angle_deg,
                                  ecc_correlation, tracking_ok, status,
                                  tilt_estimate_deg, scale, retried
    force_angle_homography.csv    one line per load cell value: all the columns of
                                  force_test_2.csv + video_time_s, frame_index, angle_deg,
                                  frame_tracking_ok, bend_direction (the load cells stay
                                  mixed, use the load_cell column to separate them)
    sync_summary_homography.csv   how each position was synchronized (one line per
                                  position, with the motor targets)
    joint_roi.json                outline of the moving part (shared with video_angle_sync2.py)
    (optional) video_n_tracked_homography.mp4   tracked outline drawn on the video
    (optional) sync_position_n_homography.png   every load cell and the angle on the same
                                                time axis; the title gives the motor targets

=====================================================================================
ANGLE SIGN  (angle_deg = IN-PLANE angle)  with POSITIVE_ANGLE_DIRECTION = "left" (default)
    angle_deg > 0 : the moving part turned COUNTER-CLOCKWISE on the video image.
                    For an upright joint (fixed base at the bottom, moving part on top)
                    this is the joint bending to the LEFT of the image.
    angle_deg < 0 : CLOCKWISE on the image = the joint bending to the RIGHT of the image.
    Left / right are as seen IN THE VIDEO, i.e. from the camera. For someone standing
    behind the joint and facing the camera they are swapped (and also if the camera
    driver mirrors the image).
    Set POSITIVE_ANGLE_DIRECTION = "right" to make RIGHT bending positive instead.
    The default is the same convention as video_angle_sync2.py (ANGLE_SIGN = 1).

    Bending to the left and to the right are both handled, also within one run: each
    position is processed on its own (zero, hold plateau and return detection all work
    with |angle|), and its direction is written in the bend_direction column
    ("left" / "right") of force_angle_homography.csv and sync_summary_homography.csv.
=====================================================================================

WHY A HOMOGRAPHY
    When the part tilts out of the image plane, its image is not only rotated and
    shifted: it gets shorter in one direction (foreshortening) and its nearer side looks
    bigger (perspective). Rotation + translation cannot explain that, so with
    video_angle_sync2.py the correlation drops and the angle gets slightly biased.
    A homography (8 parameters) is exactly how a FLAT surface moving in 3D appears on
    the image, so ECC can follow the part's face even when it tilts.

HOW THE IN-PLANE ANGLE IS MEASURED
    1. Origin image = average of the first REFERENCE_NUM_FRAMES frames of video_1.
    2. You click the outline of a FLAT face of the rigid moving part (its front face).
    3. For every frame, cv2.findTransformECC finds the homography between the origin
       image and the frame, using only the pixels of the part (mask).
    4. The in-plane angle is the rotation of the part about the camera's viewing axis.
       It is extracted so that the tilt does not change it:
       a) CAMERA_FOCAL_LENGTH_PX = None (default): around the centre of the part, the
          homography is replaced by its local 2x2 linear map J (origin -> current frame),
          split into a ROTATION times a STRETCH (polar decomposition, J = R * S, with an
          SVD). A tilt about an axis lying in the image plane only shortens the part in
          one direction, i.e. a pure stretch: it goes into S and does NOT change
          R = in-plane angle. Exact when the part is at the image centre or does not
          tilt. When the part is off-centre AND tilted, perspective adds an error of up to
          roughly  30 deg x (distance part - image centre / focal length) x sin(tilt),
          e.g. part 35 px from the centre, f = 900 px: 0.18 deg at 10 deg of tilt, 0.55 deg
          at 30 deg (synthetic test). So keep the part near the image centre.
       b) CAMERA_FOCAL_LENGTH_PX given: the homography is converted into the 3D rotation
          of the face (cv2.decomposeHomographyMat) and the in-plane angle is the part of
          that rotation about the camera axis. This removes the off-centre error above,
          but it relies on the perspective part of the homography, which ECC measures
          with some noise on a small part. Synthetic video (same case as above): errors
          0.02 - 0.2 deg at 30 deg of tilt (instead of 0.4 - 0.6 deg), 0.06 - 0.12 deg at
          0 - 10 deg of tilt (similar to a). Worth it for large tilts or a part far from
          the image centre; otherwise a) is as good.
       In both cases the camera should look at the joint squarely (image plane parallel
       to the plane in which the joint bends left / right). Lens distortion is ignored.
    5. Two DIAGNOSTIC values (not measurements) are also saved:
         scale             = apparent size change along the direction not shortened by
                             the tilt (~ part closer to / further from the camera)
         tilt_estimate_deg = rough, UNSIGNED out-of-plane tilt (very imprecise below
                             ~10 deg; better with CAMERA_FOCAL_LENGTH_PX).
    6. The searched area follows the part (SEARCH_AREA_FOLLOWS_PART), which is faster.
    7. Each frame starts from the previous result (or an extrapolation of the two
       previous ones). If a frame fails, it is aligned again: first with rotation +
       translation only (robust), then with the homography from there.
    8. Each result is checked (plane not flipped, plausible size and tilt, part inside
       the search area). The 'status' column says what happened to each frame.

SYNCHRONIZATION (per position, same as video_angle_sync2.py)
    * Force side: the moment the motor that moves the tracked angle starts going back
      to its origin, read from the phase column of force_test_2.csv (SYNC_FORCE_EVENT):
        "motor2_back" (default): start of phase back_motor2 (or back_both)
        "motor1_back"          : start of phase back_motor1 (or back_both)
        "end_of_hold"          : motor_stopped True -> False, i.e. the first motor
                                 starts going back (= video_angle_sync_homography.py)
      With MOVE_MODE = "one_at_a_time" in force_test2.py, the motors come back one
      after the other: if the camera sees the joint moved by the motor that comes back
      SECOND, "end_of_hold" would match the video with the wrong motor. If the chosen
      motor does not move at a position (target = origin), the end of the hold is used.
      All the load cells share the same clock (time_s), so one event per position
      synchronizes all of them.
    * Video side: the frame where the angle leaves the "hold" plateau (stable for
      STABLE_WINDOW_S, |angle| >= MIN_HOLD_ANGLE_DEG) by more than
      ANGLE_CHANGE_THRESHOLD_DEG, back towards zero (works for both signs).
    * offset = video_time(event) - force_time(event); every force value is placed at
      video_time = time_s + offset and gets the angle interpolated at that time.

TUNING (look at the 'status' column of joint_angles_homography.csv, at the console
summary per video and at the tracked videos)
    ok                : fine.
    low_correlation   : aligned, but the image of the part differs from the origin
                        (background band around the part, string, lighting, blur).
                        If the outline looks right in the tracked video, lower
                        ECC_MIN_CORRELATION; otherwise re-click the outline.
    ecc_failed        : the alignment did not converge. Increase ECC_MAX_ITERATIONS,
                        keep RETRY_WITH_EUCLIDEAN_PREALIGN = True, try
                        MOTION_MODEL = "affine" (more stable), check TRACK_MARGIN_PX.
    rejected_tilt     : apparent tilt > MAX_TILT_DEG. If the part really tilts that
    rejected_scale      much, raise the limit. Otherwise the homography "cheated"
    rejected_flip       (it fitted the background instead of the part): try
                        MOTION_MODEL = "affine", a smaller MASK_DILATE_PX, a tighter
                        outline, or a plain background.
    rejected_outside  : the part was found outside the search area: increase
                        TRACK_MARGIN_PX.
    The 'retried' column shows how often the fallback alignment was needed.
    The homography has more freedom than rotation + translation, so it is more
    sensitive to what is inside the outline: a plain matte background behind the part
    helps a lot. MOTION_MODEL = "euclidean" reproduces video_angle_sync2.py, to compare.
    Faster: fewer ECC iterations (check that the angles do not change), PROCESS_SCALE =
    0.5, a smaller TRACK_MARGIN_PX, SAVE_TRACKING_VIDEOS = False.

USAGE
    python video_angle_sync_homography2.py <run_folder>
    (or set RUN_FOLDER below and run it without argument)

REQUIREMENTS
    pip install opencv-python numpy       (matplotlib optional, for the plots)
    opencv-python (not the "headless" build) is needed to click the outline.
"""

import argparse
import csv
import json
import math
import os
import sys
import time
from collections import Counter

import cv2
import numpy as np

# ============================ CONSTANTS TO EDIT ============================
# --- Input / output ---
RUN_FOLDER = None                    # used when no folder is given on the command line
FORCE_CSV_NAME = "force_test_2.csv"
VIDEO_NAME_FORMAT = "video_{}.mp4"   # {} = position number (same as force_test2.py)
OUTPUT_SUFFIX = "_homography"        # added to every output name below, so the outputs of
                                     # video_angle_sync2.py are kept. "" = same names as
                                     # video_angle_sync2.py (those files are then overwritten)
ANGLE_CSV_NAME = f"joint_angles{OUTPUT_SUFFIX}.csv"
COMBINED_CSV_NAME = f"force_angle{OUTPUT_SUFFIX}.csv"
SYNC_SUMMARY_CSV_NAME = f"sync_summary{OUTPUT_SUFFIX}.csv"
ROI_FILE_NAME = "joint_roi.json"     # same file as video_angle_sync2.py (same outline). Use e.g.
                                     # "joint_roi_homography.json" to keep a separate outline.

# --- Outline of the moving part ---
# Click a FLAT face of the rigid moving part (its front face, facing the camera). A
# homography describes how a flat surface moves: faces that become visible when the part
# tilts (its sides / top), the flexible lattice and the string must stay OUTSIDE.
ROI_POLYGON = None          # None = use ROI_FILE_NAME if it exists, otherwise click it.
                            # Or give the points in pixels, e.g.
                            # [(483, 355), (705, 345), (705, 425), (520, 432)]
REUSE_SAVED_ROI = True      # False = always ask to click the outline again
MASK_DILATE_PX = 12         # grow the outline by this many pixels so the part's edges
                            # (contrast with the background) are used. 0 = exact outline,
                            # negative = shrink it. A band of changing background
                            # (checkerboard) can pull a homography: try 0-2 if many frames
                            # are rejected; with a plain background 4-12 is fine.
                            # 12 (2026-12-21): the black piece has no texture inside, only
                            # its edges can be tracked; 12 px still covers them when the
                            # outline is clicked up to ~10 px inside the piece.
ROI_ZOOM = 2                # zoom of the image when clicking the outline: 1 = no zoom,
                            # 2 = twice as big, ... (decimals allowed, e.g. 1.5 or 0.5).
                            # Clicks are converted back to video pixels automatically.

# --- Origin (reference) image ---
REFERENCE_NUM_FRAMES = 5         # first frames of video_1 averaged to build the origin image
REFERENCE_MODE = "each_video"    # "each_video" : angle = 0 at the start of every video
                                 #                (like the load cell, tared before each position)
                                 # "first_video": every angle is measured from the start of
                                 #                video_1 (shows residual deformation)

# --- Sign of the in-plane angle (see "ANGLE SIGN" at the top of the file) ---
POSITIVE_ANGLE_DIRECTION = "left"  # "left" : bending to the LEFT of the image (= counter-
                                   #          clockwise on the image) -> angle_deg > 0,
                                   #          bending to the RIGHT (clockwise) -> angle_deg < 0
                                   # "right": bending to the RIGHT of the image (= clockwise)
                                   #          -> angle_deg > 0, LEFT -> angle_deg < 0
                                   # (left/right as seen in the video, from the camera)

# --- Motion model: how the image of the moving part is allowed to change ---
MOTION_MODEL = "affine"      # "affine" since 2026-12-29: on the 2Dof_2ndDof runs (C10, C15, C20) at
                             #   strong tilt, the homography slid down over the lattice or onto the back
                             #   edge of the top face (the bottom of the outline is black on black, no
                             #   edge to hold it); affine did not.
                             # "homography": rotation + translation + size + stretch +
                             #   perspective (8 parameters) = a flat face moving in 3D.
                             #   For parts that also tilt towards / away from the camera.
                             # "affine": the same without perspective (6 parameters). More
                             #   stable, enough when the part is small compared with its
                             #   distance to the camera. Try it if the homography is unstable.
                             # "euclidean": rotation + translation only (3 parameters), as in
                             #   video_angle_sync2.py (to compare).

# --- Camera: exact in-plane angle when the part also tilts (optional) ---
CAMERA_FOCAL_LENGTH_PX = None   # focal length in pixels, AT THE VIDEO RESOLUTION.
                                # None = no perspective correction (method a at the top of the
                                # file: exact at the image centre or without tilt, small error
                                # when the part is off-centre AND tilted). A value = method b,
                                # worth it for large tilts / a part far from the image centre.
                                # How to get it:
                                #  * camera calibration (cv2.calibrateCamera): fx
                                #  * or measure an object of known size facing the camera:
                                #    f = size in pixels x distance to the camera / real size,
                                #    e.g. a checkerboard square 40 px wide, 10 mm, 300 mm away
                                #    -> f = 40 * 300 / 10 = 1200
                                #  * or from the lens: f = (image width / 2) / tan(horizontal
                                #    field of view / 2), only if the video uses the full sensor
                                # An approximate value (+/- 20 %) is good enough.
CAMERA_PRINCIPAL_POINT_PX = None  # (cx, cy) optical centre in video pixels; None = image centre

# --- Tracking (ECC alignment) ---
PROCESS_SCALE = 1.0         # < 1 to go faster on big videos (e.g. 0.5); the angle does not
                            # depend on the scale, only the precision decreases a little
SEARCH_AREA_FOLLOWS_PART = True  # True: the area searched in each frame is centred on where
                                 # the part is expected (faster). False: fixed area around the
                                 # origin outline (as in video_angle_sync2.py).
TRACK_MARGIN_PX = 40        # margin (pixels at full scale) added around the part to make the
                            # searched area. Following the part: must cover the movement
                            # between two frames (30-60). Fixed area: must cover the largest
                            # displacement of the part (e.g. 120).
ECC_MAX_ITERATIONS = 50     # the homography has more parameters than rotation + translation
ECC_EPSILON = 1e-4          # and may need more iterations (video_angle_sync2.py: 30 / 1e-4).
                            # Synthetic test: 30 and 100 iterations gave the same angle
                            # (< 0.01 deg apart), 100 was ~3.5x slower.
ECC_GAUSS_FILTER_SIZE = 1   # smoothing applied by ECC before aligning (odd number). Keep 1
                            # (= none) with "affine" / "homography": with the mask, OpenCV's
                            # ECC + smoothing makes the part look a few % too big (synthetic
                            # test, gauss 5: +4 % size, fake 12 deg tilt, 3-4x slower). The
                            # in-plane angle is little affected, the diagnostics and the
                            # CAMERA_FOCAL_LENGTH_PX correction are. Try 3 only if the
                            # tracking loses the part on fast moves.
ECC_MIN_CORRELATION = 0.4   # below this, the frame is flagged tracking_ok = False and
                            # is not used for the synchronization / interpolation
USE_MOTION_PREDICTION = True  # start each frame from the previous result, moved by the same
                              # amount as between the two previous frames (fast movements)

# --- Homography / affine: retry and plausibility checks ---
RETRY_WITH_EUCLIDEAN_PREALIGN = True  # when a frame fails or its correlation is below
                                      # RETRY_BELOW_CORRELATION: align it again, first with
                                      # rotation + translation only (more robust), then with
                                      # MOTION_MODEL starting from there. Best result is kept.
RETRY_BELOW_CORRELATION = 0.6         # raise it (e.g. 0.8) to retry more often (slower)
PREALIGN_MAX_ITERATIONS = 50          # iterations of that rotation + translation alignment
PREALIGN_EPSILON = 1e-4
MAX_TILT_DEG = 45.0         # reject a frame whose apparent out-of-plane tilt is larger
                            # (status "rejected_tilt"). Raise it if the part really tilts more.
MIN_SCALE = 0.8             # reject a frame if the part looks smaller / bigger than this
MAX_SCALE = 1.25            # (x its origin size, along the direction not shortened by the
                            # tilt; status "rejected_scale"). Guards against a collapsing fit.
REJECT_OUTSIDE_SEARCH_AREA = True  # reject a frame if the centre of the part is found outside
                                   # the search area (status "rejected_outside")
ANGLE_POINT = None          # point (x, y) in video pixels where the in-plane angle is
                            # measured. None = centre of the outline (recommended). With
                            # perspective, the local rotation varies very slightly over the part.

# --- Synchronization ---
SYNC_FORCE_EVENT = "motor2_back"  # force-side event matched with the return seen on the video
                                  # (see SYNCHRONIZATION at the top of the file):
                                  # "motor2_back": motor 2 starts going back (phase
                                  #                back_motor2 or back_both)
                                  # "motor1_back": same for motor 1
                                  # "end_of_hold": the first motor starts going back
                                  # Choose the motor whose movement the tracked angle follows.
ANGLE_CHANGE_THRESHOLD_DEG = 0.5  # the joint is considered moving again when its angle
                                  # leaves the hold plateau by more than this (deg)
STABLE_WINDOW_S = 1.0             # the plateau must be stable for this long before...
STABLE_MAX_RANGE_DEG = 0.3        # ...meaning max - min of the angle in the window <= this.
                                  # Keep it smaller than ANGLE_CHANGE_THRESHOLD_DEG.
MIN_HOLD_ANGLE_DEG = 2.0          # a plateau counts as "hold" only if |angle| >= this
                                  # (so the rest position at 0 is never used). Both signs.
REFINE_ONSET = True               # go back from the threshold crossing to the first frame
                                  # that left the plateau's noise band
ONSET_NOISE_FACTOR = 3.0          # noise band = max(FACTOR * std of plateau, MIN_TOLERANCE)
ONSET_MIN_TOLERANCE_DEG = 0.1
FORCE_EVENT_TIME = "midpoint"     # time of the force event in the CSV: "last_true" (last
                                  # value before it), "first_false" (first value after it)
                                  # or "midpoint" (the phase really changed somewhere
                                  # between those two values, whatever their load cell)
EXPECTED_VIDEO_DELAY_S = 1.1      # expected video_time - force time_s: VIDEO_PRE_ROLL_S of
                                  # force_test2.py (1.0 s) + ~0.1 s for the first load cell
                                  # value
USE_FORCE_TIME_PRIOR = True       # only accept a detected event within PRIOR_SEARCH_WINDOW_S
PRIOR_SEARCH_WINDOW_S = 3.0       # of the expected time; if none, use EXPECTED_VIDEO_DELAY_S
SYNC_CORRECTION_S = 0.0           # manual correction added to every offset
                                  # (positive = force values placed later in the video)
INTERPOLATE_ANGLE = True          # True: angle interpolated at the exact force time
                                  # False: angle of the nearest frame

# --- Visual checks ---
SAVE_TRACKING_VIDEOS = True
TRACKED_VIDEO_NAME_FORMAT = "video_{}_tracked" + OUTPUT_SUFFIX + ".mp4"
TRACKED_VIDEO_CODEC = "mp4v"
SAVE_SYNC_PLOTS = True            # needs matplotlib (skipped with a warning if missing)
SYNC_PLOT_NAME_FORMAT = "sync_position_{}" + OUTPUT_SUFFIX + ".png"
LOAD_CELL_COLORS = ["tab:blue", "tab:green", "tab:purple", "tab:brown", "tab:pink"]
                                  # load cell 1, 2, 3... in the sync plots (the angle is orange)

FALLBACK_FPS = 30.0               # used only if a video does not report its fps
PROGRESS_EVERY_N_FRAMES = 100
# ===========================================================================

MOTION_TYPES = {"euclidean": cv2.MOTION_EUCLIDEAN, "affine": cv2.MOTION_AFFINE,
                "homography": cv2.MOTION_HOMOGRAPHY}
ANGLE_METHOD = ("3D rotation (decomposition, f = %g px)" % CAMERA_FOCAL_LENGTH_PX
                if CAMERA_FOCAL_LENGTH_PX else "local rotation (polar decomposition)")
# +1 when a counter-clockwise rotation on the image (= bending to the left) is positive
ANGLE_SIGN = 1 if POSITIVE_ANGLE_DIRECTION == "left" else -1
VALID_STATUSES = ("ok", "low_correlation")   # frames for which an angle is computed
SYNC_FORCE_EVENTS = ("motor2_back", "motor1_back", "end_of_hold")
REQUIRED_COLUMNS = ("position_number", "motor1_target_deg", "motor2_target_deg", "load_cell",
                    "raw_value", "motor_stopped", "phase", "time_s")


# ------------------------------ Small helpers ------------------------------
def check_settings():
    if SYNC_FORCE_EVENT not in SYNC_FORCE_EVENTS:
        sys.exit(f"SYNC_FORCE_EVENT must be one of {SYNC_FORCE_EVENTS}")
    if MOTION_MODEL not in MOTION_TYPES:
        sys.exit(f"MOTION_MODEL must be one of {list(MOTION_TYPES)}")
    if POSITIVE_ANGLE_DIRECTION not in ("left", "right"):
        sys.exit('POSITIVE_ANGLE_DIRECTION must be "left" or "right"')
    if REFERENCE_MODE not in ("each_video", "first_video"):
        sys.exit('REFERENCE_MODE must be "each_video" or "first_video"')
    if FORCE_EVENT_TIME not in ("midpoint", "last_true", "first_false"):
        sys.exit('FORCE_EVENT_TIME must be "midpoint", "last_true" or "first_false"')
    if not (0 < MIN_SCALE <= 1.0 <= MAX_SCALE):
        sys.exit("Need 0 < MIN_SCALE <= 1 <= MAX_SCALE")
    if not (0 < MAX_TILT_DEG < 90):
        sys.exit("MAX_TILT_DEG must be between 0 and 90")
    if CAMERA_FOCAL_LENGTH_PX is not None and CAMERA_FOCAL_LENGTH_PX <= 0:
        sys.exit("CAMERA_FOCAL_LENGTH_PX must be > 0 (or None)")


def targets_text(targets):
    """(motor 1 target, motor 2 target) in deg -> text for titles and messages."""
    return f"motor 1 {targets[0]:+g} deg, motor 2 {targets[1]:+g} deg"


def load_cell_color(cell):
    return LOAD_CELL_COLORS[(cell - 1) % len(LOAD_CELL_COLORS)]


def fmt(x, digits=4):
    """Number -> text for the CSV; empty cell for NaN / None."""
    if x is None:
        return ""
    try:
        if not math.isfinite(x):
            return ""
    except TypeError:
        return str(x)
    return f"{x:.{digits}f}"


def to_gray(frame):
    """BGR (uint8 or float) image -> float32 grayscale at PROCESS_SCALE."""
    gray = cv2.cvtColor(frame.astype(np.float32), cv2.COLOR_BGR2GRAY)
    if PROCESS_SCALE != 1.0:
        gray = cv2.resize(gray, None, fx=PROCESS_SCALE, fy=PROCESS_SCALE,
                          interpolation=cv2.INTER_AREA)
    return np.ascontiguousarray(gray, dtype=np.float32)


def video_fps(cap):
    fps = cap.get(cv2.CAP_PROP_FPS)
    if not fps or not math.isfinite(fps) or fps <= 0:
        print(f"  WARNING: fps not readable, using {FALLBACK_FPS}")
        return FALLBACK_FPS
    return float(fps)


def direction_name(angle_deg):
    """'left' / 'right' (of the image) for a signed angle_deg; '' if 0 or not a number."""
    if angle_deg is None or not math.isfinite(angle_deg) or angle_deg == 0:
        return ""
    counter_clockwise = (angle_deg > 0) == (ANGLE_SIGN > 0)
    return "left" if counter_clockwise else "right"


# --------------------------- Homography helpers ----------------------------
# All warps are 3x3 matrices acting on (x, y, 1) in pixels at PROCESS_SCALE.
def translation(dx, dy):
    return np.array([[1.0, 0.0, dx], [0.0, 1.0, dy], [0.0, 0.0, 1.0]])


def normalize_h(H):
    return H / H[2, 2]


def map_point(H, x, y):
    """Image of (x, y) by H. Returns (u, v, w); the sign of w tells on which side of the
    'horizon' of the homography the point is (all points of the part must share it)."""
    w = H[2, 0] * x + H[2, 1] * y + H[2, 2]
    return ((H[0, 0] * x + H[0, 1] * y + H[0, 2]) / w,
            (H[1, 0] * x + H[1, 1] * y + H[1, 2]) / w, w)


def jacobian(H, x, y):
    """Local 2x2 linear map of H at (x, y): how a tiny vector at (x, y) is transformed."""
    u, v, w = map_point(H, x, y)
    return np.array([[H[0, 0] - H[2, 0] * u, H[0, 1] - H[2, 1] * u],
                     [H[1, 0] - H[2, 0] * v, H[1, 1] - H[2, 1] * v]]) / w


def polar_rotation(J):
    """Polar decomposition J = R(theta) * S (S symmetric positive = pure stretch).
    Returns (theta_rad, largest stretch, smallest stretch). theta is in image axes
    (x right, y DOWN): theta > 0 = CLOCKWISE on screen."""
    U, s, Vt = np.linalg.svd(J)
    R = U @ Vt
    return math.atan2(R[1, 0], R[0, 0]), float(s[0]), float(s[1])


# ------------------------------- Force CSV ---------------------------------
def read_force_csv(path):
    """Returns (fieldnames, {position_number: [sample, ...]},
    {position_number: (motor 1 target deg, motor 2 target deg)}).
    Each sample keeps the original row (strings) plus parsed values. The samples of a
    position (all load cells mixed) are sorted by time_s."""
    if not os.path.exists(path):
        sys.exit(f"Force CSV not found: {path}")
    data, targets = {}, {}
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        fieldnames = reader.fieldnames or []
        missing = [c for c in REQUIRED_COLUMNS if c not in fieldnames]
        if missing:
            sys.exit(f"{os.path.basename(path)} has no column(s) {missing}. Is it a CSV of "
                     "force_test2.py? (for force_test.csv, use video_angle_sync_homography.py)")
        for row in reader:
            if not row.get("position_number"):
                continue
            p = int(float(row["position_number"]))
            data.setdefault(p, []).append({
                "row": row,
                "load_cell": int(float(row["load_cell"])),
                "raw_value": float(row["raw_value"]),
                "motor_stopped": row["motor_stopped"].strip().lower() == "true",
                "phase": row["phase"].strip(),
                "time_s": float(row["time_s"]),
            })
            targets.setdefault(p, (float(row["motor1_target_deg"]),
                                   float(row["motor2_target_deg"])))
    for samples in data.values():
        samples.sort(key=lambda s: s["time_s"])  # stable: CSV order kept for equal times
    return fieldnames, data, targets


def transition_time(samples, before, after):
    """Time of the change from a sample where before(sample) is True to the next sample,
    where after(sample) is True (the last such change). None if there is none.
    FORCE_EVENT_TIME chooses the sample before, the sample after, or the middle."""
    idx = None
    for j in range(1, len(samples)):
        if before(samples[j - 1]) and after(samples[j]):
            idx = j  # keep the last one (there should be only one)
    if idx is None:
        return None
    t_before = samples[idx - 1]["time_s"]
    t_after = samples[idx]["time_s"]
    if FORCE_EVENT_TIME == "last_true":
        return t_before
    if FORCE_EVENT_TIME == "first_false":
        return t_after
    return 0.5 * (t_before + t_after)


def force_sync_event(samples):
    """Force-side event of one position (SYNC_FORCE_EVENT): the moment a motor starts
    going back to its origin. Returns (time_s, description), or (None, None)."""
    if SYNC_FORCE_EVENT in ("motor1_back", "motor2_back"):
        motor = SYNC_FORCE_EVENT[5]
        back = (f"back_motor{motor}", "back_both")
        t = transition_time(samples, lambda s: s["phase"] not in back,
                            lambda s: s["phase"] in back)
        if t is not None:
            return t, f"motor {motor} starts going back"
    # end of the hold: motor_stopped True -> False (the first motor starts going back)
    t = transition_time(samples, lambda s: s["motor_stopped"],
                        lambda s: not s["motor_stopped"])
    if t is None:
        return None, None
    if SYNC_FORCE_EVENT == "end_of_hold":
        return t, "end of hold"
    return t, f"end of hold (no back_motor{SYNC_FORCE_EVENT[5]} phase)"


# --------------------------- Origin image + outline ------------------------
def read_reference_image(video_path):
    """Average of the first REFERENCE_NUM_FRAMES frames (float32 BGR)."""
    cap = cv2.VideoCapture(video_path)
    if not cap.isOpened():
        raise RuntimeError(f"Cannot open video {video_path}")
    acc, n = None, 0
    while n < REFERENCE_NUM_FRAMES:
        ok, frame = cap.read()
        if not ok:
            break
        f = frame.astype(np.float32)
        acc = f if acc is None else acc + f
        n += 1
    cap.release()
    if n == 0:
        raise RuntimeError(f"No frame could be read from {video_path}")
    return acc / n


def select_polygon(image_bgr):
    """Let the user click the outline of the moving part. Returns a list of (x, y)."""
    scale = float(ROI_ZOOM)
    if scale <= 0:
        sys.exit("ROI_ZOOM must be > 0")
    if scale == 1.0:
        base = image_bgr.copy()
    else:
        # INTER_NEAREST keeps the pixels sharp (visible as blocks) when zooming in
        interp = cv2.INTER_NEAREST if scale > 1.0 else cv2.INTER_AREA
        base = cv2.resize(image_bgr, None, fx=scale, fy=scale, interpolation=interp)
    pts = []
    win = "Outline of the moving part"

    def on_mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            pts.append((x / scale, y / scale))
        elif event == cv2.EVENT_RBUTTONDOWN and pts:
            pts.pop()

    print("\nClick the outline of a FLAT face of the rigid moving part (its front face):")
    print("  left click = add a point, right click = remove the last point,")
    print("  'r' = restart, Enter/Space = done (3 points minimum), Esc = quit.")
    print("  Stay on that face: avoid the flexible lattice, the string, and the sides of")
    print("  the part that become visible when it tilts.")

    cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(win, on_mouse)
    shown = False
    while True:
        disp = base.copy()
        if pts:
            p = np.round(np.array(pts) * scale).astype(np.int32)
            cv2.polylines(disp, [p], len(pts) >= 3, (0, 255, 0), 1)
            for q in p:
                cv2.circle(disp, (int(q[0]), int(q[1])), 3, (0, 0, 255), -1)
        cv2.putText(disp, "L-click add | R-click undo | r reset | Enter done | Esc quit",
                    (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3)
        cv2.putText(disp, "L-click add | R-click undo | r reset | Enter done | Esc quit",
                    (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        cv2.imshow(win, disp)
        key = cv2.waitKey(20) & 0xFF
        if key in (13, 10, 32) and len(pts) >= 3:
            break
        if key == ord("r"):
            pts.clear()
        if key == 27:
            cv2.destroyAllWindows()
            sys.exit("Outline selection cancelled.")
        if shown:
            try:
                if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                    sys.exit("Outline window closed: selection cancelled.")
            except cv2.error:
                pass
        shown = True
    cv2.destroyWindow(win)
    cv2.waitKey(1)
    return [(float(x), float(y)) for x, y in pts]


def get_polygon(folder, ref_bgr):
    """Outline from ROI_POLYGON, from the saved file, or clicked by the user."""
    h, w = ref_bgr.shape[:2]
    roi_path = os.path.join(folder, ROI_FILE_NAME)
    if ROI_POLYGON is not None:
        print("Using the outline from ROI_POLYGON.")
        return np.array(ROI_POLYGON, dtype=np.float64)
    if REUSE_SAVED_ROI and os.path.exists(roi_path):
        with open(roi_path) as f:
            saved = json.load(f)
        if saved.get("image_size") and list(saved["image_size"]) != [w, h]:
            print(f"WARNING: {ROI_FILE_NAME} was made on a {saved['image_size']} image, "
                  f"the video is {[w, h]}.")
        print(f"Using the saved outline {roi_path} (set REUSE_SAVED_ROI = False to redo it).")
        return np.array(saved["polygon"], dtype=np.float64)

    img = np.clip(ref_bgr, 0, 255).astype(np.uint8)
    pts = select_polygon(img)
    with open(roi_path, "w") as f:
        json.dump({"polygon": pts, "image_size": [w, h]}, f, indent=2)
    print(f"Outline saved in {roi_path}")
    print("  (you can also paste it in ROI_POLYGON: "
          + str([(round(x), round(y)) for x, y in pts]) + ")")
    return np.array(pts, dtype=np.float64)


# -------------------------------- Tracker ----------------------------------
class JointTracker:
    """For each frame, finds the warp W (3x3) of the moving part with
    cv2.findTransformECC and MOTION_MODEL, then measures the in-plane angle.

    Same trick as video_angle_sync2.py: ECC only accepts a mask for its *input* image,
    so the origin image is the input (with the mask of the part) and the current frame
    (cropped to the search area) is the template. W maps current-frame pixels onto
    origin pixels; its inverse M maps the origin image onto the current frame.
    All coordinates are pixels at PROCESS_SCALE.
    """

    def __init__(self, ref_bgr, polygon):
        s = PROCESS_SCALE
        self.ref = to_gray(ref_bgr)
        h, w = self.ref.shape

        mask = np.zeros((h, w), np.uint8)
        cv2.fillPoly(mask, [np.round(polygon * s).astype(np.int32)], 255)
        d = int(round(MASK_DILATE_PX * s))
        if d != 0:
            k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * abs(d) + 1, 2 * abs(d) + 1))
            mask = cv2.dilate(mask, k) if d > 0 else cv2.erode(mask, k)
        if np.count_nonzero(mask) < 50:
            raise RuntimeError("The outline of the moving part is too small.")
        self.mask = mask

        ys, xs = np.nonzero(mask)
        self.size = (w, h)
        self.margin = int(round(TRACK_MARGIN_PX * s))
        m = self.margin
        self.fixed_box = (max(0, int(xs.min()) - m), max(0, int(ys.min()) - m),
                          min(w, int(xs.max()) + 1 + m), min(h, int(ys.max()) + 1 + m))
        # corners of the part (origin image): they must all stay on the same side of the
        # homography's horizon, otherwise the fitted plane is folded / flipped. They also
        # give the predicted position of the part when the search area follows it.
        self.corners = [(float(xs.min()), float(ys.min())), (float(xs.max()), float(ys.min())),
                        (float(xs.max()), float(ys.max())), (float(xs.min()), float(ys.max()))]
        self.corner_pts = np.array(self.corners, dtype=np.float64).reshape(-1, 1, 2)
        # point where the in-plane angle is measured (origin image)
        if ANGLE_POINT is None:
            mom = cv2.moments(mask, binaryImage=True)
            self.p0 = (mom["m10"] / mom["m00"], mom["m01"] / mom["m00"])
        else:
            self.p0 = (ANGLE_POINT[0] * s, ANGLE_POINT[1] * s)

        # camera matrix at FULL resolution (only for the perspective correction)
        self.K = None
        if CAMERA_FOCAL_LENGTH_PX is not None:
            full_h, full_w = ref_bgr.shape[:2]
            cx, cy = (CAMERA_PRINCIPAL_POINT_PX if CAMERA_PRINCIPAL_POINT_PX is not None
                      else ((full_w - 1) / 2.0, (full_h - 1) / 2.0))
            f = float(CAMERA_FOCAL_LENGTH_PX)
            self.K = np.array([[f, 0.0, cx], [0.0, f, cy], [0.0, 0.0, 1.0]])
        # full resolution <-> PROCESS_SCALE pixels
        self.to_scaled = np.diag([s, s, 1.0])
        self.to_full = np.diag([1.0 / s, 1.0 / s, 1.0])

        self.motion = MOTION_TYPES[MOTION_MODEL]
        self.criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT,
                         ECC_MAX_ITERATIONS, ECC_EPSILON)
        self.prealign_criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT,
                                  PREALIGN_MAX_ITERATIONS, PREALIGN_EPSILON)
        self.reset()

    def reset(self):
        self.prev = None          # W of the previous frame
        self.prev2 = None         # W of the frame before
        self.last_good = np.eye(3)

    def _initial_warp(self):
        if USE_MOTION_PREDICTION and self.prev is not None and self.prev2 is not None:
            # same frame-to-frame motion as between the two previous frames:
            # W_next = W_k * (W_{k-1}^-1 * W_k)
            try:
                return normalize_h(self.prev @ np.linalg.inv(self.prev2) @ self.prev)
            except (np.linalg.LinAlgError, ZeroDivisionError, FloatingPointError):
                pass
        return self.last_good.copy()

    def _search_box(self, W_init):
        """Area of the frame given to ECC: around where W_init expects the part
        (SEARCH_AREA_FOLLOWS_PART), otherwise fixed around the origin outline."""
        if not SEARCH_AREA_FOLLOWS_PART:
            return self.fixed_box
        try:
            pts = cv2.perspectiveTransform(self.corner_pts, np.linalg.inv(W_init)).reshape(-1, 2)
        except (np.linalg.LinAlgError, cv2.error):
            return self.fixed_box
        if not np.all(np.isfinite(pts)):
            return self.fixed_box
        w, h = self.size
        m = self.margin
        box = (max(0, int(math.floor(pts[:, 0].min())) - m),
               max(0, int(math.floor(pts[:, 1].min())) - m),
               min(w, int(math.ceil(pts[:, 0].max())) + 1 + m),
               min(h, int(math.ceil(pts[:, 1].max())) + 1 + m))
        if box[2] - box[0] < 8 or box[3] - box[1] < 8:   # part predicted outside the image
            return self.fixed_box
        return box

    def _ecc(self, gray, W_init, motion, criteria):
        """One ECC alignment starting from W_init (full frame).
        Returns (cc, W, search box) or None."""
        box = self._search_box(W_init)
        x0, y0, x1, y1 = box
        tmpl = np.ascontiguousarray(gray[y0:y1, x0:x1])
        # the template is a crop of the frame: p_current = p_crop + (x0, y0)
        Wc = normalize_h(W_init @ translation(x0, y0))
        init = Wc.astype(np.float32) if motion == cv2.MOTION_HOMOGRAPHY \
            else Wc[:2].astype(np.float32)
        try:
            cc, out = cv2.findTransformECC(tmpl, self.ref, init, motion, criteria,
                                           self.mask, ECC_GAUSS_FILTER_SIZE)
        except cv2.error:
            return None
        W = np.eye(3)
        W[:out.shape[0]] = out
        W = W @ translation(-x0, -y0)
        if not np.all(np.isfinite(W)) or abs(W[2, 2]) < 1e-12:
            return None
        return float(cc), normalize_h(W), box

    def _decomposed_angle(self, M):
        """In-plane angle from the 3D rotation of the face (needs the camera matrix).
        M: origin -> current frame (PROCESS_SCALE pixels).
        Returns (angle_ccw_deg, tilt_deg) or None if the decomposition fails."""
        M_full = self.to_full @ M @ self.to_scaled
        try:
            _, rotations, _, normals = cv2.decomposeHomographyMat(M_full, self.K)
        except cv2.error:
            return None
        if not rotations:
            return None
        # up to 4 solutions: keep the one whose face normal (at the origin) points most
        # along the camera axis, i.e. the face roughly facing the camera at the origin.
        # (Tests: the other solutions give almost the same in-plane angle anyway.)
        best = max(range(len(rotations)), key=lambda i: float(np.ravel(normals[i])[2]))
        R = np.asarray(rotations[best], dtype=np.float64)
        theta_cw, _, _ = polar_rotation(R[:2, :2])        # rotation about the camera axis
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2]))))
        if not (math.isfinite(theta_cw) and math.isfinite(tilt)):
            return None
        return -math.degrees(theta_cw), tilt

    def _euclidean_approx(self, W):
        """Rotation + translation closest to W around the part (start of the pre-alignment)."""
        try:
            M = np.linalg.inv(W)
            qx, qy, _ = map_point(M, *self.p0)          # centre of the part in the frame
            theta, _, _ = polar_rotation(jacobian(W, qx, qy))
        except (np.linalg.LinAlgError, ZeroDivisionError, FloatingPointError):
            return np.eye(3)
        if not (math.isfinite(qx) and math.isfinite(qy) and math.isfinite(theta)):
            return np.eye(3)
        c, s = math.cos(theta), math.sin(theta)
        return np.array([[c, -s, self.p0[0] - (c * qx - s * qy)],
                         [s, c, self.p0[1] - (s * qx + c * qy)],
                         [0.0, 0.0, 1.0]])

    def _evaluate(self, result):
        """Checks one ECC result and measures it. Returns a dict with status, cc, W,
        angle_ccw_deg (counter-clockwise on the image), tilt, scale."""
        out = {"status": "ecc_failed", "cc": float("nan"), "W": None,
               "angle_ccw_deg": float("nan"), "tilt": float("nan"), "scale": float("nan")}
        if result is None:
            return out
        cc, W, box = result
        out["cc"] = cc
        try:
            M = np.linalg.inv(W)                        # origin image -> current frame
        except np.linalg.LinAlgError:
            out["status"] = "rejected_flip"
            return out
        w_center = map_point(M, *self.p0)[2]
        if any(map_point(M, x, y)[2] * w_center <= 0 for x, y in self.corners):
            out["status"] = "rejected_flip"
            return out
        J = jacobian(M, *self.p0)
        if not np.all(np.isfinite(J)) or np.linalg.det(J) <= 0:
            out["status"] = "rejected_flip"
            return out

        theta_cw, s_max, s_min = polar_rotation(J)
        out["W"] = W
        out["angle_ccw_deg"] = -math.degrees(theta_cw)   # image y is down: flip to CCW
        out["scale"] = s_max
        out["tilt"] = math.degrees(math.acos(min(1.0, s_min / s_max)))
        if self.K is not None:                           # exact, perspective-corrected
            decomposed = self._decomposed_angle(M)
            if decomposed is not None:
                out["angle_ccw_deg"], out["tilt"] = decomposed
        qx, qy, _ = map_point(M, *self.p0)
        x0, y0, x1, y1 = box

        if not (MIN_SCALE <= s_max <= MAX_SCALE):
            out["status"] = "rejected_scale"
        elif out["tilt"] > MAX_TILT_DEG:
            out["status"] = "rejected_tilt"
        elif REJECT_OUTSIDE_SEARCH_AREA and not (x0 <= qx < x1 and y0 <= qy < y1):
            out["status"] = "rejected_outside"
        elif cc < ECC_MIN_CORRELATION:
            out["status"] = "low_correlation"
        else:
            out["status"] = "ok"
        return out

    def track(self, frame_bgr):
        """Aligns one frame. Returns the dict of _evaluate plus 'retried'."""
        gray = to_gray(frame_bgr)

        candidates = [self._evaluate(self._ecc(gray, self._initial_warp(),
                                               self.motion, self.criteria))]
        first = candidates[0]
        if RETRY_WITH_EUCLIDEAN_PREALIGN and (first["status"] != "ok"
                                              or first["cc"] < RETRY_BELOW_CORRELATION):
            pre = self._ecc(gray, self._euclidean_approx(self.last_good),
                            cv2.MOTION_EUCLIDEAN, self.prealign_criteria)
            if pre is not None:
                if self.motion == cv2.MOTION_EUCLIDEAN:
                    candidates.append(self._evaluate(pre))
                else:
                    candidates.append(self._evaluate(
                        self._ecc(gray, pre[1], self.motion, self.criteria)))

        valid = [c for c in candidates if c["status"] in VALID_STATUSES]
        best = max(valid, key=lambda c: c["cc"]) if valid else first
        best["retried"] = len(candidates) > 1

        if best["status"] in VALID_STATUSES:
            self.prev2, self.prev = self.prev, best["W"]
            self.last_good = best["W"]
        else:
            self.prev = self.prev2 = None
        return best


def track_video(path, tracker, position):
    cap = cv2.VideoCapture(path)
    if not cap.isOpened():
        raise RuntimeError(f"Cannot open video {path}")
    fps = video_fps(cap)
    n_total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0)
    tracker.reset()
    results = []
    t0 = time.time()
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        results.append(tracker.track(frame))
        if len(results) % PROGRESS_EVERY_N_FRAMES == 0:
            print(f"  position {position}: frame {len(results)}/{n_total or '?'} "
                  f"({time.time() - t0:.0f} s)")
    cap.release()

    n = len(results)
    times = np.arange(n, dtype=np.float64) / fps
    status = [r["status"] for r in results]
    valid = np.array([s in VALID_STATUSES for s in status], dtype=bool)
    raw = np.array([ANGLE_SIGN * r["angle_ccw_deg"] if v else np.nan
                    for r, v in zip(results, valid)], dtype=np.float64)
    cc = np.array([r["cc"] for r in results], dtype=np.float64)
    tilt = np.array([r["tilt"] if v else np.nan for r, v in zip(results, valid)])
    scale = np.array([r["scale"] if v else np.nan for r, v in zip(results, valid)])
    ok = np.array([s == "ok" for s in status], dtype=bool)

    # angle zero
    if REFERENCE_MODE == "each_video":
        start = raw[ok][:REFERENCE_NUM_FRAMES]
        if len(start) == 0:
            start = raw[np.isfinite(raw)][:REFERENCE_NUM_FRAMES]
        zero = float(np.median(start)) if len(start) else 0.0
    else:
        zero = 0.0
    angles = raw - zero

    counts = Counter(status)
    others = ", ".join(f"{counts[k]} {k}" for k in sorted(counts) if k != "ok")
    start_vs_1 = float(np.median(raw[ok][:REFERENCE_NUM_FRAMES])) if np.any(ok) else float("nan")
    print(f"  position {position}: {n} frames at {fps:.2f} fps, {counts.get('ok', 0)} OK"
          + (f" ({others})" if others else "")
          + f", {sum(r['retried'] for r in results)} retried, "
          f"start angle vs video_1 = {start_vs_1:+.2f} deg")
    return {"fps": fps, "times": times, "angles": angles, "cc": cc, "ok": ok,
            "status": status, "tilt": tilt, "scale": scale,
            "retried": [r["retried"] for r in results],
            "warps": [r["W"] if v else None for r, v in zip(results, valid)]}


# ---------------------------- Synchronization ------------------------------
def find_return_onset(times, angles, ok, fps, expected_t):
    """Find the frame where the joint starts going back to the origin.

    Walks through the valid frames. The 'plateau' is updated each time the
    window of STABLE_WINDOW_S seconds ending at the current frame is stable
    (range <= STABLE_MAX_RANGE_DEG) and far from zero (|angle| >= MIN_HOLD_ANGLE_DEG,
    so left and right bending both work). A candidate is the first frame after a
    plateau whose angle differs from it by >= ANGLE_CHANGE_THRESHOLD_DEG towards zero.
    Returns (best candidate dict or None, number of candidates found)."""
    valid_idx = np.flatnonzero(ok)
    if len(valid_idx) == 0:
        return None, 0
    min_frames = max(3, int(0.5 * STABLE_WINDOW_S * fps))
    candidates = []
    plateau = None

    for k, i in enumerate(valid_idx):
        t = times[i]
        if plateau is not None:
            dev = angles[i] - plateau["value"]
            if (abs(dev) >= ANGLE_CHANGE_THRESHOLD_DEG
                    and np.sign(dev) != np.sign(plateau["value"])):
                onset_k = k
                if REFINE_ONSET:
                    tol = max(ONSET_NOISE_FACTOR * plateau["std"], ONSET_MIN_TOLERANCE_DEG)
                    t_min = plateau["time"] - STABLE_WINDOW_S
                    while (onset_k > 0
                           and times[valid_idx[onset_k - 1]] >= t_min
                           and abs(angles[valid_idx[onset_k - 1]] - plateau["value"]) > tol):
                        onset_k -= 1
                candidates.append({"crossing": int(i), "onset": int(valid_idx[onset_k]),
                                   "plateau": plateau["value"]})
                plateau = None
                continue

        sel = ok & (times > t - STABLE_WINDOW_S) & (times <= t)
        if np.count_nonzero(sel) >= min_frames:
            w = angles[sel]
            if w.max() - w.min() <= STABLE_MAX_RANGE_DEG:
                med = float(np.median(w))
                if abs(med) >= MIN_HOLD_ANGLE_DEG:
                    plateau = {"value": med, "std": float(np.std(w)), "time": t}

    n_found = len(candidates)
    if USE_FORCE_TIME_PRIOR and expected_t is not None:
        candidates = [c for c in candidates
                      if abs(times[c["onset"]] - expected_t) <= PRIOR_SEARCH_WINDOW_S]
        if not candidates:
            return None, n_found
        best = min(candidates, key=lambda c: abs(times[c["onset"]] - expected_t))
    else:
        if not candidates:
            return None, n_found
        best = candidates[-1]  # the return is the last departure from a hold plateau
    return best, n_found


def bend_direction(res, plateau):
    """'left' / 'right' for one position: sign of the hold plateau if found, otherwise
    of the valid angle furthest from zero."""
    if plateau is not None and math.isfinite(plateau):
        return direction_name(plateau)
    a = res["angles"][res["ok"]]
    a = a[np.isfinite(a)]
    return direction_name(float(a[np.argmax(np.abs(a))])) if len(a) else ""


def synchronize(position, samples, res, targets):
    """Returns a dict with the offset (video_time = force time_s + offset) and details.
    targets = (motor 1 target, motor 2 target) in deg, kept for the outputs."""
    t_force, event_name = force_sync_event(samples)
    times, angles, ok, fps = res["times"], res["angles"], res["ok"], res["fps"]
    info = {"position": position, "targets": targets, "force_event": event_name or "",
            "force_event_time_s": t_force, "video_event_time_s": None,
            "video_event_frame": None, "plateau_angle_deg": None, "candidates": 0,
            "offset_s": EXPECTED_VIDEO_DELAY_S + SYNC_CORRECTION_S}
    where = f"position {position} ({targets_text(targets)})"

    if t_force is None:
        print(f"  WARNING {where}: no motor starts going back in the force CSV (phase "
              f"column), using EXPECTED_VIDEO_DELAY_S")
        info["method"] = "expected delay (no return in force CSV)"
    else:
        expected_t = t_force + EXPECTED_VIDEO_DELAY_S
        best, n_found = find_return_onset(times, angles, ok, fps, expected_t)
        info["candidates"] = n_found
        if best is None:
            print(f"  WARNING {where}: return not detected in the video "
                  f"({n_found} candidate(s), none near {expected_t:.2f} s). "
                  f"Using EXPECTED_VIDEO_DELAY_S. Check the thresholds / the tracking video.")
            info["method"] = "expected delay (not detected)"
        else:
            t_video = float(times[best["onset"]])
            info.update({"video_event_time_s": t_video, "video_event_frame": best["onset"],
                         "plateau_angle_deg": best["plateau"],
                         "offset_s": t_video - t_force + SYNC_CORRECTION_S,
                         "method": "detected"})

    info["direction"] = bend_direction(res, info["plateau_angle_deg"])
    if info["method"] == "detected":
        print(f"  {where}: bends {info['direction'].upper() or '?'}, "
              f"{event_name} at force t = {t_force:.3f} s, return seen on the video at "
              f"t = {info['video_event_time_s']:.3f} s (frame {info['video_event_frame']}, "
              f"plateau {info['plateau_angle_deg']:+.2f} deg) -> offset "
              f"{info['offset_s']:+.3f} s (expected ~{EXPECTED_VIDEO_DELAY_S:+.2f} s)")
    return info


def angle_at(video_t, res):
    """Angle (and nearest frame index / its tracking flag) at a video time."""
    times, angles, ok, fps = res["times"], res["angles"], res["ok"], res["fps"]
    n = len(times)
    idx = int(round(video_t * fps))
    in_range = 0 <= idx < n
    if INTERPOLATE_ANGLE:
        vt, va = times[ok], angles[ok]
        if len(vt) and vt[0] <= video_t <= vt[-1]:
            angle = float(np.interp(video_t, vt, va))
        else:
            angle = float("nan")
    else:
        angle = float(angles[idx]) if in_range and ok[idx] else float("nan")
    return angle, (idx if in_range else None), (bool(ok[idx]) if in_range else None)


# --------------------------------- Outputs ---------------------------------
def write_angle_csv(path, positions, results):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["position_number", "frame_index", "video_time_s", "angle_deg",
                    "ecc_correlation", "tracking_ok", "status", "tilt_estimate_deg",
                    "scale", "retried"])
        for p in positions:
            r = results[p]
            for i in range(len(r["times"])):
                w.writerow([p, i, fmt(r["times"][i]), fmt(r["angles"][i]), fmt(r["cc"][i]),
                            bool(r["ok"][i]), r["status"][i], fmt(r["tilt"][i], 2),
                            fmt(r["scale"][i]), r["retried"][i]])


def write_combined_csv(path, fieldnames, positions, force, results, syncs):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(list(fieldnames) + ["video_time_s", "frame_index", "angle_deg",
                                       "frame_tracking_ok", "bend_direction"])
        for p in positions:
            offset = syncs[p]["offset_s"]
            for s in force[p]:
                vt = s["time_s"] + offset
                angle, idx, frame_ok = angle_at(vt, results[p])
                w.writerow([s["row"].get(k, "") for k in fieldnames]
                           + [fmt(vt), "" if idx is None else idx, fmt(angle),
                              "" if frame_ok is None else frame_ok, syncs[p]["direction"]])


def write_sync_summary(path, positions, results, syncs):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["position_number", "motor1_target_deg", "motor2_target_deg",
                    "bend_direction", "force_event", "force_event_time_s",
                    "video_event_time_s", "video_event_frame", "plateau_angle_deg",
                    "offset_s", "method", "candidates_found", "n_frames", "fps",
                    "frames_tracked_ok_percent", "frames_retried_percent",
                    "max_tilt_estimate_deg", "motion_model", "angle_method"])
        for p in positions:
            s, r = syncs[p], results[p]
            n = len(r["times"])
            tilt_ok = r["tilt"][r["ok"]]
            w.writerow([p, s["targets"][0], s["targets"][1], s["direction"], s["force_event"],
                        fmt(s["force_event_time_s"]),
                        fmt(s["video_event_time_s"]),
                        "" if s["video_event_frame"] is None else s["video_event_frame"],
                        fmt(s["plateau_angle_deg"]), fmt(s["offset_s"]), s["method"],
                        s["candidates"], n, fmt(r["fps"], 3),
                        fmt(100.0 * np.count_nonzero(r["ok"]) / n if n else float("nan"), 1),
                        fmt(100.0 * sum(r["retried"]) / n if n else float("nan"), 1),
                        fmt(float(np.nanmax(tilt_ok)) if np.any(np.isfinite(tilt_ok))
                            else float("nan"), 2),
                        MOTION_MODEL, ANGLE_METHOD])


def put_text(img, text, org, color=(255, 255, 255), scale=0.5):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def save_tracking_video(in_path, out_path, position, res, polygon, sync):
    """Copy of the video with the origin outline (grey) and the tracked outline
    (green = OK, red = low correlation; none when rejected), the angle with its
    direction, the tilt / scale diagnostics, the frame status and the sync frame."""
    cap = cv2.VideoCapture(in_path)
    if not cap.isOpened():
        print(f"  WARNING: cannot reopen {in_path} for the tracking video")
        return
    fps = res["fps"]
    s = PROCESS_SCALE
    ref_pts = (polygon * s).reshape(-1, 1, 2).astype(np.float64)
    origin_pts = np.round(polygon).astype(np.int32)
    onset = sync.get("video_event_frame")
    mark_len = max(1, int(round(0.5 * fps)))
    writer = None
    i = 0
    while i < len(res["warps"]):
        ok, frame = cap.read()
        if not ok:
            break
        if writer is None:
            h, w = frame.shape[:2]
            writer = cv2.VideoWriter(out_path, cv2.VideoWriter_fourcc(*TRACKED_VIDEO_CODEC),
                                     fps, (w, h))
            if not writer.isOpened():
                print(f"  WARNING: cannot write {out_path}")
                cap.release()
                return
        cv2.polylines(frame, [origin_pts], True, (170, 170, 170), 1, cv2.LINE_AA)
        W = res["warps"][i]
        if W is not None:
            M = np.linalg.inv(W)                       # origin -> current frame
            cur = cv2.perspectiveTransform(ref_pts, M).reshape(-1, 2) / s
            color = (0, 220, 0) if res["ok"][i] else (0, 0, 255)
            cv2.polylines(frame, [np.round(cur).astype(np.int32)], True, color, 2, cv2.LINE_AA)
        a = res["angles"][i]
        a_txt = f"{a:+.2f} deg ({direction_name(a) or '-'})" if math.isfinite(a) else "--"
        put_text(frame, f"pos {position}: {targets_text(sync['targets'])}", (10, 22))
        put_text(frame, f"frame {i}  t={res['times'][i]:.2f} s  angle {a_txt}", (10, 44))
        diag = f"{res['status'][i]}"
        if math.isfinite(res["tilt"][i]):
            diag += f"  tilt~{res['tilt'][i]:.1f} deg  scale {res['scale'][i]:.3f}"
        put_text(frame, diag, (10, 66), (255, 255, 255) if res["ok"][i] else (0, 0, 255), 0.45)
        if onset is not None and onset <= i < onset + mark_len:
            put_text(frame, "RETURN START (sync frame)", (10, 92), (0, 255, 255), 0.7)
        writer.write(frame)
        i += 1
    cap.release()
    if writer is not None:
        writer.release()
        print(f"  tracking video saved: {os.path.basename(out_path)}")


def save_sync_plot(plt, out_path, position, samples, res, sync):
    """Every load cell (one colour each) and the angle on the force time axis, after
    synchronization. Dots = values with motor_stopped = True (hold)."""
    offset = sync["offset_s"]
    ok = res["ok"]

    fig, ax1 = plt.subplots(figsize=(11, 5))
    cells = sorted({s["load_cell"] for s in samples})
    for cell in cells:
        cs = [s for s in samples if s["load_cell"] == cell]
        ax1.plot([s["time_s"] for s in cs], [s["raw_value"] for s in cs], "-",
                 color=load_cell_color(cell), lw=1.2, label=f"load cell {cell} (raw_value)")
    for k, cell in enumerate(cells):
        held = [s for s in samples if s["load_cell"] == cell and s["motor_stopped"]]
        ax1.plot([s["time_s"] for s in held], [s["raw_value"] for s in held], ".",
                 color=load_cell_color(cell), ms=4,
                 label="motor_stopped = True (dots)" if k == 0 else None)
    ax1.set_xlabel("force time_s (s)")
    ax1.set_ylabel("raw_value (load cells)")
    ax2 = ax1.twinx()
    ax2.plot(res["times"][ok] - offset, res["angles"][ok], "-", color="tab:orange", lw=1.2,
             label="joint angle (video, shifted)")
    ax2.set_ylabel(f"in-plane angle (deg, + = {POSITIVE_ANGLE_DIRECTION})", color="tab:orange")
    if sync["force_event_time_s"] is not None:
        ax1.axvline(sync["force_event_time_s"], color="0.3", ls="--", lw=1,
                    label=f"force: {sync['force_event']}")
    if sync["video_event_time_s"] is not None:
        ax1.axvline(sync["video_event_time_s"] - offset, color="tab:orange", ls=":", lw=1.5,
                    label="video: return start")
    h1, l1 = ax1.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax1.legend(h1 + h2, l1 + l2, loc="best", fontsize=8)
    ax1.set_title(f"Position {position}: {targets_text(sync['targets'])}\n"
                  f"bends {sync['direction'] or '?'} - offset {offset:+.3f} s "
                  f"({sync['method']}) - {MOTION_MODEL}")
    fig.tight_layout()
    fig.savefig(out_path, dpi=120)
    plt.close(fig)


# ---------------------------------- Main -----------------------------------
def main():
    check_settings()
    parser = argparse.ArgumentParser(
        description="In-plane joint angle from videos (homography tracking) + sync with the "
                    "force CSV of force_test2.py")
    parser.add_argument("folder", nargs="?", default=RUN_FOLDER,
                        help="run folder containing force_test_2.csv and video_n.mp4")
    args = parser.parse_args()
    if not args.folder:
        sys.exit("Give the run folder: python video_angle_sync_homography2.py <folder> "
                 "(or set RUN_FOLDER)")
    folder = args.folder
    if not os.path.isdir(folder):
        sys.exit(f"Folder not found: {folder}")

    fieldnames, force, targets = read_force_csv(os.path.join(folder, FORCE_CSV_NAME))
    positions = sorted(force)
    if not positions:
        sys.exit("The force CSV contains no data.")
    videos = {p: os.path.join(folder, VIDEO_NAME_FORMAT.format(p)) for p in positions}
    other = "right" if POSITIVE_ANGLE_DIRECTION == "left" else "left"
    cells = sorted({s["load_cell"] for p in positions for s in force[p]})
    print(f"Folder: {folder}")
    print(f"Load cells: {cells}. Sync force event: {SYNC_FORCE_EVENT}.")
    print("Positions:")
    for p in positions:
        print(f"  {p:3d}: {targets_text(targets[p])}")
    print(f"Motion model: {MOTION_MODEL}. In-plane angle from: {ANGLE_METHOD}.")
    if CAMERA_FOCAL_LENGTH_PX is None and MOTION_MODEL != "euclidean":
        print("  (no CAMERA_FOCAL_LENGTH_PX: small error possible when the part is off the "
              "image centre AND tilted, see the top of the file)")
    print(f"Angle sign: angle_deg > 0 = bending to the "
          f"{POSITIVE_ANGLE_DIRECTION.upper()} of the image "
          f"({'counter-clockwise' if ANGLE_SIGN > 0 else 'clockwise'} on the image), "
          f"< 0 = {other.upper()}.")

    # Origin image (start of the first video) and outline of the moving part
    ref_bgr = read_reference_image(videos[positions[0]])
    polygon = get_polygon(folder, ref_bgr)
    tracker = JointTracker(ref_bgr, polygon)

    # 1) In-plane angle of every frame of every video
    results = {}
    for p in positions:
        print(f"Tracking video of position {p}: {os.path.basename(videos[p])}")
        results[p] = track_video(videos[p], tracker, p)

    # 2) Synchronization of each position
    print("Synchronizing...")
    syncs = {p: synchronize(p, force[p], results[p], targets[p]) for p in positions}

    # 3) CSV files
    write_angle_csv(os.path.join(folder, ANGLE_CSV_NAME), positions, results)
    write_combined_csv(os.path.join(folder, COMBINED_CSV_NAME), fieldnames, positions,
                       force, results, syncs)
    write_sync_summary(os.path.join(folder, SYNC_SUMMARY_CSV_NAME), positions, results, syncs)
    print(f"Saved: {ANGLE_CSV_NAME}, {COMBINED_CSV_NAME}, {SYNC_SUMMARY_CSV_NAME}")

    # 4) Visual checks
    if SAVE_SYNC_PLOTS:
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
        except ImportError:
            plt = None
            print("WARNING: matplotlib not installed, sync plots skipped "
                  "(pip install matplotlib)")
        if plt is not None:
            for p in positions:
                save_sync_plot(plt, os.path.join(folder, SYNC_PLOT_NAME_FORMAT.format(p)),
                               p, force[p], results[p], syncs[p])
            print("Sync plots saved.")
    if SAVE_TRACKING_VIDEOS:
        for p in positions:
            save_tracking_video(videos[p],
                                os.path.join(folder, TRACKED_VIDEO_NAME_FORMAT.format(p)),
                                p, results[p], polygon, syncs[p])
    print("Done.")


if __name__ == "__main__":
    main()
