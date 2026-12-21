#!/usr/bin/env python
"""
video_angle_sync2.py - post-processing of one run of force_test2.py (2 motors, several
load cells). Same as video_angle_sync.py (which is for force_test.py), except for
reading the new CSV, the choice of the force event used for the synchronization
(SYNC_FORCE_EVENT) and the plots (all the load cells on one graph). The angle is measured
exactly as in video_angle_sync.py.

INPUT: the run folder written by force_test2.py, containing
    force_test_2.csv   one row per load cell value: position_number, motor1_target_deg,
                       motor2_target_deg, load_cell, raw_value, motor_stopped, phase, time_s
    video_1.mp4, video_2.mp4, ...      (video_n = position number n)

OUTPUT (written in the same folder):
    joint_angles.csv   one line per video frame:
                       position_number, frame_index, video_time_s, angle_deg,
                       ecc_correlation, tracking_ok
    force_angle.csv    one line per load cell value: all the columns of
                       force_test_2.csv + video_time_s, frame_index, angle_deg,
                       frame_tracking_ok (the load cells stay mixed, use the
                       load_cell column to separate them)
    sync_summary.csv   how each position was synchronized (one line per position,
                       with the motor targets)
    joint_roi.json     outline of the moving part, reused at the next run
    (optional) video_n_tracked.mp4   tracking check: tracked outline drawn on the video
    (optional) sync_position_n.png   sync check: every load cell and the angle on the same
                                     time axis; the title gives the motor targets

HOW THE ANGLE IS MEASURED
    1. The first REFERENCE_NUM_FRAMES frames of video_1 (joint at rest, during
       the camera pre-roll) are averaged: this is the ORIGIN image.
    2. On this image you click the outline of the RIGID moving part (the black
       piece above the flexible lattice). It is saved in joint_roi.json.
    3. For every frame, OpenCV's ECC algorithm (cv2.findTransformECC) finds the
       rotation + translation that best maps the current frame onto the origin
       image, using ONLY the pixels of the moving part (the static checkerboard
       is ignored). The rotation of that transform is the joint angle.
       Each frame starts from the previous frame's result, so the tracking
       follows the motion smoothly.
    angle_deg > 0 = counter-clockwise on the image (ANGLE_SIGN flips it).

HOW FORCE AND VIDEO ARE SYNCHRONIZED (per position)
    * Force side: the moment the motor that moves the tracked angle starts going back
      to its origin, read from the phase column of force_test_2.csv (SYNC_FORCE_EVENT):
        "motor2_back" (default): start of phase back_motor2 (or back_both)
        "motor1_back"          : start of phase back_motor1 (or back_both)
        "end_of_hold"          : motor_stopped True -> False, i.e. the first motor
                                 starts going back (= video_angle_sync.py)
      With MOVE_MODE = "one_at_a_time" in force_test2.py, the motors come back one
      after the other: if the camera sees the joint moved by the motor that comes back
      SECOND, "end_of_hold" would match the video with the wrong motor. If the chosen
      motor does not move at a position (target = origin), the end of the hold is used.
      All the load cells share the same clock (time_s), so one event per position
      synchronizes all of them.
    * Video side: the frame where the angle leaves the "hold" plateau (stable
      for STABLE_WINDOW_S seconds, far from zero) by more than
      ANGLE_CHANGE_THRESHOLD_DEG, moving back towards zero. Optionally it is then
      refined backwards to the first frame that left the plateau's noise band.
    * offset = video_time(event) - force_time(event);
      every force value is placed at video_time = time_s + offset, and the
      angle at that time is interpolated between frames.
    * The detection is only accepted near the time expected from force_test2.py
      (camera pre-roll), otherwise the expected time is used (see constants).

USAGE
    python video_angle_sync2.py <run_folder>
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

import cv2
import numpy as np

# ============================ CONSTANTS TO EDIT ============================
# --- Input / output ---
RUN_FOLDER = None                    # used when no folder is given on the command line
FORCE_CSV_NAME = "force_test_2.csv"
VIDEO_NAME_FORMAT = "video_{}.mp4"   # {} = position number (same as force_test2.py)
ANGLE_CSV_NAME = "joint_angles.csv"
COMBINED_CSV_NAME = "force_angle.csv"
SYNC_SUMMARY_CSV_NAME = "sync_summary.csv"
ROI_FILE_NAME = "joint_roi.json"

# --- Outline of the moving part (rigid piece above the flexible lattice) ---
ROI_POLYGON = None          # None = use ROI_FILE_NAME if it exists, otherwise click it.
                            # Or give the points in pixels, e.g.
                            # [(483, 355), (705, 345), (705, 425), (520, 432)]
REUSE_SAVED_ROI = True      # False = always ask to click the outline again
MASK_DILATE_PX = 12         # grow the outline by this many pixels so the part's edges
                            # (contrast with the background) are used. 0 = exact outline,
                            # negative = shrink it.
                            # 12 (2026-12-21): the black piece has no texture inside, only
                            # its edges can be tracked; 12 px still covers them when the
                            # outline is clicked up to ~10 px inside the piece.
ROI_ZOOM = 2                # zoom of the image when clicking the outline: 1 = no zoom,
                            # 2 = twice as big, ... (decimals allowed, e.g. 1.5 or 0.5).
                            # Clicks are converted back to video pixels automatically.

# --- Origin (reference) image and angle convention ---
REFERENCE_NUM_FRAMES = 5         # first frames of video_1 averaged to build the origin image
REFERENCE_MODE = "each_video"    # "each_video" : angle = 0 at the start of every video
                                 #                (like the load cell, tared before each position)
                                 # "first_video": every angle is measured from the start of
                                 #                video_1 (shows residual deformation)
ANGLE_SIGN = 1                   # +1: counter-clockwise on the image = positive. -1 to flip.

# --- Tracking (ECC alignment, rotation + translation) ---
PROCESS_SCALE = 1.0         # < 1 to go faster on big videos (e.g. 0.5); the angle does not
                            # depend on the scale, only the precision decreases a little
TRACK_MARGIN_PX = 120       # area searched in each frame = outline bounding box + this
                            # margin (pixels at full scale). Must cover the max displacement.
ECC_MAX_ITERATIONS = 30
ECC_EPSILON = 1e-4
ECC_GAUSS_FILTER_SIZE = 5   # smoothing applied by ECC before aligning (odd number)
ECC_MIN_CORRELATION = 0.4   # below this, the frame is flagged tracking_ok = False and
                            # is not used for the synchronization / interpolation
USE_MOTION_PREDICTION = True  # start each frame from a linear extrapolation of the two
                              # previous frames (helps during fast movements)

# --- Synchronization ---
SYNC_FORCE_EVENT = "motor2_back"  # force-side event matched with the return seen on the video
                                  # (see the top of the file):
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
                                  # (so the rest position at 0 is never used)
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
TRACKED_VIDEO_NAME_FORMAT = "video_{}_tracked.mp4"
TRACKED_VIDEO_CODEC = "mp4v"
SAVE_SYNC_PLOTS = True            # needs matplotlib (skipped with a warning if missing)
SYNC_PLOT_NAME_FORMAT = "sync_position_{}.png"
LOAD_CELL_COLORS = ["tab:blue", "tab:green", "tab:purple", "tab:brown", "tab:pink"]
                                  # load cell 1, 2, 3... in the sync plots (the angle is orange)

FALLBACK_FPS = 30.0               # used only if a video does not report its fps
PROGRESS_EVERY_N_FRAMES = 100
# ===========================================================================


SYNC_FORCE_EVENTS = ("motor2_back", "motor1_back", "end_of_hold")
FORCE_EVENT_TIMES = ("midpoint", "last_true", "first_false")
REQUIRED_COLUMNS = ("position_number", "motor1_target_deg", "motor2_target_deg", "load_cell",
                    "raw_value", "motor_stopped", "phase", "time_s")


# ------------------------------ Small helpers ------------------------------
def check_settings():
    if SYNC_FORCE_EVENT not in SYNC_FORCE_EVENTS:
        sys.exit(f"SYNC_FORCE_EVENT must be one of {SYNC_FORCE_EVENTS}")
    if FORCE_EVENT_TIME not in FORCE_EVENT_TIMES:
        sys.exit(f"FORCE_EVENT_TIME must be one of {FORCE_EVENT_TIMES}")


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


def params_to_warp(theta, tx, ty):
    """(rotation rad, tx, ty) -> 2x3 Euclidean warp matrix."""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s, tx], [s, c, ty]], dtype=np.float32)


def video_fps(cap):
    fps = cap.get(cv2.CAP_PROP_FPS)
    if not fps or not math.isfinite(fps) or fps <= 0:
        print(f"  WARNING: fps not readable, using {FALLBACK_FPS}")
        return FALLBACK_FPS
    return float(fps)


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
                     "force_test2.py? (for force_test.csv, use video_angle_sync.py)")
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

    print("\nClick the outline of the RIGID moving part (the black piece above the lattice):")
    print("  left click = add a point, right click = remove the last point,")
    print("  'r' = restart, Enter/Space = done (3 points minimum), Esc = quit.")
    print("  Stay on the rigid piece: avoid the flexible lattice and, if possible, the string.")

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
    """Finds, for each frame, the rotation + translation of the moving part
    relative to the origin image, with cv2.findTransformECC.

    Trick: ECC only accepts a mask for its *input* image. So the origin image is
    given as input (with the mask of the moving part) and the current frame as
    template. The warp W found maps current-frame pixels onto origin pixels:
        p_origin = R(theta) * p_current + t
    With image axes (y downwards), theta > 0 means the part turned
    counter-clockwise on screen.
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
        m = int(round(TRACK_MARGIN_PX * s))
        self.box = (max(0, xs.min() - m), max(0, ys.min() - m),
                    min(w, xs.max() + 1 + m), min(h, ys.max() + 1 + m))
        self.criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT,
                         ECC_MAX_ITERATIONS, ECC_EPSILON)
        self.reset()

    def reset(self):
        self.prev = None
        self.prev2 = None
        self.last_good = (0.0, 0.0, 0.0)

    def track(self, frame_bgr):
        """Returns ((theta_rad, tx, ty), correlation) or (None, nan) on failure."""
        gray = to_gray(frame_bgr)
        x0, y0, x1, y1 = self.box
        tmpl = np.ascontiguousarray(gray[y0:y1, x0:x1])
        offset = np.array([x0, y0], dtype=np.float32)

        if USE_MOTION_PREDICTION and self.prev is not None and self.prev2 is not None:
            guess = tuple(2 * a - b for a, b in zip(self.prev, self.prev2))
        else:
            guess = self.last_good
        warp = params_to_warp(*guess)
        # the template is a crop of the frame: p_current = p_crop + offset
        warp[:, 2] = warp[:, :2] @ offset + warp[:, 2]

        try:
            cc, warp = cv2.findTransformECC(tmpl, self.ref, warp, cv2.MOTION_EUCLIDEAN,
                                            self.criteria, self.mask, ECC_GAUSS_FILTER_SIZE)
        except cv2.error:
            self.prev = self.prev2 = None
            return None, float("nan")

        t = warp[:, 2] - warp[:, :2] @ offset
        params = (math.atan2(float(warp[1, 0]), float(warp[0, 0])), float(t[0]), float(t[1]))
        self.prev2, self.prev = self.prev, params
        self.last_good = params
        return params, float(cc)


def track_video(path, tracker, position):
    cap = cv2.VideoCapture(path)
    if not cap.isOpened():
        raise RuntimeError(f"Cannot open video {path}")
    fps = video_fps(cap)
    n_total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0)
    tracker.reset()
    params_list, cc_list = [], []
    t0 = time.time()
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        params, cc = tracker.track(frame)
        params_list.append(params)
        cc_list.append(cc)
        if len(params_list) % PROGRESS_EVERY_N_FRAMES == 0:
            print(f"  position {position}: frame {len(params_list)}/{n_total or '?'} "
                  f"({time.time() - t0:.0f} s)")
    cap.release()

    n = len(params_list)
    times = np.arange(n, dtype=np.float64) / fps
    raw = np.array([ANGLE_SIGN * math.degrees(p[0]) if p is not None else np.nan
                    for p in params_list], dtype=np.float64)
    cc = np.array(cc_list, dtype=np.float64)
    with np.errstate(invalid="ignore"):
        ok = np.isfinite(raw) & np.isfinite(cc) & (cc >= ECC_MIN_CORRELATION)

    # angle zero
    if REFERENCE_MODE == "each_video":
        start = raw[ok][:REFERENCE_NUM_FRAMES]
        if len(start) == 0:
            start = raw[np.isfinite(raw)][:REFERENCE_NUM_FRAMES]
        zero = float(np.median(start)) if len(start) else 0.0
    else:
        zero = 0.0
    angles = raw - zero

    print(f"  position {position}: {n} frames at {fps:.2f} fps, "
          f"{np.count_nonzero(ok)} tracked OK, start angle vs video_1 = "
          f"{(float(np.median(raw[ok][:REFERENCE_NUM_FRAMES])) if np.any(ok) else float('nan')):+.2f} deg")
    return {"fps": fps, "times": times, "angles": angles, "cc": cc, "ok": ok,
            "params": params_list}


# ---------------------------- Synchronization ------------------------------
def find_return_onset(times, angles, ok, fps, expected_t):
    """Find the frame where the joint starts going back to the origin.

    Walks through the valid frames. The 'plateau' is updated each time the
    window of STABLE_WINDOW_S seconds ending at the current frame is stable
    (range <= STABLE_MAX_RANGE_DEG) and far from zero (>= MIN_HOLD_ANGLE_DEG).
    A candidate is the first frame after a plateau whose angle differs from it
    by >= ANGLE_CHANGE_THRESHOLD_DEG towards zero.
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


def synchronize(position, samples, res, targets):
    """Returns a dict with the offset (video_time = force time_s + offset) and details.
    targets = (motor 1 target, motor 2 target) in deg, kept for the outputs."""
    t_force, event_name = force_sync_event(samples)
    times, angles, ok, fps = res["times"], res["angles"], res["ok"], res["fps"]
    info = {"position": position, "targets": targets, "force_event": event_name or "",
            "force_event_time_s": t_force, "video_event_time_s": None,
            "video_event_frame": None, "plateau_angle_deg": None, "candidates": 0}
    where = f"position {position} ({targets_text(targets)})"

    if t_force is None:
        print(f"  WARNING {where}: no motor starts going back in the force CSV (phase "
              f"column), using EXPECTED_VIDEO_DELAY_S")
        info["offset_s"] = EXPECTED_VIDEO_DELAY_S + SYNC_CORRECTION_S
        info["method"] = "expected delay (no return in force CSV)"
        return info

    expected_t = t_force + EXPECTED_VIDEO_DELAY_S
    best, n_found = find_return_onset(times, angles, ok, fps, expected_t)
    info["candidates"] = n_found
    if best is None:
        print(f"  WARNING {where}: return not detected in the video "
              f"({n_found} candidate(s), none near {expected_t:.2f} s). "
              f"Using EXPECTED_VIDEO_DELAY_S. Check the thresholds / the tracking video.")
        info["offset_s"] = EXPECTED_VIDEO_DELAY_S + SYNC_CORRECTION_S
        info["method"] = "expected delay (not detected)"
        return info

    t_video = float(times[best["onset"]])
    info.update({"video_event_time_s": t_video, "video_event_frame": best["onset"],
                 "plateau_angle_deg": best["plateau"],
                 "offset_s": t_video - t_force + SYNC_CORRECTION_S, "method": "detected"})
    print(f"  {where}: {event_name} at force t = {t_force:.3f} s, return seen on the video "
          f"at t = {t_video:.3f} s (frame {best['onset']}, plateau {best['plateau']:+.2f} deg) "
          f"-> offset {info['offset_s']:+.3f} s (expected ~{EXPECTED_VIDEO_DELAY_S:+.2f} s)")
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
                    "ecc_correlation", "tracking_ok"])
        for p in positions:
            r = results[p]
            for i in range(len(r["times"])):
                w.writerow([p, i, fmt(r["times"][i]), fmt(r["angles"][i]),
                            fmt(r["cc"][i]), bool(r["ok"][i])])


def write_combined_csv(path, fieldnames, positions, force, results, syncs):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(list(fieldnames) + ["video_time_s", "frame_index", "angle_deg",
                                       "frame_tracking_ok"])
        for p in positions:
            offset = syncs[p]["offset_s"]
            for s in force[p]:
                vt = s["time_s"] + offset
                angle, idx, frame_ok = angle_at(vt, results[p])
                w.writerow([s["row"].get(k, "") for k in fieldnames]
                           + [fmt(vt), "" if idx is None else idx, fmt(angle),
                              "" if frame_ok is None else frame_ok])


def write_sync_summary(path, positions, results, syncs):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["position_number", "motor1_target_deg", "motor2_target_deg",
                    "force_event", "force_event_time_s", "video_event_time_s",
                    "video_event_frame", "plateau_angle_deg", "offset_s", "method",
                    "candidates_found", "n_frames", "fps", "frames_tracked_ok_percent"])
        for p in positions:
            s, r = syncs[p], results[p]
            n = len(r["times"])
            w.writerow([p, s["targets"][0], s["targets"][1], s["force_event"],
                        fmt(s["force_event_time_s"]), fmt(s["video_event_time_s"]),
                        "" if s["video_event_frame"] is None else s["video_event_frame"],
                        fmt(s["plateau_angle_deg"]), fmt(s["offset_s"]), s["method"],
                        s["candidates"], n, fmt(r["fps"], 3),
                        fmt(100.0 * np.count_nonzero(r["ok"]) / n if n else float("nan"), 1)])


def put_text(img, text, org, color=(255, 255, 255), scale=0.5):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def save_tracking_video(in_path, out_path, position, res, polygon, sync):
    """Copy of the video with the origin outline (grey) and the tracked outline
    (green = OK, red = low correlation), the angle, and the sync frame marked."""
    cap = cv2.VideoCapture(in_path)
    if not cap.isOpened():
        print(f"  WARNING: cannot reopen {in_path} for the tracking video")
        return
    fps = res["fps"]
    s = PROCESS_SCALE
    ref_pts = polygon * s
    origin_pts = np.round(polygon).astype(np.int32)
    onset = sync.get("video_event_frame")
    mark_len = max(1, int(round(0.5 * fps)))
    writer = None
    i = 0
    while i < len(res["params"]):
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
        p = res["params"][i]
        if p is not None:
            th, tx, ty = p
            c, sn = math.cos(th), math.sin(th)
            R = np.array([[c, -sn], [sn, c]])
            cur = ((ref_pts - np.array([tx, ty])) @ R) / s  # R^T (p - t), back to full scale
            color = (0, 220, 0) if res["ok"][i] else (0, 0, 255)
            cv2.polylines(frame, [np.round(cur).astype(np.int32)], True, color, 2, cv2.LINE_AA)
        a = res["angles"][i]
        a_txt = f"{a:+.2f} deg" if math.isfinite(a) else "--"
        put_text(frame, f"pos {position}: {targets_text(sync['targets'])}", (10, 22))
        put_text(frame, f"frame {i}  t={res['times'][i]:.2f} s  angle {a_txt}", (10, 44))
        if onset is not None and onset <= i < onset + mark_len:
            put_text(frame, "RETURN START (sync frame)", (10, 70), (0, 255, 255), 0.7)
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
    ax2.set_ylabel("angle (deg)", color="tab:orange")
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
                  f"offset {offset:+.3f} s ({sync['method']})")
    fig.tight_layout()
    fig.savefig(out_path, dpi=120)
    plt.close(fig)


# ---------------------------------- Main -----------------------------------
def main():
    check_settings()
    parser = argparse.ArgumentParser(
        description="Joint angle from videos + sync with the force CSV of force_test2.py")
    parser.add_argument("folder", nargs="?", default=RUN_FOLDER,
                        help="run folder containing force_test_2.csv and video_n.mp4")
    args = parser.parse_args()
    if not args.folder:
        sys.exit("Give the run folder: python video_angle_sync2.py <folder> (or set RUN_FOLDER)")
    folder = args.folder
    if not os.path.isdir(folder):
        sys.exit(f"Folder not found: {folder}")

    fieldnames, force, targets = read_force_csv(os.path.join(folder, FORCE_CSV_NAME))
    positions = sorted(force)
    if not positions:
        sys.exit("The force CSV contains no data.")
    videos = {p: os.path.join(folder, VIDEO_NAME_FORMAT.format(p)) for p in positions}
    cells = sorted({s["load_cell"] for p in positions for s in force[p]})
    print(f"Folder: {folder}")
    print(f"Load cells: {cells}. Sync force event: {SYNC_FORCE_EVENT}.")
    print("Positions:")
    for p in positions:
        print(f"  {p:3d}: {targets_text(targets[p])}")

    # Origin image (start of the first video) and outline of the moving part
    ref_bgr = read_reference_image(videos[positions[0]])
    polygon = get_polygon(folder, ref_bgr)
    tracker = JointTracker(ref_bgr, polygon)

    # 1) Angle of every frame of every video
    results = {}
    for p in positions:
        print(f"Tracking video of position {p}: {os.path.basename(videos[p])}")
        results[p] = track_video(videos[p], tracker, p)

    # 2) Synchronization of each position
    print("Synchronizing...")
    syncs = {p: synchronize(p, force[p], results[p], targets[p]) for p in positions}

    # 3) CSV files
    angle_csv = os.path.join(folder, ANGLE_CSV_NAME)
    combined_csv = os.path.join(folder, COMBINED_CSV_NAME)
    summary_csv = os.path.join(folder, SYNC_SUMMARY_CSV_NAME)
    write_angle_csv(angle_csv, positions, results)
    write_combined_csv(combined_csv, fieldnames, positions, force, results, syncs)
    write_sync_summary(summary_csv, positions, results, syncs)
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