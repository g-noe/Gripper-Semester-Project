#!/usr/bin/env python
"""
limit_test2.py - finds the MAXIMUM ANGLE of a joint (end of its stroke), LIVE, in ONE
direction of the 2-motor / 3-load-cell bench. Same test as limit_test.py; DIRECTION chooses
which motor pulls, which way it turns and which load cell is read.

DIRECTION ("left", "right" or "middle"; table DIRECTIONS in the constants)
    Each direction has the motor that pulls in that direction (its ID on the bus), the sign
    of its rotation (+1 / -1) and the load cell that measures the force in that direction.
    Only that motor is driven (the other motor gets no command at all) and only that load
    cell is used (the values of the others are ignored). To test another direction, run
    the script again with another DIRECTION. The output folder name ends with it.
    Load cells: Arduino running ReadLoadCell2.ino. Both of its formats are read (one line
    per value, "Value 2: -1532", or one line with all the values, "Values: -1532 870 12");
    the tare command tares all of them. Before anything moves, the chosen load cell must
    send a value within LOADCELL_CHECK_S: without forces, MAX_STRING_FORCE_N could not stop
    the motor.
    The angle is measured in the image plane, so the camera must see the joint bend in the
    chosen direction. In test3 (force_test2.py), motor 1 alone changed the in-plane angle
    by less than 0.3 deg: with the camera at that place, no stiffness can be measured in
    the "middle" direction and only the safety stops (MAX_STRING_FORCE_N, motor_stalled,
    travel_end) would stop the motor.

The Feetech HLS servo pulls the joint SLOWLY while the camera films it and the load cell
(HX711 via Arduino) is read. The angle of the moving part is measured LIVE with the same
method as video_angle_sync.py: ECC alignment (rotation + translation) of the clicked
outline of the moving part with the origin image. No homography / out-of-plane correction:
for joints that bend in the image plane. When the joint becomes much stiffer than at the
start of the loading (tangent stiffness dF/dangle >= STIFFNESS_RATIO x the initial
stiffness), it has reached its maximum stroke: the motor stops, waits HOLD_AT_LIMIT_S,
then goes back to the origin. Force and angle are recorded during the
outward AND the return movements, until the origin is reached again.

SEQUENCE
    1. Open the motor, the load cell and the camera (the chosen load cell must send values),
       go to the origin (nothing recorded).
    2. A live camera image (average of REFERENCE_NUM_FRAMES frames) is shown: click the
       outline of the moving part, as in video_angle_sync.py. Nothing moves before that.
    3. Check: a few new live frames are tracked. The joint is at rest, so the tracking must
       be OK, the angles must agree with each other (PRECHECK_MAX_SPREAD_DEG) and stay
       close to the origin image (PRECHECK_MAX_OFFSET_DEG), otherwise the test stops before
       moving. The angle zero is set there. The analysis time per frame is printed.
    4. Tare (confirmed by the Arduino).
    5. Recording starts (load cell + live angle), PRE_ROLL_S at rest, then the motor turns
       SLOWLY by up to MOTOR_TRAVEL_DEG, on the side given by DIRECTION (outward movement).
    6. The motor stops as soon as the limit is detected (or a safety condition, see STOP
       REASONS).
    7. HOLD_AT_LIMIT_S at the limit (recording), return to the origin (recording),
       POST_ROLL_S at the origin, end of the recording.
    8. Everything is computed and saved at the origin (nothing slow while moving): CSV
       files, plot, tracked video.

LIVE ANGLE AND FORCE - ANGLE PAIRS
    * Each camera frame is timestamped (time.perf_counter) as soon as its image is
      received, before its angle is computed. Only 1 frame out of ANALYSE_EVERY_N_FRAMES
      is analysed (1 = all, 2 = 50 %, 4 = 25 %, ...).
      - DirectShow (CAP_DSHOW, the default on Windows): cap.grab() returns at once
        without waiting for a new image; the image arrives, already decoded by Windows,
        when cap.retrieve() returns. So every frame is retrieved (a copy, < 1 ms) and
        timestamped then.
      - Other backends: cap.grab() waits for the RAW image: timestamp right after it,
        and only the analysed frames are decoded (cap.retrieve()).
    * Each load cell value is timestamped (same clock) when the PC receives it.
    * The analysis runs in its own thread. If it is slower than the analysed frame rate,
      frames wait in a queue (the live window and the console show the lag) and are
      dropped when the queue is full: then increase ANALYSE_EVERY_N_FRAMES.
    * Pairs (limit_test.csv, one line per force value): the angle at the time of the
      force value is interpolated between the two analysed frames around it.

LIMIT DETECTION: TANGENT STIFFNESS (only during the outward movement)
    Near the end of its stroke the joint gets much stiffer, but its angle never stops
    completely (the TPU keeps bending and creeps under load). So the limit is where the
    stiffness rises, not where the angle stops. All angles below are |angle_deg|.
    1. Initial stiffness k0 (N/deg): slope of a straight-line fit of F_T vs angle over the
       force values with INITIAL_FORCE_RANGE_N[0] <= F_T <= INITIAL_FORCE_RANGE_N[1], from
       the start of the outward movement until F_T first reaches INITIAL_FORCE_RANGE_N[1]
       (angle at each force time interpolated between the analysed frames). Measured in
       each test and printed, or fixed with INITIAL_STIFFNESS_N_PER_DEG.
    2. Tangent stiffness k = dF_T / dangle after each analysed frame, over the last
       STIFFNESS_WINDOW_S: k = slope of F_T(t) / slope of angle(t) (straight-line fits of
       the force values and of the "ok" frames of the window). If the angle no longer
       increases while F_T rises, k = infinite (hard stop). k describes the MIDDLE of the
       window. A window gives a k only if it starts after F_T reached
       INITIAL_FORCE_RANGE_N[1], lies fully in the outward movement, holds at least
       LIMIT_MIN_FRAMES "ok" frames and LIMIT_MIN_FORCE_SAMPLES force values, and F_T rose
       by at least LIMIT_MIN_FORCE_RISE_N in it (the motor still pulls: a stalled motor or
       the end of the travel cannot fake a limit).
    3. Limit: k >= STIFFNESS_RATIO x k0 at every analysed frame for STIFFNESS_CONFIRM_S.
    The max angle is REACHED at the middle of the first window of that run; max angle =
    the angle of that window's straight-line fit at that time. The force value closest to
    that time is THE force - angle pair of the max angle (is_max_angle = True in
    limit_test.csv). The detection comes about STIFFNESS_WINDOW_S / 2 +
    STIFFNESS_CONFIRM_S later. The motor keeps pulling meanwhile, so the force still rises:
    these lines have phase = "limit".
    The criterion is relative to k0, so the same STIFFNESS_RATIO can be used for different
    joints. k depends on the loading speed: use the same speed for tests to be compared.
    MAX_STRING_FORCE_N stops the test if the force reaches it first (force_limit).

STOP REASONS (outward movement; stop_reason in limit_summary.csv)
    limit_detected   : normal end (stiffness criterion).
    force_limit      : F_T >= MAX_STRING_FORCE_N (safety).
    motor_stalled    : the motor no longer turns (MOTOR_TORQUE reached, or blocked).
    travel_end       : MOTOR_TRAVEL_DEG reached without detecting the limit.
    tracking_lost    : MAX_FAILED_FRAMES_IN_A_ROW analysed frames in a row not "ok".
    no_camera_frames : no camera frame received for NO_FRAME_TIMEOUT_S.
    analysis_error   : the angle analysis thread crashed (message in the console).
    timeout          : the outward movement took too long.
    user_stop        : Esc or q in the live window, or Ctrl+C.
    When the limit was not detected, the "max angle" saved is the largest angle measured,
    with limit_confirmed = False.

=========================================================================================
ANGLE SIGN (angle_deg = in-plane angle) with POSITIVE_ANGLE_DIRECTION = "left" (default)
    angle_deg > 0 : the moving part turned COUNTER-CLOCKWISE on the camera image.
                    For an upright joint (fixed base at the bottom, moving part on top)
                    this is the joint bending to the LEFT of the image.
    angle_deg < 0 : CLOCKWISE on the image = the joint bending to the RIGHT of the image.
    Left / right are as seen IN THE VIDEO, i.e. from the camera. For someone standing
    behind the joint and facing the camera they are swapped (and also if the camera
    driver mirrors the image).
    Set POSITIVE_ANGLE_DIRECTION = "right" to make RIGHT bending positive instead.
    Same convention as video_angle_sync.py (ANGLE_SIGN = 1).
    Both directions work: the detection uses |angle|, and the direction ("left" /
    "right" of the image) is written in bend_direction (limit_summary.csv). Not to be
    confused with test_direction (= DIRECTION, the direction of the bench that is tested).
    The direction in which the joint bends is set by DIRECTION (motor and sign).
=========================================================================================

FORCES (same conversion as results_analysis2.ipynb, one factor per load cell)
    load cell force  F_L [N] = raw_value / LOAD_CELL_CONVERSION[cell] / 1000 * GRAVITY
                     LOAD_CELL_CONVERSION[cell] in raw per g; cell = load cell of DIRECTION
    string force     F_T [N] = F_L / (2 cos STRING_ANGLE_DEG)   (force applied on the joint)
    All force thresholds below (detection, safety) are on F_T.

OUTPUT: folder <BASE_OUTPUT_DIR>/YYYY-MM-DD_HH-MM-SS_limit_<direction>/ (date and time of
the launch: same convention as force_test.py, plus "_limit_" and DIRECTION), written once
the test is over:
    limit_test.csv       one line per load cell value (outward + return): time_s, phase,
                         motor_stopped, raw_value, F_L, F_T, angle_deg (at that time),
                         nearest analysed frame, motor angle, is_max_angle
    limit_frames.csv     one line per analysed frame: time_s, phase, angle_deg, tracking
                         status, F_T at that time, tangent stiffness of the window ENDING
                         at this frame (stiffness_N_per_deg, stiffness_ratio = k / k0;
                         "inf" = the angle did not increase), in_limit_window (frames used
                         by the detection), is_max_angle
    limit_summary.csv    one line: test direction, motor ID, load cell, max angle, bend
                         direction, force at the max angle, stop reason, times, k0,
                         stiffness threshold, settings used
    limit_plot.png       angle vs force with the max angle marked (+ angle, force and
                         stiffness ratio vs time)
    joint_roi.json       clicked outline (same format as video_angle_sync.py)
    limit_reference.png  origin image with the outline
    limit_tracked.mp4    (optional) the analysed frames with the tracked outline
    time_s = 0 when the recording starts (PRE_ROLL_S before the motor starts).
    phase: rest (before the motor starts), outward, limit (from the max angle reached to
    the motor stop), hold (motor stopped at the limit), return, origin (after the return).

TUNING
    * Analysis too slow (warning before the motor starts, lag in the live window): increase
      ANALYSE_EVERY_N_FRAMES, PROCESS_SCALE = 0.5, a smaller TRACK_MARGIN_PX or fewer
      ECC_MAX_ITERATIONS.
    * Look at the stiffness panel of limit_plot.png and stiffness_ratio in
      limit_frames.csv to choose STIFFNESS_RATIO. Runs of 2026-12-10 (1Dof_L10_R20, speed
      2, 4 s window): k0 = 0.51-0.53 N/deg; 5 x k0 reached at 53-55 deg (F_T 29-33 N,
      detected at 36-41 N); 6 x k0 not always before 50 N, 8 x k0 only once.
    * Limit detected too early: higher STIFFNESS_RATIO, longer STIFFNESS_CONFIRM_S, or a
      longer STIFFNESS_WINDOW_S (less noise, but later detection). The force has a ripple
      (period ~3 s in the 2026-12-10 runs): keep the window longer than that.
    * Limit detected late or never (force_limit): lower STIFFNESS_RATIO (the largest ratio
      reached is printed when the motor stops), or a higher MAX_STRING_FORCE_N. "No
      initial stiffness" = F_T never reached INITIAL_FORCE_RANGE_N[1], or too few values /
      too little angle change in INITIAL_FORCE_RANGE_N. stop_reason motor_stalled =
      MOTOR_TORQUE too low.
    * Tracking problems (status column of limit_frames.csv, limit_tracked.mp4):
      low_correlation = aligned but the image of the part differs from the origin
      (background inside the outline, string, lighting): re-click a tighter outline, or
      lower ECC_MIN_CORRELATION if the outline looks right in the video.
      ecc_failed = the alignment did not converge: larger TRACK_MARGIN_PX, more
      ECC_MAX_ITERATIONS, ECC_GAUSS_FILTER_SIZE 5 -> 7.

USAGE
    python limit_test2.py      (choose DIRECTION first)

REQUIREMENTS
    pip install pyserial opencv-python numpy matplotlib
    opencv-python (not the "headless" build) is needed to click the outline.
    The scservo_sdk folder (the one containing hls.py) next to this script or in its parent.
"""

import bisect
import csv
import json
import math
import os
import queue
import re
import sys
import threading
import time
from collections import Counter, deque
from datetime import datetime

import cv2
import numpy as np
import serial

# Make the folder containing scservo_sdk/ importable (script folder or its parent)
_HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (_HERE, os.path.dirname(_HERE)):
    if _p not in sys.path:
        sys.path.append(_p)

from scservo_sdk import PortHandler, COMM_SUCCESS
from scservo_sdk.hls import hls as HlsPacketHandler  # HLS servo protocol
from scservo_sdk.hls import HLS_TORQUE_ENABLE

# ============================ CONSTANTS TO EDIT ============================
# --- Ports (choose manually) ---
MOTOR_PORT = "COM5"           # both motors are daisy-chained on this port
LOADCELL_PORT = "COM4"        # Arduino port (ReadLoadCell2.ino)

# --- Direction tested (one per run) ---
DIRECTION = "left"           # "left", "right" or "middle" (see DIRECTIONS)
# For each direction: the motor that pulls (its ID on the bus), the sign of its rotation
# (+1 or -1: which way the motor turns) and the load cell that measures the force
# (number sent by ReadLoadCell2.ino: 1 = pins 41/40, 2 = pins 43/42, 3 = pins 45/44 ; not true values).
# In the runs of force_test2.py, motor 2 (ID 2) at + angles loaded load cell 1 and at
# - angles load cell 3; motor 1 (ID 1) pulls with - angles. Which side is "left" and
# which is "right" is a guess: swap them if needed.
DIRECTIONS = {
    "right":  {"motor_id": 2, "sign": -1, "load_cell": 3},
    "left":   {"motor_id": 2, "sign": +1, "load_cell": 1},
    "middle": {"motor_id": 1, "sign": -1, "load_cell": 2},
}

# --- Outward movement (slow) ---
MOTOR_TRAVEL_DEG = 800.0      # largest rotation of the MOTOR from the origin (deg). Only its
                              # size is used: the sign comes from DIRECTIONS. The motor stops
                              # before if the limit is detected: this is only the end of the
                              # travel if nothing is detected.
OUTWARD_SPEED = 2             # servo speed units: 1 unit = 0.732 rpm = 4.39 deg/s of the motor.
                              # 1 = the slowest the servo can do. NEVER 0: for Feetech servos
                              # 0 means FULL speed (refused by the script).
OUTWARD_RAMP_DEG_S = None     # None = continuous movement at OUTWARD_SPEED.
                              # A value (deg/s of the MOTOR) = even slower than speed 1: the goal
                              # position is moved forward little by little at this speed
                              # (e.g. 1.0). Slightly jerky (small steps every MOTOR_POLL_PERIOD_S).
RAMP_SERVO_SPEED = 10         # servo speed used to reach each small step of a ramp

# --- Return movement (recorded too) ---
RETURN_SPEED = 2              # servo speed units (>= 1), as OUTWARD_SPEED
RETURN_RAMP_DEG_S = None      # as OUTWARD_RAMP_DEG_S
HOLD_AT_LIMIT_S = 3.0         # once stopped at the limit: wait this long (recording) before the return
PRE_ROLL_S = 1.0              # recording starts this long before the motor moves (joint at rest)
POST_ROLL_S = 1.0             # recording goes on this long once the origin is reached

# --- Motor settings (for the motor of DIRECTION; its ID is in DIRECTIONS) ---
MOTOR_BAUDRATE = 1000000
POSITIONING_SPEED = 10        # speed of the moves that are NOT recorded (to the origin at the
                              # start, and in case of error)
MOTOR_ACC = 10                # acceleration unit = 8.7 deg/s^2
MOTOR_TORQUE = 1000           # goal torque (HLS). Limits the force the motor can apply!
ORIGIN_POS_STEPS = None       # None = the motor's CURRENT position at launch is the origin,
                              # or a fixed value in steps
STEPS_PER_REV = 4096          # 4096 steps = 360 deg
SERVO_SPEED_UNIT_RPM = 0.732  # 1 servo speed unit (HLS)
CHECK_POSITION_RANGE = False  # True: refuse a travel outside POSITION_MIN/MAX_STEPS
POSITION_MIN_STEPS = 0
POSITION_MAX_STEPS = 4095
PROTOCOL_LIMIT_STEPS = 32767  # the servo command is 15 bits + sign: always enforced
MOTOR_POLL_PERIOD_S = 0.05    # the motor position is read (and a ramp updated) this often
ARRIVAL_TOL_STEPS = 5         # a move is finished when the motor is this close to its goal
STALL_WINDOW_S = 1.0          # motor stalled if its position changes by less than
STALL_TOL_STEPS = 3           #   STALL_TOL_STEPS over STALL_WINDOW_S (the window is made longer
                              #   automatically for very slow movements)
MOVE_TIMEOUT_FACTOR = 2.0     # a recorded move times out after FACTOR x its expected duration
MOVE_TIMEOUT_EXTRA_S = 30.0   #   + EXTRA_S
POSITIONING_TIMEOUT_S = 60.0  # timeout of the moves that are not recorded

# --- Limit detection: tangent stiffness (see "LIMIT DETECTION" at the top of the file) ---
ANALYSE_EVERY_N_FRAMES = 2    # analyse 1 camera frame out of N: 1 = all, 2 = 50 %, 4 = 25 %...
INITIAL_FORCE_RANGE_N = (2.0, 15.0)  # initial stiffness k0 = slope of a line fit F_T vs angle
                              # over this F_T range (start of the outward movement)
INITIAL_STIFFNESS_N_PER_DEG = None  # None = k0 measured in each test; a value (N/deg) = the
                              # same fixed k0 for every test
INITIAL_MIN_POINTS = 5        # k0 needs at least this many force values in the range...
INITIAL_MIN_ANGLE_SPAN_DEG = 2.0  # ... spanning at least this angle
STIFFNESS_WINDOW_S = 4.0      # tangent stiffness k = dF_T/dangle over the last ... s (line fits
                              # of F_T(t) and angle(t)). Longer = less noise, later detection.
                              # Keep it longer than the force ripple (~3 s period)
STIFFNESS_RATIO = 5.0         # max angle reached when k >= STIFFNESS_RATIO x k0
STIFFNESS_CONFIRM_S = 1.0     # ... at every analysed frame for this long
LIMIT_MIN_FORCE_RISE_N = 0.5  # a window gives a k only if F_T rose by at least this in it
                              # (line fit): the motor must still pull
LIMIT_MIN_FORCE_SAMPLES = 8   # minimum number of force values in the window (load cell ~4.5 /s)
LIMIT_MIN_FRAMES = 10         # minimum number of "ok" analysed frames in the window
MAX_STRING_FORCE_N = 50.0     # safety: stop the outward move if F_T >= this (None = no limit)
MAX_FAILED_FRAMES_IN_A_ROW = 30  # safety: stop if this many analysed frames in a row are not "ok"
NO_FRAME_TIMEOUT_S = 2.0      # safety: stop if no camera frame arrives for this long
NEGATIVE_FORCE_WARNING_N = 1.0  # warn once if F_T < -this (sign of LOAD_CELL_CONVERSION wrong?)

# --- Load cell conversion ---
LOAD_CELL_CONVERSION = {1: -715.0, 2: -700.0, 3: -730.0}  # raw value per gram, for each
                              # load cell (number sent by ReadLoadCell2.ino). Only the one of
                              # the load cell of DIRECTION is used.
GRAVITY = 9.81                # m/s^2
STRING_ANGLE_DEG = 80.0       # theta in F_T = F_L / (2 cos theta)

# --- Arduino / load cell ---
LOADCELL_BAUDRATE = 115200
ARDUINO_BOOT_WAIT_S = 3.0     # Arduino usually resets when the port is opened
TARE_COMMAND = b"T"
TARE_DONE_REPLY = "TARE_DONE"
TARE_TIMEOUT_S = 10.0
LOADCELL_CHECK_S = 5.0        # before anything moves, the chosen load cell must send a value
                              # within this time (otherwise the script stops)

# --- Camera ---
CAMERA_INDEX = 1              # index of the ELP camera (may change with the USB hub)
CAMERA_BACKEND = cv2.CAP_DSHOW if sys.platform.startswith("win") else cv2.CAP_ANY
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_FPS = 30               # requested; the real rate is measured and printed
CAMERA_WARMUP_S = 2.0         # let auto-exposure settle after opening the camera
CAMERA_BUFFER_SIZE = 1        # driver buffer (frames); ignored by some backends. None = default
FRAME_QUEUE_SIZE = 30         # analysed frames waiting for the analysis; when full, frames are dropped
FRAME_TIME_CORRECTION_S = 0.0 # added to every frame time before pairing with the forces
                              # (positive = frames considered later). 0 = times as received.

# --- Outline of the moving part ---
ROI_POLYGON = None            # None = click it on a live image at every test. Or the points in
                              # pixels, e.g. [(483, 355), (705, 345), (705, 425), (520, 432)]
                              # (the console prints them after a click).
MASK_DILATE_PX = 12           # grow the outline by this many pixels (0 = exact, < 0 = shrink)
                              # 12 (2026-12-21): the black piece has no texture inside, only
                              # its edges can be tracked; 12 px still covers them when the
                              # outline is clicked up to ~10 px inside the piece.
ROI_ZOOM = 2                  # zoom of the image when clicking (1 = none, decimals allowed)
REFERENCE_NUM_FRAMES = 5      # live frames averaged to make the origin image
PRECHECK_NUM_FRAMES = 5       # live frames tracked before moving (joint at rest)
PRECHECK_MAX_SPREAD_DEG = 1.0 # max - min of their angles must be <= this (noise / joint moving)
PRECHECK_MAX_OFFSET_DEG = 2.0 # |median angle| must be <= this (part moved since the origin
                              # image, or outline on the wrong part). Otherwise the test stops.
                              # The median becomes the zero (ZERO_ANGLE_AT_START), so a small
                              # offset does not change the measured angles.
ZERO_ANGLE_AT_START = True    # True: angle = 0 at rest (median of the pre-check frames)

# --- Sign of the in-plane angle (see "ANGLE SIGN" at the top of the file) ---
POSITIVE_ANGLE_DIRECTION = "left"  # "left" : bending to the LEFT of the image (= counter-
                                   #          clockwise on the image) -> angle_deg > 0,
                                   #          bending to the RIGHT (clockwise) -> angle_deg < 0
                                   # "right": bending to the RIGHT of the image -> angle_deg > 0
                                   # (left/right as seen in the video, from the camera)

# --- Angle measurement (ECC, rotation + translation, as video_angle_sync.py) ---
PROCESS_SCALE = 1.0           # < 1 (e.g. 0.5) = faster; the angle does not depend on the
                              # scale, only the precision decreases a little
SEARCH_AREA_FOLLOWS_PART = True  # True: the area searched in each frame is centred on where the
                                 # part is expected (smaller = faster). False: fixed area around
                                 # the origin outline (as video_angle_sync.py, then use a
                                 # TRACK_MARGIN_PX covering the whole movement, e.g. 120)
TRACK_MARGIN_PX = 40          # margin (pixels) added around the part to make the searched area.
                              # Following the part, it must cover the movement between two
                              # analysed frames (small here: the motor is slow)
ECC_MAX_ITERATIONS = 50       # same as video_angle_sync.py
ECC_EPSILON = 1e-4
ECC_GAUSS_FILTER_SIZE = 7     # smoothing applied by ECC before aligning (odd number)
ECC_MIN_CORRELATION = 0.2     # below: status "low_correlation" (not used for the detection
                              # nor for the force - angle pairs)
USE_MOTION_PREDICTION = True  # start each frame from a linear extrapolation of the two previous
RETRY_FROM_LAST_GOOD = True   # if a frame fails (or is below ECC_MIN_CORRELATION) when started
                              # from the prediction, align it again from the last good result

# --- Pairing force <-> angle ---
INTERPOLATE_ANGLE = True      # True: angle interpolated at the force time; False: nearest frame
MAX_PAIR_TIME_DIFF_S = 0.5    # no angle for a force value with no "ok" frame closer than this

# --- Live window and console ---
SHOW_LIVE_WINDOW = True       # live image with the tracked outline; Esc or q = stop the outward move
LIVE_WINDOW_PERIOD_S = 0.1    # refresh period of the live window
CONSOLE_STATUS_PERIOD_S = 2.0 # one status line in the console every ... s while moving
LAG_WARNING_S = 1.0           # warn once if the analysis is late by more than this

# --- Output ---
BASE_OUTPUT_DIR = "."         # a sub-folder YYYY-MM-DD_HH-MM-SS_limit_<direction> is created in it
FOLDER_SUFFIX = "_limit"      # followed by "_" + DIRECTION
LIMIT_CSV_NAME = "limit_test.csv"
FRAMES_CSV_NAME = "limit_frames.csv"
SUMMARY_CSV_NAME = "limit_summary.csv"
ROI_FILE_NAME = "joint_roi.json"
REFERENCE_IMAGE_NAME = "limit_reference.png"
PLOT_NAME = "limit_plot.png"
SAVE_TRACKED_VIDEO = True     # analysed frames kept in RAM as JPEG (~50-100 kB each)
TRACKED_VIDEO_NAME = "limit_tracked.mp4"
TRACKED_VIDEO_CODEC = "mp4v"
TRACKED_VIDEO_JPEG_QUALITY = 85
ANALYSIS_FINISH_TIMEOUT_S = 120.0  # at the end, wait at most this long for the queued frames

# --- Plot ---
PLOT_FORCE = "string"         # "string" = F_T (N), "load_cell" = F_L (N), "raw" = raw value
PLOT_ANGLE_ON_X = False       # False: force on x, angle on y
PLOT_TIME_PANELS = True       # also plot angle, force and stiffness ratio vs time (to check
                              # the detection)
PLOT_FIGSIZE = (12, 7)
PLOT_DPI = 150
# ===========================================================================

# Set from DIRECTIONS[DIRECTION] by apply_direction() at the start of main()
MOTOR_ID = None               # ID of the motor that pulls
LOAD_CELL = None              # number of the load cell that is read
CONVERSION = None             # LOAD_CELL_CONVERSION of that load cell (raw value per gram)
TRAVEL_DEG = None             # MOTOR_TRAVEL_DEG with the sign of the direction

# +1 when a counter-clockwise rotation on the image (= bending to the left) is positive
ANGLE_SIGN = 1 if POSITIVE_ANGLE_DIRECTION == "left" else -1
VALID_STATUSES = ("ok", "low_correlation")   # frames for which an angle is computed
DEG_S_PER_SPEED_UNIT = SERVO_SPEED_UNIT_RPM * 6.0   # rpm -> deg/s (4.39 deg/s per unit)
STOP_KEYS = (27, ord("q"), ord("Q"))
STRING_FACTOR = 2.0 * math.cos(math.radians(STRING_ANGLE_DEG))

# plot: phase -> group, colour of each group (fixed order, never cycled), drawing order
# (the return often lies on top of the limit segment: the limit is drawn above it)
PLOT_GROUPS = (("outward", ("rest", "outward"), "#257de0", 3),
               ("at the limit", ("limit", "hold"), "#00b894", 4),
               ("return", ("return", "origin"), "#f47230", 2))
TEXT_COLOR = "#191919"
TEXT2_COLOR = "#666666"
GRID_COLOR = "#e6e6e6"


# ------------------------------ Small helpers ------------------------------
def check_settings():
    errors = []
    for name in ("OUTWARD_SPEED", "RETURN_SPEED", "POSITIONING_SPEED", "RAMP_SERVO_SPEED"):
        v = globals()[name]
        if not isinstance(v, int) or v < 1:
            errors.append(f"{name} must be an integer >= 1 (0 = FULL speed for Feetech servos)")
    for name in ("OUTWARD_RAMP_DEG_S", "RETURN_RAMP_DEG_S"):
        v = globals()[name]
        if v is not None:
            if not v > 0:
                errors.append(f"{name} must be > 0 or None")
            elif v >= RAMP_SERVO_SPEED * DEG_S_PER_SPEED_UNIT:
                errors.append(f"{name} = {v} deg/s is not slower than RAMP_SERVO_SPEED "
                              f"({RAMP_SERVO_SPEED * DEG_S_PER_SPEED_UNIT:.1f} deg/s): use the "
                              "speed instead, or raise RAMP_SERVO_SPEED")
    if MOTOR_TRAVEL_DEG == 0:
        errors.append("MOTOR_TRAVEL_DEG must not be 0")
    if DIRECTION not in DIRECTIONS:
        errors.append(f"DIRECTION = {DIRECTION!r} must be one of {list(DIRECTIONS)}")
    else:
        d = DIRECTIONS[DIRECTION]
        if d.get("sign") not in (1, -1):
            errors.append(f'DIRECTIONS["{DIRECTION}"]: "sign" must be +1 or -1')
        for key in ("motor_id", "load_cell"):
            if not isinstance(d.get(key), int) or d[key] < 1:
                errors.append(f'DIRECTIONS["{DIRECTION}"]: "{key}" must be an integer >= 1')
    if not LOADCELL_CHECK_S > 0:
        errors.append("LOADCELL_CHECK_S must be > 0")
    if not isinstance(ANALYSE_EVERY_N_FRAMES, int) or ANALYSE_EVERY_N_FRAMES < 1:
        errors.append("ANALYSE_EVERY_N_FRAMES must be an integer >= 1")
    try:
        lo, hi = INITIAL_FORCE_RANGE_N
        if not 0 <= lo < hi:
            raise ValueError
    except (TypeError, ValueError):
        errors.append("INITIAL_FORCE_RANGE_N must be (low, high) with 0 <= low < high")
    else:
        if MAX_STRING_FORCE_N is not None and MAX_STRING_FORCE_N <= hi:
            errors.append("MAX_STRING_FORCE_N must be above INITIAL_FORCE_RANGE_N")
    if INITIAL_STIFFNESS_N_PER_DEG is not None and not INITIAL_STIFFNESS_N_PER_DEG > 0:
        errors.append("INITIAL_STIFFNESS_N_PER_DEG must be > 0 or None")
    if not STIFFNESS_WINDOW_S > 0 or not STIFFNESS_RATIO > 1 or not STIFFNESS_CONFIRM_S >= 0:
        errors.append("STIFFNESS_WINDOW_S must be > 0, STIFFNESS_RATIO > 1 and "
                      "STIFFNESS_CONFIRM_S >= 0")
    for name in ("INITIAL_MIN_POINTS", "LIMIT_MIN_FORCE_SAMPLES", "LIMIT_MIN_FRAMES"):
        v = globals()[name]
        if not isinstance(v, int) or v < 2:
            errors.append(f"{name} must be an integer >= 2")
    if POSITIVE_ANGLE_DIRECTION not in ("left", "right"):
        errors.append('POSITIVE_ANGLE_DIRECTION must be "left" or "right"')
    if PLOT_FORCE not in ("string", "load_cell", "raw"):
        errors.append('PLOT_FORCE must be "string", "load_cell" or "raw"')
    if not isinstance(ECC_GAUSS_FILTER_SIZE, int) or ECC_GAUSS_FILTER_SIZE % 2 == 0:
        errors.append("ECC_GAUSS_FILTER_SIZE must be an odd integer")
    if not isinstance(LOAD_CELL_CONVERSION, dict):
        errors.append("LOAD_CELL_CONVERSION must be a dict {load cell: raw value per gram}")
    else:
        for cell, v in LOAD_CELL_CONVERSION.items():
            if not isinstance(v, (int, float)) or v == 0:
                errors.append(f"LOAD_CELL_CONVERSION[{cell}] must be a number other than 0")
        cell = DIRECTIONS.get(DIRECTION, {}).get("load_cell")
        if cell is not None and cell not in LOAD_CELL_CONVERSION:
            errors.append(f"LOAD_CELL_CONVERSION has no value for load cell {cell} "
                          f"(the load cell of DIRECTION = {DIRECTION!r})")
    if not (0 <= STRING_ANGLE_DEG < 90):
        errors.append("STRING_ANGLE_DEG must be between 0 and 90 (excluded)")
    if not isinstance(FRAME_QUEUE_SIZE, int) or FRAME_QUEUE_SIZE < 1:
        errors.append("FRAME_QUEUE_SIZE must be an integer >= 1")
    if errors:
        sys.exit("Settings error:\n  " + "\n  ".join(errors))


def apply_direction():
    """Motor ID, load cell, its conversion and signed travel of DIRECTION (call after
    check_settings)."""
    global MOTOR_ID, LOAD_CELL, CONVERSION, TRAVEL_DEG
    d = DIRECTIONS[DIRECTION]
    MOTOR_ID, LOAD_CELL = d["motor_id"], d["load_cell"]
    CONVERSION = float(LOAD_CELL_CONVERSION[LOAD_CELL])
    TRAVEL_DEG = d["sign"] * abs(MOTOR_TRAVEL_DEG)


def fmt(x, digits=4):
    """Number -> text for the CSV; empty cell for NaN / None."""
    if x is None:
        return ""
    if isinstance(x, (bool, np.bool_)):
        return str(bool(x))
    try:
        if not math.isfinite(x):
            return ""
    except TypeError:
        return str(x)
    return f"{x:.{digits}f}"


def deg_to_steps(deg):
    return int(round(deg * STEPS_PER_REV / 360.0))


def steps_to_deg(steps):
    return steps * 360.0 / STEPS_PER_REV


def forces_from_raw(raw):
    """raw value (number or array) of LOAD_CELL -> (F_L, F_T) in newtons."""
    f_l = np.asarray(raw, dtype=np.float64) / CONVERSION / 1000.0 * GRAVITY + 0.0
    return f_l, f_l / STRING_FACTOR + 0.0


def string_force(raw):
    return float(forces_from_raw(raw)[1])


def direction_name(angle_deg):
    """'left' / 'right' (of the image) for a signed angle_deg; '' if 0 or not a number."""
    if angle_deg is None or not math.isfinite(angle_deg) or angle_deg == 0:
        return ""
    counter_clockwise = (angle_deg > 0) == (ANGLE_SIGN > 0)
    return "left" if counter_clockwise else "right"


def to_gray(frame):
    """BGR (uint8 or float) image -> float32 grayscale at PROCESS_SCALE."""
    gray = cv2.cvtColor(frame.astype(np.float32), cv2.COLOR_BGR2GRAY)
    if PROCESS_SCALE != 1.0:
        gray = cv2.resize(gray, None, fx=PROCESS_SCALE, fy=PROCESS_SCALE,
                          interpolation=cv2.INTER_AREA)
    return np.ascontiguousarray(gray, dtype=np.float32)


def put_text(img, text, org, color=(255, 255, 255), scale=0.5):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def draw_outline(img, W, polygon, ok):
    """Origin outline (grey) and tracked outline (green = ok, red = low correlation)."""
    cv2.polylines(img, [np.round(polygon).astype(np.int32)], True, (170, 170, 170), 1,
                  cv2.LINE_AA)
    if W is None:
        return
    s = PROCESS_SCALE
    try:
        cur = cv2.perspectiveTransform((polygon * s).reshape(-1, 1, 2).astype(np.float64),
                                       np.linalg.inv(W)).reshape(-1, 2) / s
    except (np.linalg.LinAlgError, cv2.error):
        return
    if np.all(np.isfinite(cur)):
        cv2.polylines(img, [np.round(cur).astype(np.int32)], True,
                      (0, 220, 0) if ok else (0, 0, 255), 2, cv2.LINE_AA)


def angle_text(a):
    return f"{a:+.2f} deg ({direction_name(a) or '-'})" if math.isfinite(a) else "--"


def params_to_warp(theta, tx, ty):
    """(rotation rad, tx, ty) -> 2x3 Euclidean warp matrix (as video_angle_sync.py)."""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s, tx], [s, c, ty]], dtype=np.float32)


def warp_3x3(params):
    """(theta, tx, ty) -> 3x3 matrix W (current frame -> origin, PROCESS_SCALE pixels)."""
    W = np.eye(3)
    W[:2] = params_to_warp(*params)
    return W


# ----------------------------- Motor helpers -------------------------------
def open_motor():
    port = PortHandler(MOTOR_PORT)
    handler = HlsPacketHandler(port)
    if not port.openPort():
        raise RuntimeError(f"Failed to open motor port {MOTOR_PORT}")
    if not port.setBaudRate(MOTOR_BAUDRATE):
        port.closePort()
        raise RuntimeError("Failed to set motor baudrate")
    return port, handler


def read_position(handler):
    pos, res, err = handler.ReadPos(MOTOR_ID)
    return pos if res == COMM_SUCCESS else None


def enable_torque(handler):
    """Make sure the servo torque is on (it stays off if a previous script disabled it)."""
    res, err = handler.write1ByteTxRx(MOTOR_ID, HLS_TORQUE_ENABLE, 1)
    if res != COMM_SUCCESS:
        raise RuntimeError(handler.getTxRxResult(res))


_status_warned = set()


def write_goal(handler, position, speed, attempts=3):
    """Send a goal position (does not wait). Retries on a communication error. A servo
    status error (e.g. overload when blocked at the limit) is only printed once."""
    res = None
    for _ in range(attempts):
        res, err = handler.WritePosEx(MOTOR_ID, int(position), int(speed), MOTOR_ACC,
                                      MOTOR_TORQUE)
        if res == COMM_SUCCESS:
            if err != 0:
                msg = handler.getRxPacketError(err)
                if msg not in _status_warned:
                    _status_warned.add(msg)
                    print(f"  (servo status: {msg})")
            return
        time.sleep(0.01)
    raise RuntimeError(f"Motor command failed: {handler.getTxRxResult(res)}")


def move_blocking(handler, position, speed, timeout_s=POSITIONING_TIMEOUT_S):
    """Go to `position` and wait until the motor has stopped (not recorded)."""
    write_goal(handler, position, speed)
    time.sleep(0.15)
    t0 = time.time()
    ref_pos, ref_time = read_position(handler), time.time()
    while True:
        moving, res, err = handler.ReadMoving(MOTOR_ID)
        if res == COMM_SUCCESS and moving == 0:
            return
        pos, now = read_position(handler), time.time()
        if pos is not None and ref_pos is not None:
            if abs(pos - ref_pos) > STALL_TOL_STEPS:
                ref_pos, ref_time = pos, now
            elif now - ref_time >= 0.3:
                return
        if now - t0 > timeout_s:
            raise TimeoutError(f"Motor did not reach position {position} in time")
        time.sleep(0.02)


# --------------------------- Load cell thread ------------------------------
def open_loadcell():
    ser = serial.Serial(LOADCELL_PORT, LOADCELL_BAUDRATE, timeout=0.2)
    time.sleep(ARDUINO_BOOT_WAIT_S)  # wait for Arduino reset + initial tare
    ser.reset_input_buffer()
    return ser


VALUE_LINE = re.compile(r"^Value\s+(\d+)\s*:\s*(-?\d+)$")   # "Value 2: -1532"
VALUES_LINE = re.compile(r"^Values\s*:\s*(.*)$")             # "Values: -1532 870 12"


def parse_line(line):
    """Returns a list of (load_cell, raw_value), or None if the line holds no value."""
    m = VALUE_LINE.match(line)
    if m:
        return [(int(m.group(1)), int(m.group(2)))]
    m = VALUES_LINE.match(line)
    if m:
        try:
            values = [int(v) for v in m.group(1).replace(",", " ").split()]
        except ValueError:
            return None
        return [(i + 1, v) for i, v in enumerate(values)]
    return None


class LoadCellReader(threading.Thread):
    """Only reader of the Arduino serial port. While recording, every value of the chosen
    load cell (LOAD_CELL) is stored in RAM with its PC reception time (time.perf_counter, same
    clock as the camera frames). The values of the other load cells are ignored."""

    def __init__(self, ser):
        super().__init__(daemon=True)
        self.ser = ser
        self.error = None
        self.last_message = None  # last line that was not a value (e.g. "HX711 2 not found")
        self._stop_event = threading.Event()
        self._tare_done = threading.Event()
        self._lock = threading.Lock()
        self._recording = False
        self._samples = []        # (time, raw_value)
        self._latest = None       # last value received, recorded or not

    def run(self):
        try:
            while not self._stop_event.is_set():
                line = self.ser.readline().decode(errors="ignore").strip()
                if not line:
                    continue
                if line == TARE_DONE_REPLY:
                    self._tare_done.set()
                    continue
                values = parse_line(line)
                if values is None:
                    self.last_message = line
                    continue
                t = time.perf_counter()  # time at which the PC receives the value
                for cell, v in values:
                    if cell != LOAD_CELL:
                        continue         # the other load cells are not used
                    with self._lock:
                        self._latest = (t, v)
                        if self._recording:
                            self._samples.append((t, v))
        except Exception as e:  # serial error: reported to the main thread
            self.error = e

    def check(self):
        if self.error is not None:
            raise RuntimeError(f"Load cell thread stopped: {self.error}")

    def start_recording(self):
        with self._lock:
            self._samples = []
            self._recording = True

    def stop_recording(self):
        """Stop recording; returns the list of (time, raw_value)."""
        with self._lock:
            self._recording = False
            samples, self._samples = self._samples, []
        return samples

    def latest(self):
        with self._lock:
            return self._latest

    def wait_for_value(self, timeout_s):
        """True if the chosen load cell sends a value within timeout_s (from now)."""
        t0 = time.perf_counter()
        while time.perf_counter() - t0 <= timeout_s:
            self.check()
            lv = self.latest()
            if lv is not None and lv[0] >= t0:
                return True
            time.sleep(0.05)
        return False

    def samples_between(self, t0, t1):
        """Recorded values with t0 <= time <= t1 (copy)."""
        out = []
        with self._lock:
            for t, v in reversed(self._samples):
                if t < t0:
                    break
                if t <= t1:
                    out.append((t, v))
        out.reverse()
        return out

    def tare(self):
        """Send the tare command and block until the Arduino confirms it."""
        self.check()
        self._tare_done.clear()
        self.ser.write(TARE_COMMAND)
        self.ser.flush()
        if not self._tare_done.wait(TARE_TIMEOUT_S):
            self.check()
            raise TimeoutError("Arduino did not confirm the tare")

    def close(self):
        self._stop_event.set()
        self.join(timeout=2.0)
        self.ser.close()


# ------------------------------ Camera thread ------------------------------
class CameraGrabber(threading.Thread):
    """Reads camera frames all the time (the driver buffer stays empty, so a frame is
    received ~when it is taken) and timestamps each one when its image is received.
    1 frame out of ANALYSE_EVERY_N_FRAMES is put in self.queue for the analysis thread
    while analysing, plus the frames asked by snapshot().

    DirectShow: cap.grab() does NOT wait for a new image (it returns at once); the
    waiting happens in cap.retrieve(), which returns the next image, already decoded by
    Windows. So every frame is retrieved and timestamped after cap.retrieve().
    Other backends: cap.grab() waits for the RAW image: timestamp right after it, and only
    the frames that are needed are decoded (cap.retrieve())."""

    def __init__(self):
        super().__init__(daemon=True)
        self.cap = cv2.VideoCapture(CAMERA_INDEX, CAMERA_BACKEND)
        if not self.cap.isOpened():
            raise RuntimeError(f"Failed to open camera index {CAMERA_INDEX}")
        # MJPEG is needed for high resolutions / frame rates over USB 2.0
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAMERA_WIDTH)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAMERA_HEIGHT)
        self.cap.set(cv2.CAP_PROP_FPS, CAMERA_FPS)
        if CAMERA_BUFFER_SIZE:
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, CAMERA_BUFFER_SIZE)
        try:
            backend = str(self.cap.getBackendName())
        except (cv2.error, AttributeError):   # old OpenCV
            backend = "DSHOW" if CAMERA_BACKEND == getattr(cv2, "CAP_DSHOW", None) else "?"
        self.image_in_retrieve = backend.upper() == "DSHOW"
        print("Camera mode: %dx%d @ %.1f fps (requested), backend %s" % (
            self.cap.get(cv2.CAP_PROP_FRAME_WIDTH), self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT),
            self.cap.get(cv2.CAP_PROP_FPS), backend))

        self.queue = queue.Queue(maxsize=FRAME_QUEUE_SIZE)
        self.error = None
        self.number = 0              # frames grabbed since the camera was opened
        self.n_queued = 0
        self.n_dropped = 0
        self.last_grab_time = None
        self._grab_times = deque(maxlen=60)
        self._stop_event = threading.Event()
        self._lock = threading.Lock()
        self._analysing = False
        self._first_number = 0
        self._snap_left = 0
        self._snaps = []
        self._snap_done = threading.Event()

    def run(self):
        try:
            while not self._stop_event.is_set():
                if not self.cap.grab():
                    time.sleep(0.005)
                    continue
                frame = None
                if self.image_in_retrieve:
                    # DirectShow: grab() did not wait, retrieve() waits for the next image
                    ok, frame = self.cap.retrieve()
                    if not ok or frame is None:
                        time.sleep(0.005)
                        continue
                t = time.perf_counter()          # image received (angle not computed yet)
                self.number += 1
                self.last_grab_time = t
                self._grab_times.append(t)
                with self._lock:
                    snap = self._snap_left > 0
                    k = self.number - self._first_number
                    analyse = self._analysing and k % ANALYSE_EVERY_N_FRAMES == 0
                if not (snap or analyse):
                    continue                     # not decoded / not used
                if frame is None:
                    ok, frame = self.cap.retrieve()  # decoding
                    if not ok or frame is None:
                        continue
                if snap:
                    with self._lock:
                        self._snaps.append((frame, t))
                        self._snap_left -= 1
                        if self._snap_left == 0:
                            self._snap_done.set()
                if analyse:
                    try:
                        self.queue.put_nowait((k, t + FRAME_TIME_CORRECTION_S, frame))
                        self.n_queued += 1
                    except queue.Full:
                        self.n_dropped += 1
        except Exception as e:
            self.error = e

    def measured_fps(self):
        times = list(self._grab_times)
        if len(times) >= 2 and times[-1] > times[0]:
            return (len(times) - 1) / (times[-1] - times[0])
        return float(CAMERA_FPS)

    def snapshot(self, n, timeout_s=5.0):
        """The next n decoded frames, as a list of (frame, time)."""
        with self._lock:
            self._snaps = []
            self._snap_done.clear()
            self._snap_left = n
        if not self._snap_done.wait(timeout_s):
            raise RuntimeError("No image from the camera (check CAMERA_INDEX)")
        with self._lock:
            snaps, self._snaps = self._snaps, []
        return snaps

    def start_analysis(self):
        with self._lock:
            self._first_number = self.number + 1   # first analysed frame = frame_index 0
            self._analysing = True

    def stop_analysis(self):
        with self._lock:
            self._analysing = False

    def close(self):
        self._stop_event.set()
        self.join(timeout=2.0)
        self.cap.release()


# --------------------------- Origin image + outline ------------------------
def select_polygon(image_bgr):
    """Let the user click the outline of the moving part. Returns a list of (x, y)."""
    scale = float(ROI_ZOOM)
    if scale <= 0:
        sys.exit("ROI_ZOOM must be > 0")
    if scale == 1.0:
        base = image_bgr.copy()
    else:
        interp = cv2.INTER_NEAREST if scale > 1.0 else cv2.INTER_AREA
        base = cv2.resize(image_bgr, None, fx=scale, fy=scale, interpolation=interp)
    pts = []
    win = "Outline of the moving part"

    def on_mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            pts.append((x / scale, y / scale))
        elif event == cv2.EVENT_RBUTTONDOWN and pts:
            pts.pop()

    print("\nClick the outline of the rigid moving part on the live image:")
    print("  left click = add a point, right click = remove the last point,")
    print("  'r' = restart, Enter/Space = done (3 points minimum), Esc = quit.")
    print("  Avoid the flexible lattice and the string. The motor does not move before this.")

    cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(win, on_mouse)
    shown = False
    help_txt = "L-click add | R-click undo | r reset | Enter done | Esc quit"
    while True:
        disp = base.copy()
        if pts:
            p = np.round(np.array(pts) * scale).astype(np.int32)
            cv2.polylines(disp, [p], len(pts) >= 3, (0, 255, 0), 1)
            for q in p:
                cv2.circle(disp, (int(q[0]), int(q[1])), 3, (0, 0, 255), -1)
        put_text(disp, help_txt, (10, 20))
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


def get_polygon(ref_bgr):
    """Outline from ROI_POLYGON, or clicked on the live origin image."""
    if ROI_POLYGON is not None:
        print("Using the outline from ROI_POLYGON.")
        return np.array(ROI_POLYGON, dtype=np.float64)
    pts = select_polygon(np.clip(ref_bgr, 0, 255).astype(np.uint8))
    print("  outline (can be pasted in ROI_POLYGON): "
          + str([(round(x), round(y)) for x, y in pts]))
    return np.array(pts, dtype=np.float64)


# -------------------------------- Tracker ----------------------------------
class JointTracker:
    """Same principle as video_angle_sync.py: for each frame, the rotation + translation of
    the moving part relative to the origin image, found with cv2.findTransformECC.

    Trick: ECC only accepts a mask for its *input* image. So the origin image is the input
    (with the mask of the moving part) and the current frame (cropped to the search area)
    is the template. The warp W found maps current-frame pixels onto origin pixels:
        p_origin = R(theta) * p_current + t
    With image axes (y downwards), theta > 0 means the part turned counter-clockwise on
    screen. All coordinates are pixels at PROCESS_SCALE.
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
        # corners of the part's bounding box (origin image), moved with the expected warp
        # to place the search area when it follows the part
        self.corner_pts = np.array([(xs.min(), ys.min()), (xs.max(), ys.min()),
                                    (xs.max(), ys.max()), (xs.min(), ys.max())],
                                   dtype=np.float64).reshape(-1, 1, 2)
        self.criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT,
                         ECC_MAX_ITERATIONS, ECC_EPSILON)
        self.reset()

    def reset(self):
        self.prev = None
        self.prev2 = None
        self.last_good = (0.0, 0.0, 0.0)

    def _search_box(self, params):
        """Area of the frame given to ECC: around where `params` expects the part
        (SEARCH_AREA_FOLLOWS_PART), otherwise fixed around the origin outline."""
        if not SEARCH_AREA_FOLLOWS_PART:
            return self.fixed_box
        try:
            pts = cv2.perspectiveTransform(self.corner_pts,
                                           np.linalg.inv(warp_3x3(params))).reshape(-1, 2)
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
        if box[2] - box[0] < 8 or box[3] - box[1] < 8:   # part expected outside the image
            return self.fixed_box
        return box

    def _ecc(self, gray, guess):
        """One ECC alignment starting from guess = (theta, tx, ty).
        Returns (cc, params) or None if it failed."""
        x0, y0, x1, y1 = self._search_box(guess)
        tmpl = np.ascontiguousarray(gray[y0:y1, x0:x1])
        offset = np.array([x0, y0], dtype=np.float32)
        warp = params_to_warp(*guess)
        # the template is a crop of the frame: p_current = p_crop + offset
        warp[:, 2] = warp[:, :2] @ offset + warp[:, 2]
        try:
            cc, warp = cv2.findTransformECC(tmpl, self.ref, warp, cv2.MOTION_EUCLIDEAN,
                                            self.criteria, self.mask, ECC_GAUSS_FILTER_SIZE)
        except cv2.error:
            return None
        t = warp[:, 2] - warp[:, :2] @ offset
        params = (math.atan2(float(warp[1, 0]), float(warp[0, 0])), float(t[0]), float(t[1]))
        if not (all(math.isfinite(p) for p in params) and math.isfinite(cc)):
            return None
        return float(cc), params

    def track(self, frame_bgr):
        """Returns a dict: status ("ok", "low_correlation", "ecc_failed"), cc,
        angle_ccw_deg (counter-clockwise on the image), W (3x3 or None), retried."""
        gray = to_gray(frame_bgr)
        if USE_MOTION_PREDICTION and self.prev is not None and self.prev2 is not None:
            guess = tuple(2 * a - b for a, b in zip(self.prev, self.prev2))
        else:
            guess = self.last_good
        result = self._ecc(gray, guess)
        retried = False
        if (RETRY_FROM_LAST_GOOD and guess != self.last_good
                and (result is None or result[0] < ECC_MIN_CORRELATION)):
            retried = True
            again = self._ecc(gray, self.last_good)
            if again is not None and (result is None or again[0] > result[0]):
                result = again
        if result is None:
            self.prev = self.prev2 = None
            return {"status": "ecc_failed", "cc": float("nan"), "angle_ccw_deg": float("nan"),
                    "W": None, "retried": retried}
        cc, params = result
        self.prev2, self.prev = self.prev, params
        self.last_good = params
        return {"status": "ok" if cc >= ECC_MIN_CORRELATION else "low_correlation", "cc": cc,
                "angle_ccw_deg": math.degrees(params[0]), "W": warp_3x3(params),
                "retried": retried}


# ------------------------ Phases and live analysis -------------------------
class PhaseLog:
    """Phase of the test at any time: rest, outward, hold, return, origin."""

    def __init__(self):
        self._lock = threading.Lock()
        self._t = []
        self._names = []

    def set(self, name, t=None):
        t = time.perf_counter() if t is None else t
        with self._lock:
            self._t.append(t)
            self._names.append(name)
        return t

    def at(self, t):
        with self._lock:
            if not self._t:
                return ""
            i = bisect.bisect_right(self._t, t) - 1
            return self._names[max(i, 0)]

    def current(self):
        with self._lock:
            return self._names[-1] if self._names else ""

    def first(self, name):
        """Time at which the phase `name` started for the first time (None if never)."""
        with self._lock:
            return next((t for t, n in zip(self._t, self._names) if n == name), None)


def line_slope(t, y):
    """Slope of a straight-line fit y(t); NaN with fewer than 2 points or no time span."""
    t = np.asarray(t, dtype=np.float64)
    if len(t) < 2 or t[-1] - t[0] <= 0:
        return float("nan")
    return float(np.polyfit(t - t[0], np.asarray(y, dtype=np.float64), 1)[0])


class AngleAnalyser(threading.Thread):
    """Takes the analysed frames from the camera queue, measures the angle and checks for
    the limit (tangent stiffness) after each frame. Results stay in RAM (self.results)."""

    def __init__(self, tracker, camera, loadcell, phases, zero):
        super().__init__(daemon=True)
        self.tracker = tracker
        self.camera = camera
        self.loadcell = loadcell
        self.phases = phases
        self.zero = zero
        self.results = []             # one dict per analysed frame
        self.limit = None             # dict when the limit is detected
        self.limit_event = threading.Event()
        self.k0 = INITIAL_STIFFNESS_N_PER_DEG   # N/deg (None until measured)
        self.k0_info = None           # how k0 was obtained, or why it could not be
        self.t_initial_end = None     # time F_T first reached INITIAL_FORCE_RANGE_N[1]
        self._scan_t = None           # force values scanned up to this time for that
        self.k_latest = float("nan")  # stiffness of the last window (N/deg)
        self.ratio_max = float("nan") # largest k / k0 seen
        self._run = None              # first window of the current run with k >= threshold
        self._ok_t = []               # time and signed angle of the "ok" frames
        self._ok_a = []
        self.failed_in_a_row = 0
        self.latest = None            # (frame, result) for the live window
        self.busy_s = 0.0
        self.error = None

    def run(self):
        try:
            while True:
                item = self.camera.queue.get()
                if item is None:
                    break
                index, t, frame = item
                t_start = time.perf_counter()
                r = self.tracker.track(frame)
                valid = r["status"] in VALID_STATUSES
                nan = float("nan")
                rec = {"index": index, "t": t,
                       "angle": ANGLE_SIGN * r["angle_ccw_deg"] - self.zero if valid else nan,
                       "cc": r["cc"], "ok": r["status"] == "ok", "status": r["status"],
                       "retried": r["retried"], "W": r["W"] if valid else None, "jpeg": None,
                       "k": nan}
                if SAVE_TRACKED_VIDEO:
                    ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY),
                                                           int(TRACKED_VIDEO_JPEG_QUALITY)])
                    rec["jpeg"] = buf if ok else None
                self.results.append(rec)      # only this thread appends
                self.latest = (frame, rec)
                self.failed_in_a_row = 0 if rec["ok"] else self.failed_in_a_row + 1
                if rec["ok"]:
                    self._ok_t.append(t)
                    self._ok_a.append(rec["angle"])
                self._check_limit(rec)        # k kept computed after the detection
                self.busy_s += time.perf_counter() - t_start
        except Exception as e:
            self.error = e

    def _forces(self, t0, t1):
        """(times, F_T) of the force values recorded between t0 and t1."""
        samples = self.loadcell.samples_between(t0, t1)
        t = np.array([s[0] for s in samples], dtype=np.float64)
        return t, forces_from_raw([s[1] for s in samples])[1]

    def _find_initial_end(self, t1):
        """Time at which F_T first reached INITIAL_FORCE_RANGE_N[1] (outward), if it has."""
        t_from = self._scan_t if self._scan_t is not None else self.phases.first("outward")
        ft, f = self._forces(t_from, t1)
        above = np.flatnonzero(f >= INITIAL_FORCE_RANGE_N[1])
        if len(above):
            self.t_initial_end = float(ft[above[0]])
        self._scan_t = t1

    def _measure_k0(self):
        """Initial stiffness: line fit F_T vs |angle| in INITIAL_FORCE_RANGE_N."""
        lo, hi = INITIAL_FORCE_RANGE_N
        ft, f = self._forces(self.phases.first("outward"), self.t_initial_end)
        ok_t = np.array(self._ok_t)
        ok_a = np.abs(np.array(self._ok_a))
        m = (f >= lo) & (f <= hi)
        if len(ok_t) >= 2:
            m &= (ft >= ok_t[0]) & (ft <= ok_t[-1])    # an "ok" frame on both sides
        else:
            m[:] = False
        a = np.interp(ft[m], ok_t, ok_a) if m.any() else np.array([])
        span = float(np.ptp(a)) if len(a) else 0.0
        k0 = np.polyfit(a, f[m], 1)[0] if len(a) >= 2 and span > 0 else float("nan")
        if len(a) < INITIAL_MIN_POINTS or span < INITIAL_MIN_ANGLE_SPAN_DEG or not k0 > 0:
            self.k0_info = {"error": (
                f"{len(a)} force values between {lo} and {hi} N with an angle, angle span "
                f"{span:.2f} deg, slope {k0:.3f} N/deg (needs >= {INITIAL_MIN_POINTS} values, "
                f">= {INITIAL_MIN_ANGLE_SPAN_DEG} deg, slope > 0)")}
            print(f"  WARNING: no initial stiffness k0: {self.k0_info['error']}. The limit "
                  "cannot be detected in this test (only the safety stops).")
            return
        self.k0 = float(k0)
        self.k0_info = {"n": int(len(a)), "angle_min": float(a.min()),
                        "angle_max": float(a.max())}
        print(f"  initial stiffness k0 = {self.k0:.3f} N/deg (F_T {lo}-{hi} N, angle "
              f"{a.min():.1f}-{a.max():.1f} deg, {len(a)} values); limit when "
              f"k >= {STIFFNESS_RATIO} x k0 = {STIFFNESS_RATIO * self.k0:.3f} N/deg")

    def _tangent_stiffness(self, t0, t1):
        """k (N/deg) over [t0, t1] and the signed angle of the line fit at the middle.
        k = NaN if the window has too few values or F_T did not rise enough."""
        nan = float("nan")
        i0 = bisect.bisect_left(self._ok_t, t0)
        ta = np.array(self._ok_t[i0:])
        a_signed = np.array(self._ok_a[i0:])
        ft, f = self._forces(t0, t1)
        if len(ta) < LIMIT_MIN_FRAMES or len(ft) < LIMIT_MIN_FORCE_SAMPLES:
            return nan, nan
        aa = np.abs(a_signed)
        s_f = line_slope(ft, f)
        s_a = line_slope(ta, aa)
        tc = 0.5 * (t0 + t1)
        sign = 1.0 if np.median(a_signed) >= 0 else -1.0
        angle_mid = sign * (aa.mean() + s_a * (tc - ta.mean()))
        if not s_f * (t1 - t0) >= LIMIT_MIN_FORCE_RISE_N:
            return nan, angle_mid
        return (s_f / s_a if s_a > 0 else float("inf")), angle_mid

    def _check_limit(self, rec):
        t1 = rec["t"]
        if self.phases.at(t1) != "outward":
            self._run = None
            return
        if self.t_initial_end is None:
            self._find_initial_end(t1)
            if self.t_initial_end is None:
                return
        if self.k0 is None:
            if self.k0_info is None:
                self._measure_k0()
            if self.k0 is None:
                return
        t0 = t1 - STIFFNESS_WINDOW_S
        if t0 < self.t_initial_end or self.phases.at(t0) != "outward":
            return
        k, angle_mid = self._tangent_stiffness(t0, t1)
        rec["k"] = k
        self.k_latest = k
        if not math.isnan(k):
            r = k / self.k0
            self.ratio_max = r if math.isnan(self.ratio_max) else max(self.ratio_max, r)
        threshold = STIFFNESS_RATIO * self.k0
        if not k >= threshold:                      # also NaN
            self._run = None
            return
        if self._run is None:
            self._run = {"t_first": t1, "t_reach": 0.5 * (t0 + t1), "angle": angle_mid,
                         "k": k}
        if self.limit is None and t1 - self._run["t_first"] >= STIFFNESS_CONFIRM_S:
            run = self._run
            self.limit = {"t_detect": t1, "t_reach": run["t_reach"],
                          "max_angle": float(run["angle"]), "k_reach": run["k"],
                          "k_detect": k, "k0": self.k0, "threshold": threshold,
                          "t_window_start": run["t_reach"] - 0.5 * STIFFNESS_WINDOW_S}
            self.limit_event.set()


def stiffness_text(analyser):
    """Short text: k0, or the last tangent stiffness as a ratio of k0."""
    if analyser.k0 is None:
        if analyser.k0_info is not None:
            return "k0: none (no limit detection)"
        return f"k0: waiting for F_T >= {INITIAL_FORCE_RANGE_N[1]} N"
    k = analyser.k_latest
    if math.isnan(k):
        return f"k0 {analyser.k0:.3f} N/deg"
    ratio = "inf" if math.isinf(k) else f"{k / analyser.k0:.1f}"
    return f"k/k0 {ratio} (limit {STIFFNESS_RATIO:g})"


class LiveWindow:
    """Live image with the tracked outline, angle and force (main thread only)."""

    NAME = "Limit test - Esc or q = stop the outward move"

    def __init__(self, polygon, t0):
        self.polygon = polygon
        self.t0 = t0
        self.last = 0.0
        self.opened = False

    def update(self, analyser, loadcell, phase):
        """Returns the key pressed (or None)."""
        if not SHOW_LIVE_WINDOW:
            return None
        now = time.perf_counter()
        if now - self.last < LIVE_WINDOW_PERIOD_S:
            return None
        self.last = now
        latest = analyser.latest
        if latest is None:
            return None
        frame, rec = latest
        img = frame.copy()
        draw_outline(img, rec["W"], self.polygon, rec["ok"])
        lv = loadcell.latest()
        f_txt = f"{string_force(lv[1]):.2f} N" if lv else "--"
        put_text(img, f"{phase}  t = {rec['t'] - self.t0:.1f} s  angle {angle_text(rec['angle'])}",
                 (10, 22))
        put_text(img, f"F_T {f_txt}  {rec['status']}  lag {now - rec['t']:.2f} s", (10, 44),
                 (255, 255, 255) if rec["ok"] else (0, 0, 255), 0.45)
        put_text(img, stiffness_text(analyser), (10, 66), scale=0.45)
        if analyser.limit is not None:
            put_text(img, f"LIMIT DETECTED: max angle {analyser.limit['max_angle']:+.2f} deg",
                     (10, 92), (0, 255, 255), 0.6)
        cv2.imshow(self.NAME, img)
        self.opened = True
        key = cv2.waitKey(1)
        return key & 0xFF if key >= 0 else None

    def close(self):
        if self.opened:
            try:
                cv2.destroyWindow(self.NAME)
                cv2.waitKey(1)
            except cv2.error:
                pass


# ---------------------------------- Test -----------------------------------
class LimitTest:
    def __init__(self, handler, loadcell, camera, origin, target):
        self.handler = handler
        self.loadcell = loadcell
        self.camera = camera
        self.origin = origin
        self.target = target
        self.recording = False
        self.recorded = False
        self.motor_log = []           # (time, position in steps)
        self.force_samples = []
        self.analyser = None
        self.window = None
        self.phases = PhaseLog()
        self.stop_requested = False
        self.stop_reason = None
        self.return_result = None
        self.t0 = self.t_motor_start = self.t_stop = self.t_return = None
        self.t_origin = self.t_end = None
        self.ref_bgr = self.polygon = None
        self.camera_fps = float("nan")
        self.analysis_time_s = float("nan")
        self._last_status = 0.0
        self._lag_warned = False
        self._negative_warned = False

    # -- helpers --
    def log_position(self):
        pos = read_position(self.handler)
        if pos is not None:
            self.motor_log.append((time.perf_counter(), pos))
        return pos

    def update_window(self):
        if self.window is None or self.analyser is None:
            return
        key = self.window.update(self.analyser, self.loadcell, self.phases.current())
        if key in STOP_KEYS and not self.stop_requested:
            self.stop_requested = True
            print("  stop asked from the live window")

    def console_status(self, pos):
        now = time.perf_counter()
        a = self.analyser
        if a is not None and a.latest is not None:
            lag = now - a.latest[1]["t"]
            if lag > LAG_WARNING_S and not self._lag_warned:
                self._lag_warned = True
                print(f"  WARNING: the angle analysis is {lag:.1f} s late: increase "
                      "ANALYSE_EVERY_N_FRAMES (the limit will be detected late)")
        if now - self._last_status < CONSOLE_STATUS_PERIOD_S:
            return
        self._last_status = now
        lv = self.loadcell.latest()
        angle = a.latest[1]["angle"] if a is not None and a.latest is not None else float("nan")
        motor = f"{steps_to_deg(pos - self.origin):+.1f} deg" if pos is not None else "--"
        print(f"  t = {now - self.t0:6.1f} s  {self.phases.current():8s} motor {motor:>11s}  "
              f"angle {angle_text(angle):>22s}  F_T "
              + (f"{string_force(lv[1]):6.2f} N" if lv else "    --")
              + (f"  {stiffness_text(a)}" if a is not None else ""))

    def wait(self, duration):
        """Wait while recording (window, motor position and console kept up to date)."""
        end = time.perf_counter() + duration
        while True:
            now = time.perf_counter()
            if now >= end:
                return
            pos = self.log_position()
            self.loadcell.check()
            self.update_window()
            self.console_status(pos)
            time.sleep(min(MOTOR_POLL_PERIOD_S, max(0.0, end - now)))

    def drive(self, target, speed, ramp_deg_s, monitor, timeout_s):
        """Move to `target` without blocking the checks: continuous at `speed`, or along a
        ramp at `ramp_deg_s`. Returns (reason, last position): reason = "arrived",
        "motor_stalled", "timeout" or what `monitor()` returned."""
        start = self.log_position()
        if start is None:
            raise RuntimeError("Could not read the motor position")
        direction = 1 if target >= start else -1
        total = abs(target - start)
        if ramp_deg_s is None:
            rate = speed * DEG_S_PER_SPEED_UNIT * STEPS_PER_REV / 360.0     # steps/s
            write_goal(self.handler, target, speed)
        else:
            rate = ramp_deg_s * STEPS_PER_REV / 360.0
        stall_window = max(STALL_WINDOW_S, 3.0 * (STALL_TOL_STEPS + 1) / rate)
        t_start = time.perf_counter()
        ref_pos, ref_t = start, t_start
        last_goal = None
        pos = start
        while True:
            now = time.perf_counter()
            if ramp_deg_s is not None:
                goal = start + direction * int(min(total, rate * (now - t_start)))
                if goal != last_goal:
                    write_goal(self.handler, goal, RAMP_SERVO_SPEED)
                    last_goal = goal
            p = self.log_position()
            now = time.perf_counter()
            if p is not None:
                pos = p
                if abs(pos - target) <= ARRIVAL_TOL_STEPS:
                    return "arrived", pos
                if abs(pos - ref_pos) > STALL_TOL_STEPS:
                    ref_pos, ref_t = pos, now
                elif now - ref_t >= stall_window:
                    return "motor_stalled", pos
            reason = monitor()
            if reason:
                return reason, pos
            self.console_status(pos)
            if now - t_start > timeout_s:
                return "timeout", pos
            time.sleep(MOTOR_POLL_PERIOD_S)

    def stop_motor(self):
        """Stop where the motor is (goal = current position)."""
        pos = read_position(self.handler)
        if pos is None:
            pos = read_position(self.handler)
        if pos is not None:
            write_goal(self.handler, pos, POSITIONING_SPEED)
        return pos

    def outward_monitor(self):
        self.loadcell.check()
        self.update_window()
        a = self.analyser
        if a.error is not None:
            print(f"  ERROR in the angle analysis: {a.error!r}")
            return "analysis_error"
        if a.limit_event.is_set():
            return "limit_detected"
        if a.failed_in_a_row >= MAX_FAILED_FRAMES_IN_A_ROW:
            return "tracking_lost"
        last = self.camera.last_grab_time
        if self.camera.error is not None or last is None \
                or time.perf_counter() - last > NO_FRAME_TIMEOUT_S:
            return "no_camera_frames"
        lv = self.loadcell.latest()
        if lv is not None:
            f_t = string_force(lv[1])
            if MAX_STRING_FORCE_N is not None and f_t >= MAX_STRING_FORCE_N:
                return "force_limit"
            if f_t < -NEGATIVE_FORCE_WARNING_N and not self._negative_warned:
                self._negative_warned = True
                print(f"  WARNING: F_T = {f_t:.2f} N is negative: is the sign of "
                      f"LOAD_CELL_CONVERSION[{LOAD_CELL}] right? (the force checks need F_T > 0)")
        if self.stop_requested:
            return "user_stop"
        return None

    def return_monitor(self):
        self.loadcell.check()
        self.update_window()
        return None

    def move_timeout(self, travel_steps, speed, ramp_deg_s):
        deg_s = ramp_deg_s if ramp_deg_s is not None else speed * DEG_S_PER_SPEED_UNIT
        return MOVE_TIMEOUT_FACTOR * steps_to_deg(abs(travel_steps)) / deg_s \
            + MOVE_TIMEOUT_EXTRA_S

    def precheck(self, tracker):
        """Tracks a few live frames at rest. Returns the angle zero."""
        snaps = self.camera.snapshot(PRECHECK_NUM_FRAMES)
        tracker.reset()
        raws, statuses, durations = [], [], []
        for frame, _ in snaps:
            t = time.perf_counter()
            r = tracker.track(frame)
            durations.append(time.perf_counter() - t)
            statuses.append(r["status"])
            raws.append(ANGLE_SIGN * r["angle_ccw_deg"] if r["status"] in VALID_STATUSES
                        else float("nan"))
        tracker.reset()
        self.camera_fps = self.camera.measured_fps()
        self.analysis_time_s = float(np.median(durations))
        interval = ANALYSE_EVERY_N_FRAMES / self.camera_fps
        print(f"Camera: {self.camera_fps:.1f} fps measured. 1 frame out of "
              f"{ANALYSE_EVERY_N_FRAMES} analysed = every {interval * 1000:.0f} ms; analysis "
              f"of one frame: {self.analysis_time_s * 1000:.0f} ms.")
        if self.camera_fps > 2 * CAMERA_FPS + 5:
            print("  WARNING: the measured frame rate is impossible (much higher than "
                  "requested): the frame times are wrong with this camera backend. Do not "
                  "trust the force - angle pairing; try another CAMERA_BACKEND.")
        if self.analysis_time_s > 0.9 * interval:
            print("  WARNING: the analysis is slower than the analysed frame rate: frames "
                  "will be late / dropped. Increase ANALYSE_EVERY_N_FRAMES (or PROCESS_SCALE "
                  "= 0.5, a smaller TRACK_MARGIN_PX).")
        n_win = STIFFNESS_WINDOW_S / interval
        k0_txt = (f"k0 fixed at {INITIAL_STIFFNESS_N_PER_DEG} N/deg"
                  if INITIAL_STIFFNESS_N_PER_DEG is not None else
                  f"k0 measured between F_T = {INITIAL_FORCE_RANGE_N[0]} and "
                  f"{INITIAL_FORCE_RANGE_N[1]} N")
        print(f"Limit: tangent stiffness over {STIFFNESS_WINDOW_S} s (~{n_win:.0f} analysed "
              f"frames) >= {STIFFNESS_RATIO} x k0 for {STIFFNESS_CONFIRM_S} s; {k0_txt}.")
        if n_win < LIMIT_MIN_FRAMES:
            print(f"  WARNING: the window holds fewer than LIMIT_MIN_FRAMES = "
                  f"{LIMIT_MIN_FRAMES} analysed frames: the limit can never be detected. "
                  "Use a longer STIFFNESS_WINDOW_S or a smaller ANALYSE_EVERY_N_FRAMES.")
        a = np.array(raws)
        bad = [s for s in statuses if s != "ok"]
        spread = float(np.nanmax(a) - np.nanmin(a)) if not bad else float("nan")
        offset = float(np.median(a)) if not bad else float("nan")
        hint = None
        if bad:
            hint = ("Some frames were not tracked correctly: click the outline again "
                    "(avoid the background / string), check the lighting, or adjust "
                    "ECC_MIN_CORRELATION / MASK_DILATE_PX.")
        elif spread > PRECHECK_MAX_SPREAD_DEG:
            hint = (f"All frames were tracked, but the angle measured at rest varies by "
                    f"{spread:.2f} deg (max {PRECHECK_MAX_SPREAD_DEG}): noise of the angle "
                    "measurement, or the joint is not completely still. If it really is at "
                    "rest, run again or raise PRECHECK_MAX_SPREAD_DEG.")
        elif abs(offset) > PRECHECK_MAX_OFFSET_DEG:
            hint = (f"All frames were tracked and agree, but the part is {offset:+.2f} deg "
                    f"from the origin image (max {PRECHECK_MAX_OFFSET_DEG}): the joint moved "
                    "after the origin image was taken (still relaxing from a previous test?), "
                    "or the outline is not on the moving part. Wait and run again, or raise "
                    "PRECHECK_MAX_OFFSET_DEG.")
        if hint is not None:
            sys.exit(
                "Check before moving FAILED (joint at rest): statuses "
                f"{dict(Counter(statuses))}, angles {np.round(a, 2).tolist()} deg. {hint} "
                "The motor did not move.")
        zero = offset if ZERO_ANGLE_AT_START else 0.0
        print(f"Check OK: angle at rest {offset:+.3f} deg, spread {spread:.2f} deg"
              + (" (median used as zero)." if ZERO_ANGLE_AT_START else "."))
        return zero

    # -- sequence --
    def run(self):
        print("Going to the origin...")
        move_blocking(self.handler, self.origin, POSITIONING_SPEED)

        # 1) origin image + outline (nothing moves before this)
        snaps = self.camera.snapshot(REFERENCE_NUM_FRAMES)
        self.ref_bgr = np.mean([f.astype(np.float32) for f, _ in snaps], axis=0)
        self.polygon = get_polygon(self.ref_bgr)
        tracker = JointTracker(self.ref_bgr, self.polygon)

        # 2) check on live frames at rest, angle zero
        zero = self.precheck(tracker)

        # 3) tare
        print("Taring...")
        self.loadcell.tare()

        # 4) recording
        self.analyser = AngleAnalyser(tracker, self.camera, self.loadcell, self.phases, zero)
        self.analyser.start()
        self.loadcell.start_recording()
        self.t0 = self.phases.set("rest")
        self.window = LiveWindow(self.polygon, self.t0)
        self.camera.start_analysis()
        self.recording = self.recorded = True
        print("Recording. Esc / q in the live window or Ctrl+C = stop the outward move.")
        self.wait(PRE_ROLL_S)

        # 5) outward movement (slow) until the limit
        speed_txt = (f"ramp {OUTWARD_RAMP_DEG_S} deg/s" if OUTWARD_RAMP_DEG_S is not None
                     else f"{OUTWARD_SPEED * DEG_S_PER_SPEED_UNIT:.2f} deg/s (speed {OUTWARD_SPEED})")
        print(f"Outward: motor ID {MOTOR_ID} up to {TRAVEL_DEG:+.1f} deg at {speed_txt}")
        self.t_motor_start = self.phases.set("outward")
        try:
            reason, pos = self.drive(
                self.target, OUTWARD_SPEED, OUTWARD_RAMP_DEG_S, self.outward_monitor,
                self.move_timeout(self.target - self.origin, OUTWARD_SPEED, OUTWARD_RAMP_DEG_S))
        except KeyboardInterrupt:
            reason, pos = "user_stop", None
        if reason == "arrived":
            reason = "travel_end"
        pos = self.stop_motor() if reason != "travel_end" else pos
        self.t_stop = self.phases.set("hold")
        self.stop_reason = reason
        motor_txt = f" (motor at {steps_to_deg(pos - self.origin):+.1f} deg)" if pos is not None else ""
        print(f"Motor stopped: {reason} at t = {self.t_stop - self.t0:.1f} s{motor_txt}")
        a = self.analyser
        lim = a.limit
        if lim is not None:
            print(f"  max angle {angle_text(lim['max_angle'])}, reached at t = "
                  f"{lim['t_reach'] - self.t0:.2f} s, detected at t = "
                  f"{lim['t_detect'] - self.t0:.2f} s (k0 {lim['k0']:.3f} N/deg, threshold "
                  f"{lim['threshold']:.3f} N/deg)")
        elif a.k0 is None:
            print("  note: no initial stiffness k0 "
                  + (f"({a.k0_info['error']})" if a.k0_info is not None else
                     f"(F_T never reached {INITIAL_FORCE_RANGE_N[1]} N during the outward "
                     "movement)"))
        else:
            ratio = "--" if math.isnan(a.ratio_max) else f"{a.ratio_max:.2f}"
            print(f"  note: largest stiffness ratio k/k0 = {ratio} (limit at "
                  f"{STIFFNESS_RATIO}), k0 = {a.k0:.3f} N/deg")

        # 6) hold, 7) return (recorded) until the origin
        try:
            self.wait(HOLD_AT_LIMIT_S)
            print("Return to the origin...")
            self.t_return = self.phases.set("return")
            result, _ = self.drive(
                self.origin, RETURN_SPEED, RETURN_RAMP_DEG_S, self.return_monitor,
                self.move_timeout(self.target - self.origin, RETURN_SPEED, RETURN_RAMP_DEG_S))
            self.return_result = result
            if result != "arrived":
                print(f"  WARNING: return ended with '{result}' before the origin")
            self.t_origin = self.phases.set("origin")
            self.wait(POST_ROLL_S)
        except KeyboardInterrupt:
            self.return_result = "interrupted"
            print("Return interrupted (Ctrl+C): the motor goes to the origin without recording.")
        self.finish_recording()

    def finish_recording(self):
        """Stop the recordings and let the analysis finish the queued frames."""
        if not self.recording:
            return
        self.recording = False
        self.t_end = time.perf_counter()
        self.force_samples = self.loadcell.stop_recording()
        self.camera.stop_analysis()
        left = self.camera.queue.qsize()
        if left > 1:
            print(f"Finishing the analysis of {left} queued frames...")
        t_limit = time.perf_counter() + ANALYSIS_FINISH_TIMEOUT_S
        while self.analyser.is_alive() and time.perf_counter() < t_limit:
            try:
                self.camera.queue.put(None, timeout=0.5)   # end marker after the last frame
                break
            except queue.Full:
                continue
        self.analyser.join(timeout=max(1.0, t_limit - time.perf_counter()))
        if self.analyser.is_alive():
            print("WARNING: the analysis did not finish in time; the last frames are missing.")
        if self.window is not None:
            self.window.close()


# ------------------------------- Results -----------------------------------
def nearest_angle(t, ok_t, ok_a):
    """Angle at time t from the 'ok' frames. Returns (angle, index in ok arrays or None)."""
    n = len(ok_t)
    if n == 0:
        return float("nan"), None
    i = int(np.searchsorted(ok_t, t))
    cands = [c for c in (i - 1, i) if 0 <= c < n]
    k = min(cands, key=lambda c: abs(ok_t[c] - t))
    if abs(ok_t[k] - t) > MAX_PAIR_TIME_DIFF_S:
        return float("nan"), k
    if (INTERPOLATE_ANGLE and 0 < i < n and ok_t[i] > ok_t[i - 1]
            and ok_t[i] - ok_t[i - 1] <= 2 * MAX_PAIR_TIME_DIFF_S):
        w = (t - ok_t[i - 1]) / (ok_t[i] - ok_t[i - 1])
        return float(ok_a[i - 1] + w * (ok_a[i] - ok_a[i - 1])), k
    return float(ok_a[k]), k


def build_results(test):
    """Force - angle pairs, per-frame table and summary (all times relative to t0)."""
    t0 = test.t0
    frames = test.analyser.results
    limit = test.analyser.limit
    nan = float("nan")

    fr_t = np.array([r["t"] for r in frames], dtype=np.float64)
    fr_a = np.array([r["angle"] for r in frames], dtype=np.float64)
    fr_ok = np.array([r["ok"] for r in frames], dtype=bool)
    ok_idx = np.flatnonzero(fr_ok)
    ok_t, ok_a = fr_t[ok_idx], fr_a[ok_idx]

    ft = np.array([s[0] for s in test.force_samples], dtype=np.float64)
    raw = np.array([s[1] for s in test.force_samples], dtype=np.float64)
    f_l, f_t = forces_from_raw(raw)

    # max angle: stiffness criterion, otherwise the largest angle before the return
    if limit is not None:
        confirmed = True
        max_angle, t_reach, t_detect = limit["max_angle"], limit["t_reach"], limit["t_detect"]
        i_max_frame = (int(ok_idx[np.argmin(np.abs(ok_t - t_reach))]) if len(ok_idx)
                       else None)
    else:
        confirmed = False
        t_detect = None
        cand = [i for i in ok_idx if test.phases.at(fr_t[i]) in ("outward", "hold")]
        if cand:
            i_max_frame = max(cand, key=lambda i: abs(fr_a[i]))
            max_angle, t_reach = float(fr_a[i_max_frame]), float(fr_t[i_max_frame])
        else:
            i_max_frame, max_angle, t_reach = None, nan, None
    t_stop = test.t_stop

    def phase_of(t):
        p = test.phases.at(t)
        if (confirmed and p == "outward" and t >= t_reach
                and (t_stop is None or t < t_stop)):
            return "limit"
        return p

    # motor angle (relative to the origin) at any time
    if test.motor_log:
        mt = np.array([m[0] for m in test.motor_log])
        mp = np.array([m[1] for m in test.motor_log], dtype=np.float64)

        def motor_deg(t):
            return steps_to_deg(float(np.interp(t, mt, mp)) - test.origin)
    else:
        def motor_deg(t):
            return nan

    # force -> angle pairs
    rows = []
    for j in range(len(ft)):
        angle, k = nearest_angle(ft[j], ok_t, ok_a)
        fi = int(ok_idx[k]) if k is not None else None
        phase = phase_of(ft[j])
        rows.append({"sample_index": j, "t": ft[j], "time_s": ft[j] - t0, "phase": phase,
                     "motor_stopped": phase in ("rest", "hold", "origin"),
                     "raw_value": int(raw[j]), "load_cell_force_N": float(f_l[j]),
                     "string_force_N": float(f_t[j]), "angle_deg": angle,
                     "frame_index": frames[fi]["index"] if fi is not None else None,
                     "frame_time_s": fr_t[fi] - t0 if fi is not None else nan,
                     "frame_time_diff_s": ft[j] - fr_t[fi] if fi is not None else nan,
                     "motor_angle_deg": motor_deg(ft[j]), "is_max_angle": False})
    j_max = None
    if rows and t_reach is not None:
        with_angle = [r for r in rows if math.isfinite(r["angle_deg"])] or rows
        j_max = min(with_angle, key=lambda r: abs(r["t"] - t_reach))["sample_index"]
        rows[j_max]["is_max_angle"] = True
        if confirmed and rows[j_max]["phase"] == "outward":
            rows[j_max]["phase"] = "limit"    # the max angle pair starts the "limit" phase

    # per analysed frame
    k0 = test.analyser.k0
    win = (limit["t_window_start"], limit["t_detect"]) if limit is not None else (1.0, 0.0)
    frame_rows = []
    for i, r in enumerate(frames):
        t = r["t"]
        inside = len(ft) > 0 and ft[0] <= t <= ft[-1]
        frame_rows.append({
            "frame_index": r["index"], "t": t, "time_s": t - t0, "phase": phase_of(t),
            "angle_deg": r["angle"], "ecc_correlation": r["cc"], "tracking_ok": r["ok"],
            "status": r["status"], "retried": r["retried"],
            "string_force_N": float(np.interp(t, ft, f_t)) if inside else nan,
            "raw_value": float(np.interp(t, ft, raw)) if inside else nan,
            "stiffness_N_per_deg": r["k"],
            "stiffness_ratio": r["k"] / k0 if k0 else nan,
            "in_limit_window": win[0] <= t <= win[1], "is_max_angle": i == i_max_frame})

    def interp_force(t):
        if t is None or len(ft) == 0 or not (ft[0] <= t <= ft[-1]):
            return nan
        return float(np.interp(t, ft, f_t))

    a_ok = fr_a[fr_ok]
    largest = float(a_ok[np.argmax(np.abs(a_ok))]) if len(a_ok) else nan
    span_f = ft[-1] - ft[0] if len(ft) > 1 else 0.0
    span_a = fr_t[-1] - fr_t[0] if len(fr_t) > 1 else 0.0
    m = rows[j_max] if j_max is not None else None
    summary = {
        "test_direction": DIRECTION,
        "motor_id": MOTOR_ID,
        "load_cell": LOAD_CELL,
        "stop_reason": test.stop_reason or "",
        "limit_confirmed": confirmed,
        "max_angle_deg": max_angle,
        "bend_direction": direction_name(max_angle),
        "max_angle_time_s": t_reach - t0 if t_reach is not None else nan,
        "string_force_at_max_angle_N": m["string_force_N"] if m else nan,
        "load_cell_force_at_max_angle_N": m["load_cell_force_N"] if m else nan,
        "raw_value_at_max_angle": m["raw_value"] if m else "",
        "angle_at_max_angle_pair_deg": m["angle_deg"] if m else nan,
        "limit_detected_time_s": t_detect - t0 if t_detect is not None else nan,
        "string_force_at_detection_N": interp_force(t_detect),
        "initial_stiffness_N_per_deg": k0 if k0 is not None else nan,
        "initial_stiffness_source": ("fixed" if INITIAL_STIFFNESS_N_PER_DEG is not None
                                     else "measured" if k0 is not None else "none"),
        "stiffness_threshold_N_per_deg": STIFFNESS_RATIO * k0 if k0 is not None else nan,
        "stiffness_at_max_angle_N_per_deg": limit["k_reach"] if limit else nan,
        "largest_stiffness_ratio": test.analyser.ratio_max,
        "motor_stop_time_s": t_stop - t0 if t_stop is not None else nan,
        "motor_angle_at_stop_deg": motor_deg(t_stop) if t_stop is not None else nan,
        "string_force_at_stop_N": interp_force(t_stop),
        "largest_angle_deg": largest,
        "max_string_force_N": float(np.max(f_t)) if len(f_t) else nan,
        "return_result": test.return_result or "",
        "n_force_values": len(ft),
        "load_cell_rate_hz": (len(ft) - 1) / span_f if span_f > 0 else nan,
        "n_frames_analysed": len(frames),
        "frames_ok_percent": 100.0 * np.count_nonzero(fr_ok) / len(frames) if frames else nan,
        "frames_dropped": test.camera.n_dropped,
        "analysed_fps": (len(fr_t) - 1) / span_a if span_a > 0 else nan,
        "camera_fps": test.camera_fps,
        "analysis_time_per_frame_ms": test.analysis_time_s * 1000.0,
        "analyse_every_n_frames": ANALYSE_EVERY_N_FRAMES,
        "initial_force_range_N": f"{INITIAL_FORCE_RANGE_N[0]}-{INITIAL_FORCE_RANGE_N[1]}",
        "stiffness_window_s": STIFFNESS_WINDOW_S,
        "stiffness_ratio_setting": STIFFNESS_RATIO,
        "stiffness_confirm_s": STIFFNESS_CONFIRM_S,
        "limit_min_force_rise_N": LIMIT_MIN_FORCE_RISE_N,
        "max_string_force_setting_N": MAX_STRING_FORCE_N if MAX_STRING_FORCE_N is not None
        else "",
        "motor_travel_deg": TRAVEL_DEG,
        "outward_speed": OUTWARD_SPEED,
        "outward_ramp_deg_s": OUTWARD_RAMP_DEG_S if OUTWARD_RAMP_DEG_S is not None else "",
        "return_speed": RETURN_SPEED,
        "return_ramp_deg_s": RETURN_RAMP_DEG_S if RETURN_RAMP_DEG_S is not None else "",
        "motor_torque": MOTOR_TORQUE,
        "positive_angle_direction": POSITIVE_ANGLE_DIRECTION,
        "load_cell_conversion_raw_per_g": CONVERSION,
        "string_angle_deg": STRING_ANGLE_DEG,
    }
    events = {"t_reach": t_reach - t0 if t_reach is not None else None,
              "t_detect": t_detect - t0 if t_detect is not None else None,
              "t_stop": t_stop - t0 if t_stop is not None else None}
    return {"rows": rows, "frame_rows": frame_rows, "summary": summary, "events": events,
            "j_max": j_max, "confirmed": confirmed, "max_angle": max_angle}


def write_limit_csv(path, rows):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["sample_index", "time_s", "phase", "motor_stopped", "raw_value",
                    "load_cell_force_N", "string_force_N", "angle_deg", "frame_index",
                    "frame_time_s", "frame_time_diff_s", "motor_angle_deg", "is_max_angle"])
        for r in rows:
            w.writerow([r["sample_index"], fmt(r["time_s"]), r["phase"], r["motor_stopped"],
                        r["raw_value"], fmt(r["load_cell_force_N"], 5),
                        fmt(r["string_force_N"], 5), fmt(r["angle_deg"]),
                        "" if r["frame_index"] is None else r["frame_index"],
                        fmt(r["frame_time_s"]), fmt(r["frame_time_diff_s"]),
                        fmt(r["motor_angle_deg"], 2), r["is_max_angle"]])


def write_frames_csv(path, frame_rows):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["frame_index", "time_s", "phase", "angle_deg", "ecc_correlation",
                    "tracking_ok", "status", "retried",
                    "string_force_N", "raw_value", "stiffness_N_per_deg", "stiffness_ratio",
                    "in_limit_window", "is_max_angle"])

        def fmt_k(x):
            return "inf" if x == float("inf") else fmt(x)

        for r in frame_rows:
            w.writerow([r["frame_index"], fmt(r["time_s"]), r["phase"], fmt(r["angle_deg"]),
                        fmt(r["ecc_correlation"]), r["tracking_ok"], r["status"],
                        r["retried"],
                        fmt(r["string_force_N"], 5), fmt(r["raw_value"], 1),
                        fmt_k(r["stiffness_N_per_deg"]), fmt_k(r["stiffness_ratio"]),
                        r["in_limit_window"], r["is_max_angle"]])


def write_summary_csv(path, run_name, summary):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["run_folder"] + list(summary))
        w.writerow([run_name] + [v if isinstance(v, str) else fmt(v)
                                 if isinstance(v, float) else v for v in summary.values()])


def save_plot(path, res, run_name):
    """Angle vs force with the max angle marked (+ angle and force vs time)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fkey, flabel = {"string": ("string_force_N", "string force F_T (N)"),
                    "load_cell": ("load_cell_force_N", "load cell force F_L (N)"),
                    "raw": ("raw_value", "raw load cell value")}[PLOT_FORCE]
    alabel = f"joint angle (deg, + = {POSITIVE_ANGLE_DIRECTION})"
    rows, frow = res["rows"], res["frame_rows"]
    t = np.array([r["time_s"] for r in rows], dtype=np.float64)
    f = np.array([r[fkey] for r in rows], dtype=np.float64)
    a = np.array([r["angle_deg"] for r in rows], dtype=np.float64)
    ph = np.array([r["phase"] for r in rows])
    ft_ = np.array([r["time_s"] for r in frow], dtype=np.float64)
    fa_ = np.array([r["angle_deg"] if r["tracking_ok"] else np.nan for r in frow],
                   dtype=np.float64)
    fph = np.array([r["phase"] for r in frow])

    def style(ax):
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        for side in ("left", "bottom"):
            ax.spines[side].set_color(TEXT2_COLOR)
        ax.tick_params(colors=TEXT2_COLOR, labelcolor=TEXT_COLOR, labelsize=8)
        ax.grid(True, color=GRID_COLOR, lw=0.8)
        ax.set_axisbelow(True)

    confirmed = res["confirmed"]
    names = {"at the limit": "at the limit" if confirmed else "motor stopped (hold)"}

    def grouped(ax, x, y, phases, lw=1.8, label=True):
        """One line per phase group; each group is joined to the first point of the next."""
        for name, members, color, z in PLOT_GROUPS:
            m = np.isin(phases, members)
            if not m.any():
                continue
            m = m | np.r_[False, m[:-1]]
            ax.plot(np.where(m, x, np.nan), np.where(m, y, np.nan), "-", color=color, lw=lw,
                    zorder=z, label=names.get(name, name) if label else None)

    fig = plt.figure(figsize=PLOT_FIGSIZE if PLOT_TIME_PANELS else (7, 5.5))
    if PLOT_TIME_PANELS:
        gs = fig.add_gridspec(3, 2, width_ratios=(1.25, 1), wspace=0.28, hspace=0.14)
        ax = fig.add_subplot(gs[:, 0])
        ax_a = fig.add_subplot(gs[0, 1])
        ax_f = fig.add_subplot(gs[1, 1], sharex=ax_a)
        ax_k = fig.add_subplot(gs[2, 1], sharex=ax_a)
    else:
        ax = fig.add_subplot(111)

    # main panel: angle vs force
    x, y = (a, f) if PLOT_ANGLE_ON_X else (f, a)
    grouped(ax, x, y, ph)
    j = res["j_max"]
    max_angle = res["max_angle"]
    if math.isfinite(max_angle):
        if PLOT_ANGLE_ON_X:
            ax.axvline(max_angle, color=TEXT2_COLOR, lw=0.8, ls="--", zorder=1)
        else:
            ax.axhline(max_angle, color=TEXT2_COLOR, lw=0.8, ls="--", zorder=1)
    if j is not None and math.isfinite(rows[j]["angle_deg"]):
        r = rows[j]
        px, py = (r["angle_deg"], r[fkey]) if PLOT_ANGLE_ON_X else (r[fkey], r["angle_deg"])
        ftxt = f"{r[fkey]:.0f}" if PLOT_FORCE == "raw" else f"{r[fkey]:.2f} N"
        values = (f"{max_angle:+.2f} deg ({direction_name(max_angle) or '-'}) at "
                  f"{flabel.split(' (')[0].split()[-1]} = {ftxt}")
        label = (f"max angle reached: {values}" if confirmed
                 else f"largest angle (limit NOT confirmed): {values}")
        ax.plot([px], [py], "o", ms=10, zorder=5, label=label,
                mfc=TEXT_COLOR if confirmed else "white",
                mec="white" if confirmed else TEXT_COLOR, mew=2)
    ax.set_xlabel(alabel if PLOT_ANGLE_ON_X else flabel, color=TEXT_COLOR)
    ax.set_ylabel(flabel if PLOT_ANGLE_ON_X else alabel, color=TEXT_COLOR)
    style(ax)
    # legends outside the data, so they never hide a curve whatever the joint does
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.11), ncol=2, fontsize=8,
              frameon=False)

    if PLOT_TIME_PANELS:
        grouped(ax_a, ft_, fa_, fph, lw=1.5, label=False)
        grouped(ax_f, t, f, ph, lw=1.5, label=False)
        # stiffness ratio, drawn at the middle of its window ("inf" = above the panel)
        kr = np.array([r["stiffness_ratio"] for r in frow], dtype=np.float64)
        kt = ft_ - 0.5 * STIFFNESS_WINDOW_S
        finite = np.isfinite(kr)
        grouped(ax_k, kt, np.where(finite, kr, np.nan), fph, lw=1.5, label=False)
        top = max(STIFFNESS_RATIO * 1.5, np.nanmax(kr[finite]) * 1.05 if finite.any() else 0)
        ax_k.set_ylim(min(0.0, np.nanmin(kr[finite])) if finite.any() else 0.0, top)
        inf_t = kt[np.isinf(kr)]
        if len(inf_t):
            ax_k.plot(inf_t, np.full(len(inf_t), top), "^", ms=4, color=TEXT2_COLOR,
                      clip_on=False, label="k infinite")
        ax_k.axhline(STIFFNESS_RATIO, color=TEXT2_COLOR, lw=0.8, ls="--",
                     label=f"limit: {STIFFNESS_RATIO:g} x k0")
        ax_k.legend(loc="upper left", fontsize=7, frameon=False)
        ev = res["events"]
        marks = (("t_reach", "max angle reached", "-", TEXT_COLOR),
                 ("t_detect", "limit detected", "--", TEXT2_COLOR),
                 ("t_stop", "motor stopped", ":", TEXT2_COLOR))
        for key, lab, ls, col in marks:
            if ev[key] is None or (key == "t_reach" and not confirmed):
                continue
            for k, axis in enumerate((ax_a, ax_f, ax_k)):
                axis.axvline(ev[key], color=col, ls=ls, lw=1.0, label=lab if k == 0 else None)
        ax_a.set_ylabel("angle (deg)", color=TEXT_COLOR)
        ax_f.set_ylabel(flabel.split(" (")[0] + ("" if PLOT_FORCE == "raw" else " (N)"),
                        color=TEXT_COLOR)
        k0 = res["summary"]["initial_stiffness_N_per_deg"]
        ax_k.set_ylabel("k / k0" + (f"\n(k0 {k0:.3f} N/deg)" if math.isfinite(k0) else ""),
                        color=TEXT_COLOR)
        ax_k.set_xlabel("time (s)", color=TEXT_COLOR)
        plt.setp(ax_a.get_xticklabels(), visible=False)
        plt.setp(ax_f.get_xticklabels(), visible=False)
        style(ax_a)
        style(ax_f)
        style(ax_k)
        if ax_a.get_legend_handles_labels()[0]:
            ax_a.legend(loc="lower left", bbox_to_anchor=(0.0, 1.0), ncol=3, fontsize=8,
                        frameon=False, borderaxespad=0.2)

    s = res["summary"]
    title = (f"Limit test {run_name}: max angle {max_angle:+.2f} deg "
             f"({direction_name(max_angle) or '-'})")
    if not confirmed:
        title += f" - limit NOT confirmed ({s['stop_reason']})"
    fig.suptitle(title, fontsize=11, color=TEXT_COLOR)
    fig.savefig(path, dpi=PLOT_DPI, bbox_inches="tight")
    plt.close(fig)


def save_tracked_video(path, test, res):
    frames = test.analyser.results
    frow = res["frame_rows"]
    if not frames or frames[0]["jpeg"] is None:
        return
    span = frames[-1]["t"] - frames[0]["t"]
    fps = (len(frames) - 1) / span if len(frames) > 1 and span > 0 else 10.0
    ev = res["events"]
    lim = test.analyser.limit
    writer = None
    for r, fr in zip(frames, frow):
        if r["jpeg"] is None:
            continue
        img = cv2.imdecode(r["jpeg"], cv2.IMREAD_COLOR)
        if img is None:
            continue
        if writer is None:
            h, w = img.shape[:2]
            writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*TRACKED_VIDEO_CODEC), fps,
                                     (w, h))
            if not writer.isOpened():
                print(f"  WARNING: cannot write {path}")
                return
        draw_outline(img, r["W"], test.polygon, r["ok"])
        f_txt = f"{fr['string_force_N']:.2f} N" if math.isfinite(fr["string_force_N"]) else "--"
        put_text(img, f"t = {fr['time_s']:.2f} s  {fr['phase']}  angle {angle_text(r['angle'])}",
                 (10, 22))
        put_text(img, f"F_T {f_txt}  {r['status']}", (10, 44),
                 (255, 255, 255) if r["ok"] else (0, 0, 255), 0.45)
        if res["confirmed"] and ev["t_reach"] is not None \
                and ev["t_reach"] <= fr["time_s"] < ev["t_reach"] + 1.0:
            put_text(img, "MAX ANGLE REACHED", (10, 70), (0, 255, 255), 0.7)
        if lim is not None and fr["time_s"] >= ev["t_detect"]:
            put_text(img, f"limit detected: max angle {lim['max_angle']:+.2f} deg", (10, 96),
                     (0, 255, 255), 0.55)
        writer.write(img)
    if writer is not None:
        writer.release()
        print(f"  tracked video saved: {os.path.basename(path)} ({len(frames)} frames, "
              f"{fps:.1f} fps)")


def save_results(out_dir, run_name, test):
    os.makedirs(out_dir, exist_ok=True)
    res = build_results(test)
    write_limit_csv(os.path.join(out_dir, LIMIT_CSV_NAME), res["rows"])
    write_frames_csv(os.path.join(out_dir, FRAMES_CSV_NAME), res["frame_rows"])
    write_summary_csv(os.path.join(out_dir, SUMMARY_CSV_NAME), run_name, res["summary"])
    h, w = test.ref_bgr.shape[:2]
    with open(os.path.join(out_dir, ROI_FILE_NAME), "w") as f:
        json.dump({"polygon": test.polygon.tolist(), "image_size": [w, h]}, f, indent=2)
    ref = np.clip(test.ref_bgr, 0, 255).astype(np.uint8)
    cv2.polylines(ref, [np.round(test.polygon).astype(np.int32)], True, (0, 255, 0), 1,
                  cv2.LINE_AA)
    cv2.imwrite(os.path.join(out_dir, REFERENCE_IMAGE_NAME), ref)
    print(f"Saved: {LIMIT_CSV_NAME}, {FRAMES_CSV_NAME}, {SUMMARY_CSV_NAME}, {ROI_FILE_NAME}")

    s = res["summary"]
    print("\n================ RESULT ================")
    print(f"Stop reason: {s['stop_reason']}   limit confirmed: {s['limit_confirmed']}")
    print(f"MAX ANGLE: {angle_text(s['max_angle_deg'])}, reached at t = "
          f"{s['max_angle_time_s']:.2f} s with F_T = {s['string_force_at_max_angle_N']:.3f} N "
          f"(raw {s['raw_value_at_max_angle']})")
    if s["limit_confirmed"]:
        print(f"Limit detected at t = {s['limit_detected_time_s']:.2f} s "
              f"(F_T = {s['string_force_at_detection_N']:.3f} N)")
    print(f"Motor stopped at t = {s['motor_stop_time_s']:.2f} s, motor at "
          f"{s['motor_angle_at_stop_deg']:+.1f} deg, F_T = {s['string_force_at_stop_N']:.3f} N")
    print(f"Largest angle measured {s['largest_angle_deg']:+.2f} deg, largest F_T "
          f"{s['max_string_force_N']:.3f} N")
    print(f"{s['n_frames_analysed']} frames analysed ({s['frames_ok_percent']:.1f} % ok, "
          f"{s['frames_dropped']} dropped, {s['analysed_fps']:.1f} /s); "
          f"{s['n_force_values']} force values ({s['load_cell_rate_hz']:.1f} /s)")
    print("========================================\n")

    try:
        save_plot(os.path.join(out_dir, PLOT_NAME), res, run_name)
        print(f"  plot saved: {PLOT_NAME}")
    except ImportError:
        print("WARNING: matplotlib not installed, plot skipped (pip install matplotlib)")
    if SAVE_TRACKED_VIDEO:
        save_tracked_video(os.path.join(out_dir, TRACKED_VIDEO_NAME), test, res)
    print(f"Results saved in {out_dir}")


# ---------------------------------- Main -----------------------------------
def main():
    check_settings()
    apply_direction()
    print(f"Direction '{DIRECTION}': motor ID {MOTOR_ID}, travel up to {TRAVEL_DEG:+g} deg, "
          f"load cell {LOAD_CELL} ({CONVERSION:g} raw per g)")
    other = "right" if POSITIVE_ANGLE_DIRECTION == "left" else "left"
    print(f"Angle sign: angle_deg > 0 = bending to the {POSITIVE_ANGLE_DIRECTION.upper()} of "
          f"the image ({'counter-clockwise' if ANGLE_SIGN > 0 else 'clockwise'} on the image), "
          f"< 0 = {other.upper()}.")

    motor_port, handler = open_motor()
    try:
        enable_torque(handler)
        origin = ORIGIN_POS_STEPS
        if origin is None:
            origin = read_position(handler)
            if origin is None:
                raise RuntimeError("Could not read the motor's current position")
            print(f"Using the current motor position as origin: {origin} steps")
        else:
            print(f"Using the fixed origin: {origin} steps")
        target = origin + deg_to_steps(TRAVEL_DEG)
        if abs(target) > PROTOCOL_LIMIT_STEPS:
            raise ValueError(f"End of travel {target} steps cannot be sent to the servo "
                             f"(limit +/-{PROTOCOL_LIMIT_STEPS} steps).")
        if CHECK_POSITION_RANGE and not (POSITION_MIN_STEPS <= target <= POSITION_MAX_STEPS):
            raise ValueError(f"End of travel {target} steps is outside "
                             f"{POSITION_MIN_STEPS}-{POSITION_MAX_STEPS}.")
        print(f"End of travel (if no limit is detected): {target} steps")
    except Exception:
        motor_port.closePort()
        raise

    # name of the output folder: date and time of the launch (as force_test.py) + suffix
    run_name = datetime.now().strftime("%Y-%m-%d_%H-%M-%S") + FOLDER_SUFFIX + f"_{DIRECTION}"
    out_dir = os.path.join(BASE_OUTPUT_DIR, run_name)

    loadcell = camera = None
    try:
        loadcell = LoadCellReader(open_loadcell())
        loadcell.start()
        camera = CameraGrabber()
        camera.start()
        time.sleep(CAMERA_WARMUP_S)
        if not loadcell.wait_for_value(LOADCELL_CHECK_S):
            raise RuntimeError(
                f"no value from load cell {LOAD_CELL} in {LOADCELL_CHECK_S:g} s (last message "
                f"from the Arduino: {loadcell.last_message!r}). Is ReadLoadCell2.ino on the "
                "Arduino, and is this load cell wired? Nothing has moved.")
        print(f"Load cell {LOAD_CELL} sends values.")
    except Exception:
        if camera:
            camera.close()
        if loadcell:
            loadcell.close()
        motor_port.closePort()
        raise

    test = LimitTest(handler, loadcell, camera, origin, target)
    error = None
    try:
        test.run()
    except KeyboardInterrupt:
        print("Interrupted by user.")
    except Exception as e:
        error = e
        print(f"ERROR: {e}")
    finally:
        try:
            test.finish_recording()
        except Exception as e:
            print(f"WARNING while stopping the recording: {e}")
        try:
            move_blocking(handler, origin, POSITIONING_SPEED)
        except Exception:
            pass
        cv2.destroyAllWindows()
        camera.close()
        motor_port.closePort()
        loadcell.close()

    if test.recorded:
        if test.stop_reason is None:
            test.stop_reason = "error" if error is not None else "interrupted"
        save_results(out_dir, run_name, test)
    else:
        print("Nothing was recorded, no folder written.")
    if error is not None:
        raise error


if __name__ == "__main__":
    main()
