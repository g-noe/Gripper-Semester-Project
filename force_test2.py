#!/usr/bin/env python
"""
Force test with 2 motors and 3 load cells, while a USB camera films each position.

  * Two Feetech HLS servos on the same bus (daisy-chained), told apart by their ID.
    Motor 1 moves the joint in one direction. Motor 2 moves it in two directions
    (its targets can be positive or negative).
  * Three load cells (one HX711 each) on one Arduino running ReadLoadCell2.ino. Each
    value comes with its load cell number (1 to 3). Both formats of ReadLoadCell2.ino
    are read: one line per value ("Value 2: -1532") or one line with all the values
    ("Values: -1532 870 12"); nothing to change here when SEND_MODE changes there.

POSITIONS
A position = one target for each motor, in degrees from that motor's origin.
CONTROL_METHOD chooses how they are given:
  "list": position k is (LIST_MOTOR1_DEG[k], LIST_MOTOR2_DEG[k]); both lists have the
          same length.
  "grid": each motor has a number of positions and an angle between two of them.
          HOLDING_MOTOR holds one of its targets while the other motor (the sweeping
          motor) goes through all its positions; then HOLDING_MOTOR goes one step
          further and the sweeping motor goes through all its positions again, until
          every combination is done. Both motors start at their origin, so the grid
          contains every combination except "both at the origin" (full grid).
          A motor with 0 positions stays at its origin.
          Motor 2 is symmetric: +step, +2*step, ... and -step, -2*step, ...
          (MOTOR2_NUM_POSITIONS_PER_SIDE per side), all of one side then all of the
          other, or alternating (MOTOR2_SIDE_ORDER), starting with MOTOR2_FIRST_SIDE.
  Example, grid: motor 1 = 2 positions of -30 deg, motor 2 = 1 position per side of
  20 deg, HOLDING_MOTOR = 1 -> (motor 1, motor 2) =
      (0, +20) (0, -20) (-30, 0) (-30, +20) (-30, -20) (-60, 0) (-60, +20) (-60, -20)

SEQUENCE, for each position (both motors start at their origin):
    1. camera starts recording (frames kept raw in RAM); a short pre-roll passes
    2. load cell recording starts and the motors go to their targets:
         MOVE_MODE = "one_at_a_time": HOLDING_MOTOR first, then the other motor
         MOVE_MODE = "together"     : both at the same time
       A motor whose target is its origin does not move.
    3. both motors are at their target (motor_stopped = True): values keep being
       recorded for MEASURE_DURATION_S seconds
    4. the motors go back to their origin (motor_stopped = False):
         "one_at_a_time": the other motor first, HOLDING_MOTOR last
         "together"     : both at the same time
       Values and video stop as soon as both motors are back.
    5. at the origin (nothing is moving, nothing is recorded): the CSV is written,
       the video is encoded to video_<position_number>.mp4, then ORIGIN_WAIT_S
    6. tare of all the load cells ('T'); we wait for "TARE_DONE"
    7. next position
In "one_at_a_time", HOLDING_MOTOR is the first to leave and the last to come back, so
in the grid method it holds its angle while the other motor moves (both methods use
HOLDING_MOTOR for this order).

Everything goes into a new folder named after the date and time of the run:
    <BASE_OUTPUT_DIR>/YYYY-MM-DD_HH-MM-SS/force_test_2.csv
    <BASE_OUTPUT_DIR>/YYYY-MM-DD_HH-MM-SS/video_1.mp4, video_2.mp4, ...

Threads (the main thread only drives the motors and the sequence):
  * LoadCellReader : the only reader of the Arduino serial port. Stores every value
                     in RAM with its reception time, load cell number and phase while
                     recording is on.
  * CameraRecorder : grabs frames continuously, keeps them raw in RAM while recording
                     is on. No encoding or disk access in this thread.

CSV: one row per load cell value (the 3 load cells are mixed, in time order):
    position_number, motor1_target_deg, motor2_target_deg, load_cell, raw_value,
    motor_stopped, phase, time_s
  motor*_target_deg : target of the position, degrees from that motor's origin
  load_cell         : 1, 2 or 3
  motor_stopped     : True while both motors are at their target (phase "hold")
  phase             : out_motor1 / out_motor2 / out_both (going to the target),
                      hold, back_motor1 / back_motor2 / back_both (going back)
  time_s            : time (PC clock, when the value is received) since the first
                      value recorded for that position, whatever its load cell.
                      In the "Values:" format the load cells of one line share it.
NOTE: the CSV differs from force_test.csv. Post-processing (joint angle from the videos):
video_angle_sync2.py or video_angle_sync_homography2.py (not video_angle_sync.py).
results_analysis.ipynb does not read it as is.

Requirements:  pip install pyserial opencv-python
               the NEW scservo_sdk folder (the one containing hls.py) next to this
               script or in its parent folder.
Motors: Feetech HLS servos (uses the `hls` class of scservo_sdk).
"""

import csv
import os
import re
import sys
import threading
import time
from datetime import datetime

import cv2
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

# --- Motor IDs (each servo needs a different ID on the bus) ---
MOTOR1_ID = 1                 # motor 1: moves the joint in ONE direction
MOTOR2_ID = 2                 # motor 2: moves the joint in TWO directions (+ and -)

# --- Positions ---
CONTROL_METHOD = "grid"       # "grid" or "list" (see the top of the file)

# Method "list": one target per position for each motor, in degrees from its origin.
# Both lists must have the same length (index 0 = position 1, index 1 = position 2...).
LIST_MOTOR1_DEG = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 
                   0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
LIST_MOTOR2_DEG = [40.0, -40.0, 80.0, -80.0, 120.0, -120.0, 160.0, -160.0, 200.0, -200.0, 
                   240.0, -240.0, 250.0, -280.0, 260.0, -320.0, 270.0, -360.0, 280.0, -400.0]

# Method "grid"
HOLDING_MOTOR = 1             # 1 or 2: holds its target while the other motor goes through
                              # all its positions, then goes one step further
MOTOR1_NUM_POSITIONS = 0      # 0 = motor 1 stays at its origin
MOTOR1_ANGLE_STEP_DEG = -45.0 # angle between two consecutive positions (deg)
MOTOR2_NUM_POSITIONS_PER_SIDE = 6   # positions on EACH side; 0 = motor 2 stays at its origin
MOTOR2_ANGLE_STEP_DEG = 40.0  # positions +/- k * step (only the size of the step is used)
MOTOR2_SIDE_ORDER = "alternate"  # "one_side_then_other": +s, +2s, -s, -2s
                                           # "alternate"          : +s, -s, +2s, -2s
MOTOR2_FIRST_SIDE = "positive"             # "positive" or "negative": side done first

# --- Movement (both methods) ---
MOVE_MODE = "one_at_a_time"   # "one_at_a_time": HOLDING_MOTOR goes out first and comes back
                              #                  last, the other motor in between
                              # "together": both motors move at the same time
MEASURE_DURATION_S = 15.0     # how long the load cells are read once both motors are at target
ORIGIN_WAIT_S = 10.0          # wait at the origin before taring

# --- Output ---
BASE_OUTPUT_DIR = "."         # a sub-folder named YYYY-MM-DD_HH-MM-SS is created in it
OUTPUT_CSV = "force_test_2.csv"
VIDEO_NAME_FORMAT = "video_{}.mp4"   # {} = position number

# --- Motor settings ---
MOTOR_BAUDRATE = 1000000
MOTOR1_SPEED = 10             # speed unit = 0.732 rpm  (60 -> ~43.9 rpm)
MOTOR1_ACC = 10               # acceleration unit = 8.7 deg/s^2
MOTOR1_TORQUE = 1000          # goal torque (HLS). Limits the force the motor can apply!
MOTOR2_SPEED = 10             # same settings for motor 2
MOTOR2_ACC = 10
MOTOR2_TORQUE = 1000
STALL_WINDOW_S = 0.3          # (both motors) a motor is considered stopped if its position
STALL_TOL_STEPS = 2           #   changes by less than STALL_TOL over this window
                              #   (e.g. blocked by the load)
ORIGIN1_POS_STEPS = None      # origin of motor 1: None = its CURRENT position at launch,
ORIGIN2_POS_STEPS = None      #   or a fixed value in steps (same for motor 2)
STEPS_PER_REV = 4096          # 4096 steps = 360 deg
CHECK_POSITION_RANGE = False  # True: stop if a target is outside POSITION_MIN/MAX_STEPS
                              # False: no check, the motors may be sent past 0-4095
POSITION_MIN_STEPS = 0        # allowed position range (only used if the check is on)
POSITION_MAX_STEPS = 4095
PROTOCOL_LIMIT_STEPS = 32767  # the servo command is 15 bits + sign: always enforced
MOVE_TIMEOUT_S = 30.0         # safety timeout while waiting for a move to end

# --- Arduino / load cell settings ---
NUM_LOAD_CELLS = 3            # must match NUM_CELLS in ReadLoadCell2.ino
LOADCELL_BAUDRATE = 115200
ARDUINO_BOOT_WAIT_S = 3.0     # Arduino usually resets when the port is opened
TARE_COMMAND = b"T"
TARE_DONE_REPLY = "TARE_DONE"
TARE_TIMEOUT_S = 10.0
LOADCELL_CHECK_S = 5.0        # before the first move, wait up to this long for a value
                              # from every load cell
REQUIRE_ALL_LOAD_CELLS = True # True: stop before moving if a load cell sends nothing
                              # False: only print a warning

# --- Camera settings ---
ENABLE_CAMERA = True          # False = run the test without camera
CAMERA_INDEX = 1              # index of the ELP camera (may change with the USB hub)
CAMERA_BACKEND = cv2.CAP_DSHOW if sys.platform.startswith("win") else cv2.CAP_ANY
CAMERA_WIDTH = 640            # NOTE: raw frames are kept in RAM, see memory note below
CAMERA_HEIGHT = 480
CAMERA_FPS = 30
CAMERA_WARMUP_S = 2.0         # let auto-exposure settle after opening the camera
VIDEO_PRE_ROLL_S = 1.0        # recording starts this long before the motors move
VIDEO_CODEC = "mp4v"
# Memory note: one frame = WIDTH * HEIGHT * 3 bytes (640x480 -> 0.9 MB,
# 1280x720 -> 2.8 MB, 1600x1200 -> 5.8 MB). One video holds
# (pre-roll + up to 4 moves + measurement) * FPS frames, freed after each position.
# ===========================================================================

MOTORS = (1, 2)
MOTOR_IDS = {1: MOTOR1_ID, 2: MOTOR2_ID}
MOTOR_SETTINGS = {1: (MOTOR1_SPEED, MOTOR1_ACC, MOTOR1_TORQUE),   # (speed, acc, torque)
                  2: (MOTOR2_SPEED, MOTOR2_ACC, MOTOR2_TORQUE)}
CSV_COLUMNS = ["position_number", "motor1_target_deg", "motor2_target_deg", "load_cell",
               "raw_value", "motor_stopped", "phase", "time_s"]
HOLD_PHASE = "hold"


def deg_to_steps(deg):
    return int(round(deg * STEPS_PER_REV / 360.0))


def other_motor(motor):
    return 2 if motor == 1 else 1


def check_settings():
    """Stops before anything moves if a setting has an impossible value."""
    choices = {"CONTROL_METHOD": (CONTROL_METHOD, ("grid", "list")),
               "MOVE_MODE": (MOVE_MODE, ("one_at_a_time", "together")),
               "HOLDING_MOTOR": (HOLDING_MOTOR, (1, 2)),
               "MOTOR2_SIDE_ORDER": (MOTOR2_SIDE_ORDER, ("one_side_then_other", "alternate")),
               "MOTOR2_FIRST_SIDE": (MOTOR2_FIRST_SIDE, ("positive", "negative"))}
    for name, (value, allowed) in choices.items():
        if value not in allowed:
            raise ValueError(f"{name} = {value!r}: must be one of {allowed}")
    if MOTOR1_ID == MOTOR2_ID:
        raise ValueError("MOTOR1_ID and MOTOR2_ID must be different")
    if MOTOR1_NUM_POSITIONS < 0 or MOTOR2_NUM_POSITIONS_PER_SIDE < 0:
        raise ValueError("The numbers of positions must be >= 0")
    if NUM_LOAD_CELLS < 1:
        raise ValueError("NUM_LOAD_CELLS must be >= 1")


# ------------------------------- Positions -------------------------------
def grid_positions_of(motor):
    """Targets (deg from the origin) of `motor` in the grid method, in order, without
    the origin."""
    if motor == 1:
        return [k * MOTOR1_ANGLE_STEP_DEG for k in range(1, MOTOR1_NUM_POSITIONS + 1)]
    step = abs(MOTOR2_ANGLE_STEP_DEG)
    first = 1.0 if MOTOR2_FIRST_SIDE == "positive" else -1.0
    first_side = [first * k * step for k in range(1, MOTOR2_NUM_POSITIONS_PER_SIDE + 1)]
    other_side = [-a for a in first_side]
    if MOTOR2_SIDE_ORDER == "one_side_then_other":
        return first_side + other_side
    return [a for pair in zip(first_side, other_side) for a in pair]   # alternate


def build_positions():
    """List of positions, each a dict {1: motor 1 target (deg), 2: motor 2 target (deg)}."""
    if CONTROL_METHOD == "list":
        if len(LIST_MOTOR1_DEG) != len(LIST_MOTOR2_DEG):
            raise ValueError(f"LIST_MOTOR1_DEG has {len(LIST_MOTOR1_DEG)} values and "
                             f"LIST_MOTOR2_DEG {len(LIST_MOTOR2_DEG)}: they need the same number")
        positions = [{1: float(a), 2: float(b)}
                     for a, b in zip(LIST_MOTOR1_DEG, LIST_MOTOR2_DEG)]
    else:
        holding, sweeping = HOLDING_MOTOR, other_motor(HOLDING_MOTOR)
        positions = []
        for h in [0.0] + grid_positions_of(holding):
            for s in [0.0] + grid_positions_of(sweeping):
                if h == 0 and s == 0:
                    continue  # both at the origin: not a position
                positions.append({holding: h, sweeping: s})
    if not positions:
        raise ValueError("No position to test: give at least one position to a motor")
    return positions


def movement_steps(moving, direction):
    """How the motors in `moving` go out (direction "out") or back ("back"):
    a list of (phase name, [motors moving together])."""
    if not moving:
        return []
    if MOVE_MODE == "together" or len(moving) == 1:
        name = "both" if len(moving) == 2 else f"motor{moving[0]}"
        return [(f"{direction}_{name}", list(moving))]
    order = [HOLDING_MOTOR, other_motor(HOLDING_MOTOR)]
    if direction == "back":
        order.reverse()  # the holding motor comes back last
    return [(f"{direction}_motor{m}", [m]) for m in order]


# ----------------------------- Motor helpers -----------------------------
def open_motor_bus():
    port = PortHandler(MOTOR_PORT)
    handler = HlsPacketHandler(port)
    if not port.openPort():
        raise RuntimeError(f"Failed to open motor port {MOTOR_PORT}")
    if not port.setBaudRate(MOTOR_BAUDRATE):
        raise RuntimeError("Failed to set motor baudrate")
    return port, handler


def read_position(handler, motor_id):
    pos, res, err = handler.ReadPos(motor_id)
    return pos if res == COMM_SUCCESS else None


def enable_torque(handler, motor_id):
    """Make sure the servo torque is on (it stays off if a previous script disabled it)."""
    res, err = handler.write1ByteTxRx(motor_id, HLS_TORQUE_ENABLE, 1)
    if res != COMM_SUCCESS:
        raise RuntimeError(f"Motor ID {motor_id}: {handler.getTxRxResult(res)}")


def send_goal(handler, motor, position):
    """Send the goal position (steps) of motor 1 or 2, with that motor's own speed,
    acceleration and torque (MOTOR1_* / MOTOR2_*)."""
    motor_id = MOTOR_IDS[motor]
    speed, acc, torque = MOTOR_SETTINGS[motor]
    res, err = handler.WritePosEx(motor_id, position, speed, acc, torque)
    if res != COMM_SUCCESS:
        raise RuntimeError(f"Motor {motor} (ID {motor_id}): {handler.getTxRxResult(res)}")
    if err != 0:
        raise RuntimeError(f"Motor {motor} (ID {motor_id}): {handler.getRxPacketError(err)}")


def move_motors(handler, goals):
    """goals = {motor (1 or 2): position in steps}. Sends every goal (one after the other,
    ~1 ms apart on the bus), then blocks until EVERY motor of `goals` has stopped.

    A motor is considered stopped when the servo reports "not moving", or when its
    position no longer changes (it may be blocked by the load before reaching its goal).
    """
    for motor, position in goals.items():
        send_goal(handler, motor, position)

    time.sleep(0.15)  # let the motors start moving before polling their status
    t0 = time.time()
    ref = {m: (read_position(handler, MOTOR_IDS[m]), time.time()) for m in goals}
    pending = set(goals)
    while pending:
        for m in sorted(pending):
            moving, res, err = handler.ReadMoving(MOTOR_IDS[m])
            if res == COMM_SUCCESS and moving == 0:
                pending.discard(m)
                continue
            # stall / blocked detection
            pos = read_position(handler, MOTOR_IDS[m])
            now = time.time()
            ref_pos, ref_time = ref[m]
            if pos is None:
                continue
            if ref_pos is None or abs(pos - ref_pos) > STALL_TOL_STEPS:
                ref[m] = (pos, now)
            elif now - ref_time >= STALL_WINDOW_S:
                pending.discard(m)
        if pending and time.time() - t0 > MOVE_TIMEOUT_S:
            raise TimeoutError(f"Motor(s) {sorted(pending)} did not stop in time "
                               f"(goals in steps {goals})")
        time.sleep(0.02)


# --------------------------- Load cell helpers ---------------------------
VALUE_LINE = re.compile(r"^Value\s+(\d+)\s*:\s*(-?\d+)$")   # "Value 2: -1532"
VALUES_LINE = re.compile(r"^Values\s*:\s*(.*)$")             # "Values: -1532 870 12"


def open_loadcell():
    ser = serial.Serial(LOADCELL_PORT, LOADCELL_BAUDRATE, timeout=0.2)
    time.sleep(ARDUINO_BOOT_WAIT_S)  # wait for Arduino reset + initial tare
    ser.reset_input_buffer()
    return ser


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
    """Only reader of the Arduino serial port.

    Every value received is stored in RAM, together with its load cell number and the
    current phase, while recording is on. Nothing is written to disk here.
    """

    def __init__(self, ser):
        super().__init__(daemon=True)
        self.ser = ser
        self.error = None
        self.last_message = None  # last line that was not a value (e.g. "HX711 2 not found")
        self._stop_event = threading.Event()
        self._tare_done = threading.Event()
        self._lock = threading.Lock()
        self._recording = False
        self._phase = HOLD_PHASE
        self._samples = []        # list of (reception_time, load_cell, raw_value, phase)
        self._last_value_time = {}  # load cell -> reception time of its last value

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
                t = time.perf_counter()  # time at which the PC receives the value(s)
                with self._lock:
                    for cell, v in values:
                        if not 1 <= cell <= NUM_LOAD_CELLS:
                            continue
                        self._last_value_time[cell] = t
                        if self._recording:
                            self._samples.append((t, cell, v, self._phase))
        except Exception as e:  # serial error: reported to the main thread
            self.error = e

    def _check(self):
        if self.error is not None:
            raise RuntimeError(f"Load cell thread stopped: {self.error}")

    def wait_for_all_load_cells(self, timeout_s):
        """Waits until every load cell has sent a value since this call. Returns the list
        of the load cells that sent nothing (empty = all OK)."""
        t0 = time.perf_counter()
        while True:
            self._check()
            with self._lock:
                missing = [c for c in range(1, NUM_LOAD_CELLS + 1)
                           if self._last_value_time.get(c, -1.0) < t0]
            if not missing or time.perf_counter() - t0 > timeout_s:
                return missing
            time.sleep(0.05)

    def start_recording(self, phase):
        """Clear the buffer and start recording with the given phase."""
        with self._lock:
            self._samples = []
            self._phase = phase
            self._recording = True

    def set_phase(self, phase):
        with self._lock:
            self._phase = phase

    def stop_recording(self):
        """Stop recording. Returns a list of (time_s, load_cell, raw_value, phase), where
        time_s = 0 for the first value recorded (whatever its load cell)."""
        with self._lock:
            self._recording = False
            samples, self._samples = self._samples, []
        self._check()
        if not samples:
            return []
        t0 = samples[0][0]
        return [(t - t0, cell, v, phase) for t, cell, v, phase in samples]

    def tare(self):
        """Send the tare command and block until the Arduino confirms it."""
        self._check()
        self._tare_done.clear()
        self.ser.write(TARE_COMMAND)
        self.ser.flush()
        if not self._tare_done.wait(TARE_TIMEOUT_S):
            self._check()
            raise TimeoutError("Arduino did not confirm the tare")

    def close(self):
        self._stop_event.set()
        self.join(timeout=2.0)
        self.ser.close()


# ------------------------------ Camera thread ----------------------------
class CameraRecorder(threading.Thread):
    """Grabs frames continuously. Frames are only kept (raw, in RAM) while
    recording is on. Nothing is encoded or written to disk in this thread."""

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
        print("Camera mode: %dx%d @ %.1f fps" % (
            self.cap.get(cv2.CAP_PROP_FRAME_WIDTH),
            self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT),
            self.cap.get(cv2.CAP_PROP_FPS)))

        self._recording = threading.Event()
        self._stop_event = threading.Event()
        self._lock = threading.Lock()
        self._frames = []
        self._timestamps = []

    def run(self):
        while not self._stop_event.is_set():
            ok, frame = self.cap.read()
            if not ok:
                time.sleep(0.01)
                continue
            if self._recording.is_set():
                t = time.time()
                with self._lock:
                    self._frames.append(frame)
                    self._timestamps.append(t)

    def start_recording(self):
        with self._lock:
            self._frames = []
            self._timestamps = []
        self._recording.set()

    def stop_recording(self):
        """Stop recording and return (frames, timestamps)."""
        self._recording.clear()
        time.sleep(0.05)  # let the capture loop finish its current frame
        with self._lock:
            frames, stamps = self._frames, self._timestamps
            self._frames, self._timestamps = [], []
        return frames, stamps

    def close(self):
        self._stop_event.set()
        self.join(timeout=2.0)
        self.cap.release()


def write_video(path, frames, timestamps):
    """Encode the raw frames to a video file (call only when the motors are idle).
    The fps is computed from the real capture times so playback is real-time."""
    if not frames:
        print(f"  WARNING: no frame recorded, {os.path.basename(path)} not written")
        return
    if len(frames) > 1 and timestamps[-1] > timestamps[0]:
        fps = (len(frames) - 1) / (timestamps[-1] - timestamps[0])
    else:
        fps = CAMERA_FPS
    h, w = frames[0].shape[:2]
    writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*VIDEO_CODEC), fps, (w, h))
    if not writer.isOpened():
        print(f"  WARNING: could not open video writer for {path}")
        return
    for frame in frames:
        writer.write(frame)
    writer.release()
    print(f"  video saved: {os.path.basename(path)} ({len(frames)} frames, {fps:.1f} fps)")


# --------------------------------- CSV -----------------------------------
def append_to_csv(path, position_number, position, samples):
    new_file = not os.path.exists(path) or os.path.getsize(path) == 0
    with open(path, "a", newline="") as f:
        w = csv.writer(f)
        if new_file:
            w.writerow(CSV_COLUMNS)
        for time_s, cell, value, phase in samples:
            w.writerow([position_number, position[1] + 0.0, position[2] + 0.0, cell, value,
                        phase == HOLD_PHASE, phase, f"{time_s:.4f}"])


def print_summary(samples):
    """Number of values per load cell for one position."""
    duration = samples[-1][0] if samples else 0.0
    parts = []
    for cell in range(1, NUM_LOAD_CELLS + 1):
        n_all = sum(1 for _, c, _, _ in samples if c == cell)
        n_hold = sum(1 for _, c, _, ph in samples if c == cell and ph == HOLD_PHASE)
        parts.append(f"LC{cell} {n_all} ({n_hold} hold)")
    print(f"  values over {duration:.1f} s: " + ", ".join(parts))
    missing = [cell for cell in range(1, NUM_LOAD_CELLS + 1)
               if not any(c == cell for _, c, _, _ in samples)]
    if missing:
        print(f"  WARNING: no value from load cell(s) {missing} for this position")


# --------------------------------- Main ----------------------------------
def main():
    check_settings()
    positions = build_positions()

    motor_port, handler = open_motor_bus()
    try:
        origins = {}
        for m, fixed in ((1, ORIGIN1_POS_STEPS), (2, ORIGIN2_POS_STEPS)):
            enable_torque(handler, MOTOR_IDS[m])
            if fixed is None:
                origins[m] = read_position(handler, MOTOR_IDS[m])
                if origins[m] is None:
                    raise RuntimeError(f"Could not read the current position of motor {m} "
                                       f"(ID {MOTOR_IDS[m]})")
                print(f"Motor {m} (ID {MOTOR_IDS[m]}): current position used as origin: "
                      f"{origins[m]} steps")
            else:
                origins[m] = fixed
                print(f"Motor {m} (ID {MOTOR_IDS[m]}): fixed origin {origins[m]} steps")

        targets = [{m: origins[m] + deg_to_steps(pos[m]) for m in MOTORS} for pos in positions]
        for m in MOTORS:
            values = [t[m] for t in targets]
            if min(values) < -PROTOCOL_LIMIT_STEPS or max(values) > PROTOCOL_LIMIT_STEPS:
                raise ValueError(f"Motor {m}: positions {values} cannot be sent to the servo "
                                 f"(limit +/-{PROTOCOL_LIMIT_STEPS} steps).")
            if CHECK_POSITION_RANGE and (min(values) < POSITION_MIN_STEPS
                                         or max(values) > POSITION_MAX_STEPS):
                raise ValueError(
                    f"Motor {m}: positions {values} exceed the allowed range "
                    f"{POSITION_MIN_STEPS}-{POSITION_MAX_STEPS}. Change the positions, move "
                    "the origin, or set CHECK_POSITION_RANGE = False.")
        if not CHECK_POSITION_RANGE:
            print("WARNING: position range check is disabled.")

        order_txt = (f"motor {HOLDING_MOTOR} out first and back last"
                     if MOVE_MODE == "one_at_a_time" else "both motors together")
        print(f"{len(positions)} positions ({CONTROL_METHOD} method; {order_txt}), "
              "targets in deg from the origins:")
        for n, pos in enumerate(positions, start=1):
            print(f"  {n:3d}: motor 1 {pos[1] + 0.0:+7.1f}   motor 2 {pos[2] + 0.0:+7.1f}")
    except Exception:
        motor_port.closePort()
        raise

    # New output folder for this run (created only once the targets are valid)
    out_dir = os.path.join(BASE_OUTPUT_DIR, datetime.now().strftime("%Y-%m-%d_%H-%M-%S"))
    os.makedirs(out_dir, exist_ok=True)
    csv_path = os.path.join(out_dir, OUTPUT_CSV)
    print(f"Output folder: {out_dir}")

    loadcell = None
    camera = None
    try:
        loadcell = LoadCellReader(open_loadcell())
        loadcell.start()
        if ENABLE_CAMERA:
            camera = CameraRecorder()
            camera.start()
            time.sleep(CAMERA_WARMUP_S)
    except Exception:
        if camera:
            camera.close()
        if loadcell:
            loadcell.close()
        motor_port.closePort()
        raise

    all_motors_back = movement_steps(list(MOTORS), "back")
    try:
        print("Going to the origins and taring...")
        for _, motors in all_motors_back:
            move_motors(handler, {m: origins[m] for m in motors})
        loadcell.tare()
        missing = loadcell.wait_for_all_load_cells(LOADCELL_CHECK_S)
        if missing:
            msg = (f"no value from load cell(s) {missing} in {LOADCELL_CHECK_S:g} s "
                   f"(last message from the Arduino: {loadcell.last_message!r})")
            if REQUIRE_ALL_LOAD_CELLS:
                raise RuntimeError(msg + ". Check the wiring and NUM_LOAD_CELLS, or set "
                                   "REQUIRE_ALL_LOAD_CELLS = False.")
            print("WARNING: " + msg)
        else:
            print(f"All {NUM_LOAD_CELLS} load cells send values.")

        for n, (pos, target) in enumerate(zip(positions, targets), start=1):
            print(f"[Position {n}/{len(positions)}] motor 1 {pos[1] + 0.0:+.1f} deg, "
                  f"motor 2 {pos[2] + 0.0:+.1f} deg")
            moving = [m for m in MOTORS if target[m] != origins[m]]
            out_steps = movement_steps(moving, "out")
            back_steps = movement_steps(moving, "back")

            # Camera starts a bit before the motors move
            if camera:
                camera.start_recording()
                time.sleep(VIDEO_PRE_ROLL_S)

            # Record while going to the target (motor_stopped = False) ...
            loadcell.start_recording(out_steps[0][0] if out_steps else HOLD_PHASE)
            for phase, motors in out_steps:
                loadcell.set_phase(phase)
                move_motors(handler, {m: target[m] for m in motors})
            # ... then keep recording once both are at target (motor_stopped = True)
            loadcell.set_phase(HOLD_PHASE)
            time.sleep(MEASURE_DURATION_S)

            # Back to the origins: keep recording (motor_stopped = False) until both are back
            for phase, motors in back_steps:
                loadcell.set_phase(phase)
                move_motors(handler, {m: origins[m] for m in motors})
            # Both motors are back at the origin: stop both recordings (data stays in RAM)
            samples = loadcell.stop_recording()
            frames, stamps = camera.stop_recording() if camera else ([], [])
            print_summary(samples)

            # At the origin: everything slow (CSV, video encoding) happens now,
            # then we wait, then tare
            append_to_csv(csv_path, n, pos, samples)
            if camera:
                write_video(os.path.join(out_dir, VIDEO_NAME_FORMAT.format(n)), frames, stamps)
            del frames, stamps
            time.sleep(ORIGIN_WAIT_S)
            loadcell.tare()

        print(f"Done. Results saved in {out_dir}")

    except KeyboardInterrupt:
        print("Interrupted by user.")
    finally:
        for _, motors in all_motors_back:
            try:
                move_motors(handler, {m: origins[m] for m in motors})
            except Exception:
                pass
        if camera:
            camera.close()
        motor_port.closePort()
        loadcell.close()


if __name__ == "__main__":
    main()
