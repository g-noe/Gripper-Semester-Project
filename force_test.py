#!/usr/bin/env python
"""
Force test: a Feetech HLS servo pushes on a load cell (HX711 via Arduino),
while a USB camera films each movement.

For each of NUM_POSITIONS positions (equally spaced by ANGLE_STEP_DEG):
    1. camera starts recording (frames kept raw in RAM); a short pre-roll passes
    2. load cell recording starts (motor_stopped = False) and the motor goes to
       the position: values are recorded WHILE the motor moves
    3. the motor stops (motor_stopped = True): values keep being recorded for
       MEASURE_DURATION_S seconds
    4. the motor returns to the origin (motor_stopped = False): values and video
       are still recorded; both stop as soon as the origin is reached.
       The return starts with a "boost": RETURN_BOOST_DURATION_S at
       RETURN_BOOST_SPEED / RETURN_BOOST_ACC, then the rest of the return at
       MOTOR_SPEED / MOTOR_ACC. To disable the boost, give it the same speed and
       acceleration as MOTOR_SPEED / MOTOR_ACC.
    5. at the origin (nothing is moving, nothing is recorded): the CSV is
       written, the video is encoded to video_<position_number>.mp4, then we
       wait ORIGIN_WAIT_S seconds
    6. a tare command ('T') is sent to the Arduino; we wait for "TARE_DONE"
    7. next position

Everything goes into a new folder named after the date and time of the run:
    <BASE_OUTPUT_DIR>/YYYY-MM-DD_HH-MM-SS/force_test.csv
    <BASE_OUTPUT_DIR>/YYYY-MM-DD_HH-MM-SS/video_1.mp4, video_2.mp4, ...

Threads (the main thread only drives the motor and the sequence):
  * LoadCellReader : the only reader of the Arduino serial port. Stores every
                     value in RAM with its reception time and the motor_stopped
                     flag while recording is on.
  * CameraRecorder : grabs frames continuously, keeps them raw in RAM while
                     recording is on. No encoding or disk access in this thread.

CSV columns: position_number, angle_between_positions_deg, raw_value,
             motor_stopped, time_s
time_s = time (PC clock, when the value is received) since the first value
recorded for that position. The last value of a position is the one received
when the motor reaches the origin again.

Requirements:  pip install pyserial opencv-python
               the NEW scservo_sdk folder (the one containing hls.py) next to
               this script or in its parent folder.
Motor: Feetech HLS servo (uses the `hls` class of scservo_sdk).
"""

import csv
import os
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
MOTOR_PORT = "COM3"          # e.g. "COM67" (Windows), "/dev/ttyUSB0" (Linux)
LOADCELL_PORT = "COM4"        # Arduino port

# --- Test parameters ---
NUM_POSITIONS = 1             # X: number of positions
ANGLE_STEP_DEG = -400.0         # angle between two consecutive positions (deg)
MEASURE_DURATION_S = 1.0      # how long the load cell is read at each position
ORIGIN_WAIT_S = 10.0           # wait at origin before taring

# --- Output ---
BASE_OUTPUT_DIR = "."         # a sub-folder named YYYY-MM-DD_HH-MM-SS is created in it
OUTPUT_CSV = "force_test.csv"
VIDEO_NAME_FORMAT = "video_{}.mp4"   # {} = position number

# --- Motor settings ---
MOTOR_ID = 1
MOTOR_BAUDRATE = 1000000
MOTOR_SPEED = 20              # speed unit = 0.732 rpm  (60 -> ~43.9 rpm)
MOTOR_ACC = 20                # acceleration unit = 8.7 deg/s^2
MOTOR_TORQUE = 1000            # goal torque (HLS). Limits the force the motor can apply!
# Return "boost": when the motor leaves the target to go back to the origin, it first moves
# at RETURN_BOOST_SPEED / RETURN_BOOST_ACC for RETURN_BOOST_DURATION_S, then at MOTOR_SPEED /
# MOTOR_ACC for the rest of the return. Same values as MOTOR_SPEED / MOTOR_ACC = disabled.
RETURN_BOOST_SPEED = 20       # speed unit = 0.732 rpm
RETURN_BOOST_ACC = 20         # acceleration unit = 8.7 deg/s^2
RETURN_BOOST_DURATION_S = 1.0 # how long the boost lasts (s)
STALL_WINDOW_S = 0.3          # motor considered stopped if position changes < STALL_TOL
STALL_TOL_STEPS = 2           #   over this window (e.g. blocked against the load cell)
ORIGIN_POS_STEPS = None       # None = use the motor's CURRENT position at launch as origin
                              # or a fixed value in steps (see read_motor_position.py)
STEPS_PER_REV = 4096          # 4096 steps = 360 deg
CHECK_POSITION_RANGE = False   # True: stop if a target is outside POSITION_MIN/MAX_STEPS
                              # False: no check, the motor may be sent past 0-4095
POSITION_MIN_STEPS = 0        # allowed position range (only used if the check is on)
POSITION_MAX_STEPS = 4095
PROTOCOL_LIMIT_STEPS = 32767  # the servo command is 15 bits + sign: always enforced
MOVE_TIMEOUT_S = 30.0         # safety timeout while waiting for a move to end

# --- Arduino / load cell settings ---
LOADCELL_BAUDRATE = 115200
ARDUINO_BOOT_WAIT_S = 3.0     # Arduino usually resets when the port is opened
TARE_COMMAND = b"T"
TARE_DONE_REPLY = "TARE_DONE"
TARE_TIMEOUT_S = 10.0
VALUE_PREFIX = "Value:"
# --- Camera settings ---
ENABLE_CAMERA = True          # False = run the test without camera
CAMERA_INDEX = 1              # index of the ELP camera (may change with the USB hub)
CAMERA_BACKEND = cv2.CAP_DSHOW if sys.platform.startswith("win") else cv2.CAP_ANY
CAMERA_WIDTH = 640            # NOTE: raw frames are kept in RAM, see memory note below
CAMERA_HEIGHT = 480
CAMERA_FPS = 30
CAMERA_WARMUP_S = 2.0         # let auto-exposure settle after opening the camera
VIDEO_PRE_ROLL_S = 1.0        # recording starts this long before the motor moves
VIDEO_CODEC = "mp4v"
# Memory note: one frame = WIDTH * HEIGHT * 3 bytes (640x480 -> 0.9 MB,
# 1280x720 -> 2.8 MB, 1600x1200 -> 5.8 MB). One video holds
# (pre-roll + 2 moves + measurement) * FPS frames, freed after each position.
# ===========================================================================


def deg_to_steps(deg):
    return int(round(deg * STEPS_PER_REV / 360.0))


# ----------------------------- Motor helpers -----------------------------
def open_motor():
    port = PortHandler(MOTOR_PORT)
    handler = HlsPacketHandler(port)
    if not port.openPort():
        raise RuntimeError(f"Failed to open motor port {MOTOR_PORT}")
    if not port.setBaudRate(MOTOR_BAUDRATE):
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


def send_goal(handler, position, speed, acc):
    """Send the goal position (steps) with the given speed and acceleration."""
    res, err = handler.WritePosEx(MOTOR_ID, position, speed, acc, MOTOR_TORQUE)
    if res != COMM_SUCCESS:
        raise RuntimeError(handler.getTxRxResult(res))
    if err != 0:
        raise RuntimeError(handler.getRxPacketError(err))


def move_motor(handler, position):
    """Go to `position` (steps) and block until the motor has stopped.

    The motor is considered stopped when the servo reports "not moving", or when
    its position no longer changes (it may be blocked against the load cell
    before reaching the goal, which is normal in a force test).
    """
    send_goal(handler, position, MOTOR_SPEED, MOTOR_ACC)

    time.sleep(0.15)  # let the motor start moving before polling its status
    t0 = time.time()
    ref_pos = read_position(handler)
    ref_time = time.time()
    while True:
        moving, res, err = handler.ReadMoving(MOTOR_ID)
        if res == COMM_SUCCESS and moving == 0:
            return
        # stall / blocked detection
        pos = read_position(handler)
        now = time.time()
        if pos is not None and ref_pos is not None:
            if abs(pos - ref_pos) > STALL_TOL_STEPS:
                ref_pos, ref_time = pos, now
            elif now - ref_time >= STALL_WINDOW_S:
                return
        if now - t0 > MOVE_TIMEOUT_S:
            raise TimeoutError(f"Motor did not stop at position {position} in time")
        time.sleep(0.02)


def return_to_origin(handler, origin):
    """Go back to the origin: first RETURN_BOOST_DURATION_S at RETURN_BOOST_SPEED /
    RETURN_BOOST_ACC (skipped if they equal MOTOR_SPEED / MOTOR_ACC), then the rest of
    the way at MOTOR_SPEED / MOTOR_ACC. Blocks until the motor has stopped."""
    boost = (RETURN_BOOST_SPEED != MOTOR_SPEED or RETURN_BOOST_ACC != MOTOR_ACC)
    if boost and RETURN_BOOST_DURATION_S > 0:
        send_goal(handler, origin, RETURN_BOOST_SPEED, RETURN_BOOST_ACC)
        t0 = time.time()
        time.sleep(min(0.15, RETURN_BOOST_DURATION_S))  # let the motor start moving
        while time.time() - t0 < RETURN_BOOST_DURATION_S:
            moving, res, err = handler.ReadMoving(MOTOR_ID)
            if res == COMM_SUCCESS and moving == 0:
                break  # origin already reached during the boost
            time.sleep(0.02)
    # classic speed / acceleration for the rest of the return
    move_motor(handler, origin)


# --------------------------- Load cell helpers ---------------------------
def open_loadcell():
    ser = serial.Serial(LOADCELL_PORT, LOADCELL_BAUDRATE, timeout=0.2)
    time.sleep(ARDUINO_BOOT_WAIT_S)  # wait for Arduino reset + initial tare
    ser.reset_input_buffer()
    return ser


def parse_value(line):
    if not line.startswith(VALUE_PREFIX):
        return None
    try:
        return int(line[len(VALUE_PREFIX):].strip())
    except ValueError:
        return None


class LoadCellReader(threading.Thread):
    """Only reader of the Arduino serial port.

    Every value received is stored in RAM, together with the `motor_stopped`
    flag, while recording is on. Nothing is written to disk here.
    """

    def __init__(self, ser):
        super().__init__(daemon=True)
        self.ser = ser
        self.error = None
        self._stop_event = threading.Event()
        self._tare_done = threading.Event()
        self._lock = threading.Lock()
        self._recording = False
        self._motor_stopped = True
        self._samples = []  # list of (reception_time, raw_value, motor_stopped)

    def run(self):
        try:
            while not self._stop_event.is_set():
                line = self.ser.readline().decode(errors="ignore").strip()
                if not line:
                    continue
                if line == TARE_DONE_REPLY:
                    self._tare_done.set()
                    continue
                v = parse_value(line)
                if v is not None:
                    t = time.perf_counter()  # time at which the PC receives the value
                    with self._lock:
                        if self._recording:
                            self._samples.append((t, v, self._motor_stopped))
        except Exception as e:  # serial error: reported to the main thread
            self.error = e

    def _check(self):
        if self.error is not None:
            raise RuntimeError(f"Load cell thread stopped: {self.error}")

    def start_recording(self, motor_stopped=False):
        """Clear the buffer and start recording with the given flag value."""
        with self._lock:
            self._samples = []
            self._motor_stopped = motor_stopped
            self._recording = True

    def set_motor_stopped(self, stopped):
        with self._lock:
            self._motor_stopped = stopped

    def stop_recording(self):
        """Stop recording. Returns a list of (time_s, raw_value, motor_stopped),
        where time_s = 0 for the first value recorded."""
        with self._lock:
            self._recording = False
            samples, self._samples = self._samples, []
        self._check()
        if not samples:
            return []
        t0 = samples[0][0]
        return [(t - t0, v, stopped) for t, v, stopped in samples]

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
    """Encode the raw frames to a video file (call only when the motor is idle).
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
def append_to_csv(path, position_number, angle_step_deg, samples):
    new_file = not os.path.exists(path) or os.path.getsize(path) == 0
    with open(path, "a", newline="") as f:
        w = csv.writer(f)
        if new_file:
            w.writerow(["position_number", "angle_between_positions_deg",
                        "raw_value", "motor_stopped", "time_s"])
        for time_s, value, motor_stopped in samples:
            w.writerow([position_number, angle_step_deg, value, motor_stopped,
                        f"{time_s:.4f}"])


# --------------------------------- Main ----------------------------------
def main():
    step = deg_to_steps(ANGLE_STEP_DEG)

    motor_port, handler = open_motor()
    origin = ORIGIN_POS_STEPS
    try:
        enable_torque(handler)
        if origin is None:
            origin = read_position(handler)
            if origin is None:
                raise RuntimeError("Could not read the motor's current position")
            print(f"Using the current motor position as origin: {origin} steps")
        else:
            print(f"Using the fixed origin: {origin} steps")

        targets = [origin + i * step for i in range(1, NUM_POSITIONS + 1)]
        if min(targets) < -PROTOCOL_LIMIT_STEPS or max(targets) > PROTOCOL_LIMIT_STEPS:
            raise ValueError(
                f"Positions {targets} cannot be sent to the servo "
                f"(limit +/-{PROTOCOL_LIMIT_STEPS} steps)."
            )
        if CHECK_POSITION_RANGE:
            if min(targets) < POSITION_MIN_STEPS or max(targets) > POSITION_MAX_STEPS:
                raise ValueError(
                    f"Positions {targets} exceed the allowed range "
                    f"{POSITION_MIN_STEPS}-{POSITION_MAX_STEPS}. Reduce NUM_POSITIONS / "
                    "ANGLE_STEP_DEG, move the origin, or set CHECK_POSITION_RANGE = False."
                )
        else:
            print("WARNING: position range check is disabled.")
        print(f"Target positions (steps): {targets}")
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

    try:
        print("Going to origin and taring...")
        move_motor(handler, origin)
        loadcell.tare()

        for n, target in enumerate(targets, start=1):
            print(f"[Position {n}/{NUM_POSITIONS}] -> {n * ANGLE_STEP_DEG:.2f} deg from origin")
            # Camera starts a bit before the motor moves
            if camera:
                camera.start_recording()
                time.sleep(VIDEO_PRE_ROLL_S)

            # Record while moving (motor_stopped = False) ...
            loadcell.start_recording(motor_stopped=False)
            move_motor(handler, target)
            # ... then keep recording once the motor has stopped (motor_stopped = True)
            loadcell.set_motor_stopped(True)
            time.sleep(MEASURE_DURATION_S)

            # Return to the origin (with the boost at the start): keep recording
            # (motor_stopped = False) until it is reached
            loadcell.set_motor_stopped(False)
            return_to_origin(handler, origin)
            # Motor is back at the origin: stop both recordings (data stays in RAM)
            samples = loadcell.stop_recording()
            frames, stamps = camera.stop_recording() if camera else ([], [])

            n_moving = sum(1 for _, _, stopped in samples if not stopped)
            duration = samples[-1][0] if samples else 0.0
            print(f"  {len(samples)} samples read over {duration:.1f} s "
                  f"({n_moving} while moving, {len(samples) - n_moving} while stopped)")

            # At origin: everything slow (CSV, video encoding) happens now,
            # then we wait, then tare
            append_to_csv(csv_path, n, ANGLE_STEP_DEG, samples)
            if camera:
                write_video(os.path.join(out_dir, VIDEO_NAME_FORMAT.format(n)), frames, stamps)
            del frames, stamps
            time.sleep(ORIGIN_WAIT_S)
            loadcell.tare()

        print(f"Done. Results saved in {out_dir}")

    except KeyboardInterrupt:
        print("Interrupted by user.")
    finally:
        try:
            move_motor(handler, origin)
        except Exception:
            pass
        if camera:
            camera.close()
        motor_port.closePort()
        loadcell.close()


if __name__ == "__main__":
    main()