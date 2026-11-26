#!/usr/bin/env python
"""
Force test: a Feetech ST servo pushes on a load cell (HX711 via Arduino).

For each of NUM_POSITIONS positions (equally spaced by ANGLE_STEP_DEG):
    1. load cell recording starts (motor_stopped = False), motor goes to the
       position: values are recorded WHILE the motor moves
    2. the motor stops (motor_stopped = True): values keep being recorded for
       MEASURE_DURATION_S seconds
    3. the motor returns to the origin (motor_stopped = False): values are
       still recorded; recording stops as soon as the origin is reached
    4. at the origin: the RAM buffer is written to the CSV (nothing is recorded
       while waiting), then we wait ORIGIN_WAIT_S seconds
    5. a tare command ('T') is sent to the Arduino; we wait for "TARE_DONE"
    6. next position

A load cell thread is the only one reading the Arduino serial port. It stores
every value in RAM (with the motor_stopped flag) while recording is on.

CSV columns: position_number, angle_between_positions_deg, raw_value,
             motor_stopped, time_s
time_s = time (PC clock, when the value is received) since the first value
recorded for that position. The last value of a position is the one received
when the motor reaches the origin again.

Requirements:  pip install pyserial
               the NEW scservo_sdk folder (the one containing hls.py) next to
               this script or in its parent folder.
Motor: Feetech HLS servo (uses the `hls` class of scservo_sdk).
"""

import csv
import os
import sys
import threading
import time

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
MOTOR_PORT = "COM3"           # e.g. "COM67" (Windows), "/dev/ttyUSB0" (Linux)
LOADCELL_PORT = "COM4"        # Arduino port

# --- Test parameters ---
NUM_POSITIONS = 8             # X: number of positions
ANGLE_STEP_DEG = -45.0         # angle between two consecutive positions (deg)
MEASURE_DURATION_S = 15.0      # how long the load cell is read at each position
ORIGIN_WAIT_S = 3.0           # wait at origin before taring
OUTPUT_CSV = "force_test.csv"

# --- Motor settings ---
MOTOR_ID = 1
MOTOR_BAUDRATE = 1000000
MOTOR_SPEED = 10              # speed unit = 0.732 rpm  (60 -> ~43.9 rpm)
MOTOR_ACC = 10                # acceleration unit = 8.7 deg/s^2
MOTOR_TORQUE = 1000            # goal torque (HLS). Limits the force the motor can apply!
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
MOVE_TIMEOUT_S = 15.0         # safety timeout while waiting for a move to end

# --- Arduino / load cell settings ---
LOADCELL_BAUDRATE = 115200
ARDUINO_BOOT_WAIT_S = 3.0     # Arduino usually resets when the port is opened
TARE_COMMAND = b"T"
TARE_DONE_REPLY = "TARE_DONE"
TARE_TIMEOUT_S = 10.0
VALUE_PREFIX = "Value:"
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


def move_motor(handler, position):
    """Go to `position` (steps) and block until the motor has stopped.

    The motor is considered stopped when the servo reports "not moving", or when
    its position no longer changes (it may be blocked against the load cell
    before reaching the goal, which is normal in a force test).
    """
    res, err = handler.WritePosEx(MOTOR_ID, position, MOTOR_SPEED, MOTOR_ACC, MOTOR_TORQUE)
    if res != COMM_SUCCESS:
        raise RuntimeError(handler.getTxRxResult(res))
    if err != 0:
        raise RuntimeError(handler.getRxPacketError(err))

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

    try:
        loadcell = LoadCellReader(open_loadcell())
        loadcell.start()
    except Exception:
        motor_port.closePort()
        raise

    try:
        print("Going to origin and taring...")
        move_motor(handler, origin)
        loadcell.tare()

        for n, target in enumerate(targets, start=1):
            print(f"[Position {n}/{NUM_POSITIONS}] -> {n * ANGLE_STEP_DEG:.2f} deg from origin")
            # Record while moving (motor_stopped = False) ...
            loadcell.start_recording(motor_stopped=False)
            move_motor(handler, target)
            # ... then keep recording once the motor has stopped (motor_stopped = True)
            loadcell.set_motor_stopped(True)
            time.sleep(MEASURE_DURATION_S)

            # Return to the origin: keep recording (motor_stopped = False) until it is reached
            loadcell.set_motor_stopped(False)
            move_motor(handler, origin)
            samples = loadcell.stop_recording()  # nothing is recorded while waiting at origin

            n_moving = sum(1 for _, _, stopped in samples if not stopped)
            duration = samples[-1][0] if samples else 0.0
            print(f"  {len(samples)} samples read over {duration:.1f} s "
                  f"({n_moving} while moving, {len(samples) - n_moving} while stopped)")

            # At origin: write CSV (outside of any measurement), then wait, then tare
            append_to_csv(OUTPUT_CSV, n, ANGLE_STEP_DEG, samples)
            time.sleep(ORIGIN_WAIT_S)
            loadcell.tare()

        print(f"Done. Results saved in {OUTPUT_CSV}")

    except KeyboardInterrupt:
        print("Interrupted by user.")
    finally:
        try:
            move_motor(handler, origin)
        except Exception:
            pass
        motor_port.closePort()
        loadcell.close()


if __name__ == "__main__":
    main()