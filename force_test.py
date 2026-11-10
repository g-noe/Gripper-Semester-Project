#!/usr/bin/env python
"""
Force test: a Feetech ST servo pushes on a load cell (HX711 via Arduino).

For each of NUM_POSITIONS positions (equally spaced by ANGLE_STEP_DEG):
    1. motor goes to the position and stops
    2. load cell values are read for MEASURE_DURATION_S seconds (stored in RAM)
    3. motor returns to the origin
    4. at the origin: the RAM buffer is written to the CSV, then we wait
       ORIGIN_WAIT_S seconds
    5. a tare command ('T') is sent to the Arduino; we wait for "TARE_DONE"
    6. next position

Requirements:  pip install pyserial
               the NEW scservo_sdk folder (the one containing hls.py) next to
               this script or in its parent folder.
Motor: Feetech HLS servo (uses the `hls` class of scservo_sdk).
"""

import csv
import os
import sys
import time

import serial

# Make the folder containing scservo_sdk/ importable (script folder or its parent)
_HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (_HERE, os.path.dirname(_HERE)):
    if _p not in sys.path:
        sys.path.append(_p)

from scservo_sdk import PortHandler, COMM_SUCCESS
from scservo_sdk.hls import hls as HlsPacketHandler  # HLS servo protocol

# ============================ CONSTANTS TO EDIT ============================
# --- Ports (choose manually) ---
MOTOR_PORT = "COM3"          # e.g. "COM67" (Windows), "/dev/ttyUSB0" (Linux)
LOADCELL_PORT = "COM4"        # Arduino port

# --- Test parameters ---
NUM_POSITIONS = 5             # X: number of positions
ANGLE_STEP_DEG = 45.0         # angle between two consecutive positions (deg)
MEASURE_DURATION_S = 5.0      # how long the load cell is read at each position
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
ORIGIN_POS_STEPS = 0          # servo position (0-4095) used as origin
STEPS_PER_REV = 4096          # ST servos: 4096 steps = 360 deg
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


def tare_loadcell(ser):
    """Send tare command and block until the Arduino confirms it."""
    ser.reset_input_buffer()
    ser.write(TARE_COMMAND)
    ser.flush()
    t0 = time.time()
    while time.time() - t0 < TARE_TIMEOUT_S:
        line = ser.readline().decode(errors="ignore").strip()
        if line == TARE_DONE_REPLY:
            ser.reset_input_buffer()  # drop values sent around the tare
            return
    raise TimeoutError("Arduino did not confirm the tare")


def parse_value(line):
    if not line.startswith(VALUE_PREFIX):
        return None
    try:
        return int(line[len(VALUE_PREFIX):].strip())
    except ValueError:
        return None


def measure_loadcell(ser, duration_s):
    """Read values for `duration_s` seconds. Everything stays in RAM."""
    values = []
    ser.reset_input_buffer()  # discard stale values from before the window
    t0 = time.time()
    while time.time() - t0 < duration_s:
        v = parse_value(ser.readline().decode(errors="ignore").strip())
        if v is not None:
            values.append(v)
    return values


# --------------------------------- CSV -----------------------------------
def append_to_csv(path, position_number, angle_step_deg, values):
    new_file = not os.path.exists(path) or os.path.getsize(path) == 0
    with open(path, "a", newline="") as f:
        w = csv.writer(f)
        if new_file:
            w.writerow(["position_number", "angle_between_positions_deg", "raw_value"])
        for v in values:
            w.writerow([position_number, angle_step_deg, v])


# --------------------------------- Main ----------------------------------
def main():
    step = deg_to_steps(ANGLE_STEP_DEG)
    targets = [ORIGIN_POS_STEPS + i * step for i in range(1, NUM_POSITIONS + 1)]
    if min(targets) < 0 or max(targets) > STEPS_PER_REV - 1:
        raise ValueError(
            f"Positions {targets} exceed the servo range 0-{STEPS_PER_REV - 1}. "
            "Reduce NUM_POSITIONS / ANGLE_STEP_DEG or change ORIGIN_POS_STEPS."
        )

    motor_port, handler = open_motor()
    loadcell = open_loadcell()

    try:
        print("Going to origin and taring...")
        move_motor(handler, ORIGIN_POS_STEPS)
        tare_loadcell(loadcell)

        for n, target in enumerate(targets, start=1):
            print(f"[Position {n}/{NUM_POSITIONS}] -> {n * ANGLE_STEP_DEG:.2f} deg from origin")
            move_motor(handler, target)

            values = measure_loadcell(loadcell, MEASURE_DURATION_S)
            print(f"  {len(values)} samples read")

            move_motor(handler, ORIGIN_POS_STEPS)

            # At origin: write CSV (outside of any measurement), then wait, then tare
            append_to_csv(OUTPUT_CSV, n, ANGLE_STEP_DEG, values)
            time.sleep(ORIGIN_WAIT_S)
            tare_loadcell(loadcell)

        print(f"Done. Results saved in {OUTPUT_CSV}")

    except KeyboardInterrupt:
        print("Interrupted by user.")
    finally:
        try:
            move_motor(handler, ORIGIN_POS_STEPS)
        except Exception:
            pass
        motor_port.closePort()
        loadcell.close()


if __name__ == "__main__":
    main()