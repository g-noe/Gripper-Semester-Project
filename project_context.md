# Project context: servo + load cell force test, camera, and video angle analysis

> This file summarizes the previous conversations with Claude. Give it to a new conversation (Claude Code or chat) together with the scripts, so that Claude understands the project, the code and the open design questions. Where something is marked **(unverified)**, it comes from memory or from the SDK code and was not confirmed on the real hardware.

---

## 1. Goal

A Python script runs a mechanical test on a **flexible joint** (3D-printed: a fixed black base, a flexible lattice in the middle, a rigid black piece on top):

- A servo motor turns by equal angle steps and pulls a **red string** attached to the tip of the rigid top piece, which bends the joint. A load cell measures the force.
- For each of **X positions** (equally spaced by a constant motor angle), the force is measured by the load cell.
- After each position the motor returns to an origin position, waits, the load cell is **tared** (zeroed) while the motor is not moving, and then the next position starts.
- Load cell values and a video of each movement are saved, with the position number so that they can be matched later.
- A **post-processing script** (`video_angle_sync.py`, section 10) measures the joint angle in every video frame and merges it with the force data.

Design principle from the user: **nothing slow (CSV writing, video encoding) may happen while the motor moves or while the load cell is measured.** Data is kept in RAM during the movement and written when the motor is back at the origin.

The user wants all important values as **constants at the top of each script**, easy to change later.

## 2. Hardware

| Part | Details |
|---|---|
| Motor | **Feetech HLS servo** (not the SMS/ST series). Controlled through the `hls` class of the `scservo_sdk` Python library (new version containing `hls.py`). Connected to the PC by USB (serial adapter). `MOTOR_ID = 1`, baudrate 1,000,000. |
| Load cell | HX711 amplifier on an **Arduino-type MCU** (`HX711.h` library, `DOUT = pin 41`, `SCK = pin 40`). Connected to the PC by USB serial, 115200 baud. |
| Camera | **ELP USB8MP02G-L75**: UVC camera (IMX179 sensor, 8 MP, 75° lens), USB 2.0. Controlled directly from Python with OpenCV. Listings quote 3264x2448 @ 15 fps, 1600x1200 @ 20 fps (**unverified**). Currently used at 640x480. |
| Scene | Camera looks at the joint from the front. Behind the joint: a **black/white checkerboard** (lower part of the image: a brown board). The joint is black, the lattice looks whitish, the string is red and runs down from the tip of the top piece. |
| PC | Windows (ports like `COM3`, `COM4`). Motor, load cell and camera may share one USB port through a hub (powered hub recommended). |

## 3. Files

Repository: git repo `Gripper-Semester-Project` (branch `main`). Layout:

| File / folder | Purpose |
|---|---|
| `ReadLoadCell/ReadLoadCell.ino` | Arduino sketch: streams `Value: <raw>` continuously, supports a tare command. |
| `Other/force_test_old.py` | Main test script **without camera**. |
| `force_test.py` | Same **plus camera** (one video per position, output folder named with date and time). |
| `read_motor_position.py` | Helper: prints the current motor position live (optionally releases torque so the shaft can be turned by hand). Used to choose the origin. **Not in the repository** (kept elsewhere or lost). |
| `Other/camera_test.py` | Helper: takes one picture per run to test camera settings (resolution, fps, exposure...). Saves to `camera_tests/` relative to where it is run. |
| `video_angle_sync.py` | **Post-processing**: joint angle per video frame + synchronization with the force CSV. See section 10. |
| `scservo_sdk/` | Feetech Python SDK (vendor code, includes `hls.py`). Only the `hls` class and `PortHandler` are used. |
| `joint_tests/` | Real runs (git-ignored): `2026-11-18_12-13-49/`, `2026-11-18_13-54-01/` (raw: CSV + 3 videos each), `temp/` (a run with all `video_angle_sync.py` outputs). |

Ignored by git (`.gitignore`): `__pycache__/`, `.vscode/`, `camera_tests/`, `joint_tests/`.

## 4. Important findings along the way (history)

1. **First motor problems:** the first motor code (SMS_STS examples) did not work: the motor did not move until moved by hand, did not stop, had direction-dependent speed. Cause: the motor is an **HLS**, whose `WritePosEx` takes an extra **goal torque** argument; without it the torque was 0. After switching to the HLS library and examples (`hls/write.py` works), the script was rewritten for HLS.
2. **HLS calls used:** `handler.WritePosEx(MOTOR_ID, position, speed, acc, torque)`. Reads: `ReadPos(id)` (position), `ReadMoving(id)` (0 when not moving). Torque enable register: `HLS_TORQUE_ENABLE` (address 40), written with `write1ByteTxRx`.
3. **Units (from the HLS examples):** speed unit = 0.732 rpm (60 -> about 44 rpm); acceleration unit = 8.7 deg/s²; 4096 steps = 360 degrees.
4. **Torque unit:** the SDK only passes the number through (example uses 500, the user uses 1000). On Feetech HLS it is, as far as remembered, a fraction of the maximum torque in steps of 0.1% (1000 = 100%), **not** N or N·m **(unverified)**. If the load exceeds the torque limit, the motor stops short of its goal and holds, so the measured force plateaus.
5. **Position encoding in the SDK:** 15 bits plus a sign in bit 15, so targets must be within **±32767 steps**. Absolute encoder: "0" is a fixed physical angle. Going past 0-4095 may be limited by the servo's EEPROM settings **(unverified)**.
6. **Origin:** the scripts can use the **current motor position at launch** as origin (`ORIGIN_POS_STEPS = None`). `read_motor_position.py` helps to find a fixed value.
7. **Architecture decision:** keep all the logic in Python (not on the MCU): half-duplex 1 Mbaud servo bus handled by the USB adapter, one PC clock for camera/load cell/motor, simpler code.
8. **Camera:** UVC, `cv2.VideoCapture`, MJPEG requested explicitly. Raw frames kept in RAM (640x480 = 0.9 MB/frame, 1280x720 = 2.8 MB, 1600x1200 = 5.8 MB).
9. **Testing status:** `force_test.py` has been run on the real hardware by the user and produces CSV + videos (example run: 3 positions, `ANGLE_STEP_DEG = -60`, `MEASURE_DURATION_S = 15`). `video_angle_sync.py` has been run by the user on real runs and works (after lowering `ECC_MIN_CORRELATION`, see 10.7). Claude never ran any code on the real hardware. The example runs are in `joint_tests/` (see section 3).

## 5. Arduino sketch and serial protocol

Pins: `LOADCELL_DOUT_PIN = 41`, `LOADCELL_SCK_PIN = 40`. Baudrate 115200.

- At boot: prints `Taring... keep the load cell unloaded.`, tares, prints `Ready.` (Python waits `ARDUINO_BOOT_WAIT_S = 3` s because the Arduino resets when the port is opened.)
- Main loop: handles commands, then if the HX711 is ready (timeout 1 s) reads `scale.get_value(5)` (average of 5 readings, tare subtracted) and prints **`Value: <integer>`**; otherwise prints `HX711 not found. Check wiring.`; then `delay(100)`. In the real data, values arrive every **~0.222 s (~4.5 values/s)**.
- **Command `T`**: `scale.tare()` then prints **`TARE_DONE`**.

The "raw value" in the CSV is that `get_value(5)` result (tared, not converted to physical units). With the current setup the values are **negative** when the string pulls.

## 6. How `force_test.py` / `force_test_old.py` work

The two scripts are identical except for the camera parts (6.6).

### 6.1 Constants (top of the file)

- Ports: `MOTOR_PORT`, `LOADCELL_PORT`.
- Test: `NUM_POSITIONS`, `ANGLE_STEP_DEG`, `MEASURE_DURATION_S`, `ORIGIN_WAIT_S`.
- Output: `OUTPUT_CSV`.
- Motor: `MOTOR_ID`, `MOTOR_BAUDRATE`, `MOTOR_SPEED` (currently 10), `MOTOR_ACC` (10), `MOTOR_TORQUE` (1000), stop detection (`STALL_WINDOW_S`, `STALL_TOL_STEPS`), `MOVE_TIMEOUT_S`.
- Origin and range: `ORIGIN_POS_STEPS`, `STEPS_PER_REV = 4096`, `CHECK_POSITION_RANGE`, `POSITION_MIN_STEPS`, `POSITION_MAX_STEPS`, `PROTOCOL_LIMIT_STEPS = 32767` (always enforced).
- Load cell: baudrate, boot wait, `TARE_COMMAND = b"T"`, `TARE_DONE_REPLY`, `TARE_TIMEOUT_S`, `VALUE_PREFIX = "Value:"`.

### 6.2 Motor functions

- `open_motor()`, `enable_torque()`, `read_position()`.
- `move_motor(handler, position)`: sends `WritePosEx`, waits 0.15 s, then polls until stopped (**blocking**). Stopped = `ReadMoving` returns 0 **or** position changes by less than `STALL_TOL_STEPS` over `STALL_WINDOW_S` (the motor may be blocked by the load before its goal). `TimeoutError` after `MOVE_TIMEOUT_S`.
- `deg_to_steps()`: `round(deg * 4096 / 360)`.

### 6.3 Start-up in `main()`

1. Compute the step size, open the motor, enable torque.
2. Origin = fixed value or current position. Targets = `origin + i * step`, i = 1..NUM_POSITIONS (origin not measured; positions numbered 1..X).
3. Check targets (±32767 always; `POSITION_MIN/MAX` if `CHECK_POSITION_RANGE`). Any error stops before anything moves.
4. Create the output folder, open the Arduino, start the load cell thread, open the camera, start the camera thread, wait `CAMERA_WARMUP_S`.
5. Move to the origin and tare once.

### 6.4 Sequence for each position n (main thread)

```
[camera] camera.start_recording(); sleep(VIDEO_PRE_ROLL_S)      # 1.0 s pre-roll

loadcell.start_recording(motor_stopped=False)
move_motor(target)                      # values recorded with flag False
loadcell.set_motor_stopped(True)
sleep(MEASURE_DURATION_S)               # values recorded with flag True

loadcell.set_motor_stopped(False)       # <- the True->False transition used for video sync
move_motor(origin)                      # return; values recorded with flag False
samples = loadcell.stop_recording()     # stops as soon as the origin is reached
[camera] frames, stamps = camera.stop_recording()

# at the origin, nothing moving, nothing recorded:
append_to_csv(...)
[camera] write_video(...)               # video_n.mp4
sleep(ORIGIN_WAIT_S)
loadcell.tare()
```

A `finally` block sends the motor back to the origin and closes everything. `Ctrl+C` is handled.

### 6.5 Load cell thread: `LoadCellReader`

- The **only** reader of the Arduino serial port (daemon thread).
- Each `Value: <n>` line: takes `t = time.perf_counter()` immediately (**PC reception time**) and, if recording, appends `(t, n, motor_stopped)`. `TARE_DONE` sets an event.
- Methods: `start_recording()`, `set_motor_stopped()`, `stop_recording()` (returns `(time_s, raw_value, motor_stopped)` with `time_s` relative to the first value of that position), `tare()`, `close()`.
- Serial errors are stored and raised in the main thread at the next `tare()` / `stop_recording()`.
- The flag is the motor state **when the PC received the value**; the Arduino adds ~0.1-0.3 s latency; the "stopped" flag can lag the real stop by ~0.3 s.

### 6.6 Camera parts (only in `force_test.py`)

**Constants:** `ENABLE_CAMERA`, `CAMERA_INDEX` (currently 1), `CAMERA_BACKEND` (DirectShow on Windows), `CAMERA_WIDTH/HEIGHT/FPS` (640x480 @ 30), `CAMERA_WARMUP_S`, `VIDEO_PRE_ROLL_S = 1.0`, `VIDEO_CODEC = "mp4v"`, `BASE_OUTPUT_DIR`, `VIDEO_NAME_FORMAT = "video_{}.mp4"`.

**Output folder:** `<BASE_OUTPUT_DIR>/YYYY-MM-DD_HH-MM-SS/` containing `force_test.csv` and `video_1.mp4`, `video_2.mp4`... (number = position number).

**`CameraRecorder` thread:** loops on `cap.read()` all the time; while recording, keeps raw frames + `time.time()` in RAM. No encoding/disk access in the thread. `write_video()` runs at the origin and computes the real fps from the capture timestamps, so **video time ≈ real time**.

**Synchronization:** the load cell uses `perf_counter`, the camera `time.time()`; no shared timestamp is saved. Force `time_s = 0` is about `VIDEO_PRE_ROLL_S` + ~0.1 s into the video. `video_angle_sync.py` does the precise synchronization afterwards (section 10).

### 6.7 CSV format (`force_test.csv`)

```
position_number,angle_between_positions_deg,raw_value,motor_stopped,time_s
1,-60.0,59,False,0.0000
1,-60.0,-528,False,0.2222
...
1,-60.0,-90107,True,1.7756
```

- `position_number`: 1..NUM_POSITIONS.
- `angle_between_positions_deg`: the step angle (constant), **not** cumulative.
- `raw_value`: tared HX711 value.
- `motor_stopped`: `True`/`False` (see 6.5). The rows go: False (outbound move), True (hold), False (return).
- `time_s`: seconds since the first value of that position (PC reception time).

Observed in real data: during the hold the force **relaxes** noticeably (e.g. -90107 -> -69904 over 15 s at position 1), i.e. visco-elastic relaxation of the joint/string.

### 6.8 Helper scripts

- `read_motor_position.py`: prints position in steps and degrees; `RELEASE_TORQUE = True` switches torque off (turn by hand), back on at Ctrl+C.
- `camera_test.py`: opens the camera with the same settings, saves one image per run in `camera_tests/`, prints requested vs actual resolution/fps and optional manual settings (exposure, gain, focus...).

## 7. Known caveats of the acquisition scripts

- Sampling rate is low (~4.5 values/s) because of `get_value(5)` + `delay(100)`.
- No timestamps exchanged with the Arduino (by choice).
- Going past 0-4095 may be refused or clamped by the servo's stored limits.
- Torque unit and exact HLS behavior against a load are unverified.
- A crash or Ctrl+C in the middle of a position loses that position's data (earlier positions are saved).
- **`force_test_old.py` appends to one shared CSV:** unlike `force_test.py`, it has no per-run folder and writes `OUTPUT_CSV` in the current working directory in append mode. Running it twice mixes both runs in the same file with repeated position numbers. Its constants also differ from `force_test.py` (`NUM_POSITIONS = 8`, `ANGLE_STEP_DEG = -45`).
- **Outdated docstrings:** the module docstring of `force_test.py` says the servo "pushes on a load cell", and `force_test_old.py` says "Feetech ST servo pushes on a load cell". The real setup pulls a string on a flexible joint, and both use the HLS class. Comment-only issue.

## 8. Next step being considered: 2 motors and 3 load cells (discussion only, no code yet)

The user will later build a setup with **2 motors daisy-chained** and **3 load cells on the same MCU**.

**User's idea:** motors: same logic, only the ID changes. Load cells: the Arduino reads all of them and sends values tagged with the load cell number; Python stores them per load cell; possibly one array and one CSV per load cell.

**Claude's feedback:**
- Arduino: remove `get_value(5)` averaging and `delay(100)`, poll each HX711 with `is_ready()` without blocking, send each value as soon as available (HX711 ≈ 10 readings/s, 80 with the rate pin high). Each HX711 needs its own data pin.
- Message format: preferably **one line per reading with the load cell number** (e.g. `V,2,-1532`), so channels are independent. Alternative: one line per cycle with all values.
- Tare: one `T` for all (wait ~3x longer, check `TARE_TIMEOUT_S`); per-sensor `T1`, `T2`... easy to add.
- Python: `LoadCellReader` parses the ID; output one CSV per load cell, or one long CSV with a `load_cell` column. **One common time zero** for all channels and the video. Number of load cells / motors as constants, with loops.
- Two motors: unique IDs (`change_id` example), enough power supply; SDK has **sync write / sync read**. Main design question: what is a "position" with two motors. `motor_stopped` = both stopped, or one column per motor. Each motor needs its own origin; range checks for both.

**Open questions (not answered yet):** (1) motors simultaneous or sequential? (2) what defines one position number? (3) load cells sampled at the same instant, or same period enough? (4) one CSV per load cell or one long file? (5) what does each load cell measure?

## 9. Notes for the assistant reading this

- The user writes in English (once in French). Answer in the language of the user's message.
- The user wants constants at the top of the scripts, easy to change, and concrete explanations.
- When the user says "don't code", only discuss. When the user says "don't test, code once", write the code without running it (the user tests it on the real data/hardware).
- Keep the acquisition principles: no slow operation during motion or measurement; data buffered in RAM and written at the origin; tare only at the origin, confirmed by the Arduino before the next movement.
- Keep `force_test_old.py` (no camera) and `force_test.py` (camera) consistent, and keep the CSV columns of 6.7 unless the user asks to change them.
- `video_angle_sync.py` relies on the output names and timing of `force_test.py` (`video_{n}.mp4`, `force_test.csv`, `VIDEO_PRE_ROLL_S = 1.0`, the True->False transition). If those change, update `video_angle_sync.py` too (`VIDEO_NAME_FORMAT`, `EXPECTED_VIDEO_DELAY_S`).

## 10. Post-processing: `video_angle_sync.py`

### 10.1 Purpose and usage

```
python video_angle_sync.py <run_folder>      # or set RUN_FOLDER and run without argument
pip install opencv-python numpy matplotlib   # matplotlib optional (plots); NOT opencv "headless" (needs a window to click)
```

Input: one run folder of `force_test.py` (`force_test.csv` + `video_1.mp4` ... `video_X.mp4`). The number of videos always equals the number of positions (no check needed, per the user). Video n = position n.

Outputs (in the same folder):

| File | Content |
|---|---|
| `joint_angles.csv` | one row per video frame: `position_number, frame_index, video_time_s, angle_deg, ecc_correlation, tracking_ok` |
| `force_angle.csv` | one row per force measurement: all columns of `force_test.csv` + `video_time_s, frame_index, angle_deg, frame_tracking_ok` |
| `sync_summary.csv` | per position: `force_event_time_s, video_event_time_s, video_event_frame, plateau_angle_deg, offset_s, method, candidates_found, n_frames, fps, frames_tracked_ok_percent` |
| `joint_roi.json` | outline of the moving part (`{"polygon": [[x, y], ...], "image_size": [w, h]}`), reused at the next run |
| `video_n_tracked.mp4` | check video: origin outline (grey), tracked outline (green = OK, red = low correlation), angle text, "RETURN START (sync frame)" marker |
| `sync_position_n.png` | check plot: force and angle on the force time axis after synchronization, with both event lines |

### 10.2 Angle measurement

1. **Origin image** = average of the first `REFERENCE_NUM_FRAMES` (5) frames of `video_1` (joint at rest during the pre-roll).
2. **Outline (ROI)** of the **rigid top piece** (not the lattice, avoid the string) clicked by the user on the origin image, in a window zoomed by `ROI_ZOOM` (left click add, right click undo, `r` reset, Enter/Space done, Esc quit). Clicks are converted back to video pixels. Priority: `ROI_POLYGON` constant > saved `joint_roi.json` (if `REUSE_SAVED_ROI`) > click.
3. Mask = filled outline, dilated by `MASK_DILATE_PX` (4) so the piece's edges are used.
4. For every frame, `cv2.findTransformECC(..., cv2.MOTION_EUCLIDEAN, ...)` finds rotation + translation. **Trick:** ECC only masks its *input* image, so the **origin image is the input (with the mask)** and the **current frame (cropped to the mask bounding box + `TRACK_MARGIN_PX`) is the template**. The warp maps current -> origin; its rotation `atan2(W[1,0], W[0,0])` = joint angle, positive = **counter-clockwise on the image** (`ANGLE_SIGN` flips it). The crop offset is folded into the warp translation before/after the call.
5. Each frame starts from the previous result, or a linear extrapolation of the two previous ones (`USE_MOTION_PREDICTION`). ECC failure (`cv2.error`) -> angle NaN, previous result kept.
6. `tracking_ok = (ECC correlation >= ECC_MIN_CORRELATION)`. **Frames with `tracking_ok = False` are excluded from the synchronization and from the angle interpolation** in `force_angle.csv`.
7. Angle zero: `REFERENCE_MODE = "each_video"` (default) -> angle = 0 at the start of each video (median of the first valid frames), like the load cell tare; `"first_video"` -> all angles from the start of video_1. The console prints each video's start angle relative to video_1.
8. Video time = `frame_index / fps` (fps from the file, `FALLBACK_FPS` if unreadable).

### 10.3 Synchronization (per position)

- **Force event:** the `motor_stopped` True -> False transition (start of the return). Time = `FORCE_EVENT_TIME`: `"midpoint"` (default, between last True and first False sample), `"last_true"` or `"first_false"`.
- **Video event:** walking through valid frames, a "hold plateau" is updated each time the window of `STABLE_WINDOW_S` ending at the frame is stable (max-min <= `STABLE_MAX_RANGE_DEG`) and far from zero (|median| >= `MIN_HOLD_ANGLE_DEG`). A candidate = first frame after a plateau whose angle differs from it by >= **`ANGLE_CHANGE_THRESHOLD_DEG`** (the user's requested constant) **towards zero**. With `REFINE_ONSET`, it steps back to the first frame outside the plateau noise band (`max(ONSET_NOISE_FACTOR * std, ONSET_MIN_TOLERANCE_DEG)`).
- **Prior:** expected video event time = force event + `EXPECTED_VIDEO_DELAY_S` (1.1 s = pre-roll + first load cell value). With `USE_FORCE_TIME_PRIOR`, only candidates within ±`PRIOR_SEARCH_WINDOW_S` are accepted (nearest wins); otherwise, or with no transition in the CSV, the expected delay is used (`method` column says which).
- `offset = video_event_time - force_event_time + SYNC_CORRECTION_S`; each force row gets `video_time_s = time_s + offset`, the nearest frame index and the angle (linear interpolation between valid frames if `INTERPOLATE_ANGLE`, else nearest valid frame; empty if outside the valid range).
- The joint does **not** need to be back at the origin at the end of the video: tracking is frame by frame and the detection only needs the departure from the hold plateau towards zero.

### 10.4 Constants (top of the file)

- I/O: `RUN_FOLDER`, `FORCE_CSV_NAME`, `VIDEO_NAME_FORMAT`, `ANGLE_CSV_NAME`, `COMBINED_CSV_NAME`, `SYNC_SUMMARY_CSV_NAME`, `ROI_FILE_NAME`.
- Outline: `ROI_POLYGON = None`, `REUSE_SAVED_ROI = True`, `MASK_DILATE_PX = 4`, `ROI_ZOOM = 2` (1 = no zoom; decimals allowed; window is not resizable, so a big zoom may not fit the screen). `ROI_ZOOM` replaced the former `ROI_WINDOW_MAX_WIDTH` (this change was not yet committed on 2026-11-30).
- Reference: `REFERENCE_NUM_FRAMES = 5`, `REFERENCE_MODE = "each_video"`, `ANGLE_SIGN = 1`.
- Tracking: `PROCESS_SCALE = 1.0`, `TRACK_MARGIN_PX = 120`, `ECC_MAX_ITERATIONS = 100`, `ECC_EPSILON = 1e-6`, `ECC_GAUSS_FILTER_SIZE = 5`, `ECC_MIN_CORRELATION = 0.6` (the value in the file, as of 2026-11-30; the user lowered it for their runs, see 10.7, but that lower value was not saved in the file), `USE_MOTION_PREDICTION = True`.
- Sync: `ANGLE_CHANGE_THRESHOLD_DEG = 0.5`, `STABLE_WINDOW_S = 1.0`, `STABLE_MAX_RANGE_DEG = 0.3`, `MIN_HOLD_ANGLE_DEG = 2.0`, `REFINE_ONSET = True`, `ONSET_NOISE_FACTOR = 3.0`, `ONSET_MIN_TOLERANCE_DEG = 0.1`, `FORCE_EVENT_TIME = "midpoint"`, `EXPECTED_VIDEO_DELAY_S = 1.1`, `USE_FORCE_TIME_PRIOR = True`, `PRIOR_SEARCH_WINDOW_S = 3.0`, `SYNC_CORRECTION_S = 0.0`, `INTERPOLATE_ANGLE = True`.
- Checks: `SAVE_TRACKING_VIDEOS = True`, `TRACKED_VIDEO_NAME_FORMAT`, `TRACKED_VIDEO_CODEC = "mp4v"`, `SAVE_SYNC_PLOTS = True`, `SYNC_PLOT_NAME_FORMAT`, `FALLBACK_FPS = 30.0`, `PROGRESS_EVERY_N_FRAMES = 100`.

### 10.5 Main functions

`read_force_csv`, `force_return_event`, `read_reference_image`, `select_polygon` (zoomed click window), `get_polygon`, class `JointTracker` (`reset`, `track`), `track_video`, `find_return_onset`, `synchronize`, `angle_at`, `write_angle_csv`, `write_combined_csv`, `write_sync_summary`, `save_tracking_video`, `save_sync_plot`, `main`.

### 10.6 Example images (from the user)

At the origin the top piece's top edge is roughly horizontal (left tip around pixel (483, 355) in a 640x480-like frame shown at ~1216x910). Bent by the string, the left tip goes down and right (around (447, 403) in the same display): a counter-clockwise rotation on screen of roughly 14° -> positive `angle_deg`.

### 10.7 Findings from the user's tests

- **Red outline although the tracking looks perfect:** red only means `ecc_correlation < ECC_MIN_CORRELATION`; the position is still ECC's result. At large angles the correlation drops even with a correct alignment because: the dilated band around the piece (and any background inside a slightly-too-large outline) shows a different part of the **checkerboard** once the piece has moved; the red string moves relative to the piece; lighting/auto-exposure/tilt; motion blur. Important consequence: such frames were excluded from sync and interpolation. **The user lowered `ECC_MIN_CORRELATION` and the results were then correct.**
- **The correlation values depend strongly on the clicked outline:** a second run with a re-clicked outline gave much higher `ecc_correlation`. Reason: a few pixels outside the piece add background, a few inside lose the edges, covering string/lattice adds pixels that move differently. Higher correlation does not by itself prove better angles: compare the hold plateaus between outlines.
- Recommendations given: reuse one good outline for all runs (copy `joint_roi.json` or paste it in `ROI_POLYGON`; keep `REUSE_SAVED_ROI = True` so it is not overwritten); click slightly **inside** the edges and let `MASK_DILATE_PX` add a constant band; use the zoom (`ROI_ZOOM`, implemented).
- **White background:** a plain **matte white** background behind the joint should largely remove the correlation drop (the band around the piece looks the same in every pose, black-on-white edges are ideal for ECC). Watch out for: glare (use matte), shadows of the piece on the background (use diffuse lighting), auto-exposure (fix exposure manually via `camera_test.py` settings in `force_test.py`), and keep the checkerboard elsewhere or in a separate shot if it is used for calibration. With a white background `MASK_DILATE_PX` could be increased (6-8 px). Not yet known if the user did this.

### 10.8 Ideas offered but NOT implemented yet

1. **Validity not based on a fixed correlation threshold:** every frame where ECC succeeds counts as valid; reject a frame only if its angle jumps unrealistically compared with its neighbours (correlation used only for the outline colour).
2. **Snap the outline to the piece automatically:** keep only the dark pixels of the piece inside the clicked outline (works well with a white background; with the checkerboard, adjacent black squares could leak in).
3. **Outline quality check right after clicking:** track a few frames of the hold phase and print the mean correlation so the user can redo the outline before tracking all videos.
4. Coloured markers (two dots) on the rigid piece would make tracking much more robust (would need a small change of the tracking method).

### 10.9 Known caveats

- The video event (joint visibly moving) slightly lags the motor command; a constant shift can be corrected with `SYNC_CORRECTION_S`.
- The force event time is only known to ±0.11 s (half the sample period).
- Video time assumes evenly spaced frames (`frame_index / fps`).
- In `"each_video"` mode, if the joint has not fully relaxed before a position starts, that video's zero is slightly off the true origin.
- Speed: one ECC alignment per frame (roughly tens of ms at 640x480); `PROCESS_SCALE = 0.5` speeds it up.