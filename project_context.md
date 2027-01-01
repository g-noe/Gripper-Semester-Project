# Project context: servo + load cell force test, camera, video angle analysis, analysis notebook, live limit test, and mathematical models of the joints

> This file summarizes the previous conversations with Claude. Give it to a new conversation (Claude Code or chat) together with the scripts, so that Claude understands the project, the code and the open design questions. Where something is marked **(unverified)**, it comes from memory or from the SDK code and was not confirmed on the real hardware.

---

## 1. Goal

**Why (from the user's report):** the aim is a gripper whose fingers combine 1Dof joints along the finger and 2Dof joints at its base. To choose the geometry of each joint without printing every option, the project measures and models how much a joint bends for a given force in the string. A later step would be a simulation of complete fingers.

A Python script runs a mechanical test on a **flexible joint** (3D-printed: a fixed black base, a flexible lattice in the middle, a rigid black piece on top):

- A servo motor turns by equal angle steps and pulls a **red string** attached to the tip of the rigid top piece, which bends the joint. A load cell measures the force.
- For each of **X positions** (equally spaced by a constant motor angle), the force is measured by the load cell.
- After each position the motor returns to an origin position, waits, the load cell is **tared** (zeroed) while the motor is not moving, and then the next position starts.
- Load cell values and a video of each movement are saved, with the position number so that they can be matched later.
- A **post-processing script** (`video_angle_sync.py`, section 10) measures the joint angle in every video frame and merges it with the force data.
- Two other versions do the same for the tests with 2 motors (section 14.6): `video_angle_sync2.py`, and `video_angle_sync_homography2.py` (section 12) for joints whose moving part also tilts out of the image plane.
- An **analysis notebook**, `results_analysis.ipynb` (section 13), converts the forces to newtons and plots angle vs force for one or several runs.
- A **live limit test** (`limit_test.py`, section 11) pulls the joint slowly, measures its angle live from the camera, and stops the motor when the joint reaches its maximum angle (end of stroke).
- **Mathematical models** (section 16) describe the angle vs force curve of each joint. Three general models also predict the curve of a joint that was never measured, from its geometry: one for the 1Dof joints, and one for each Dof of the 2Dof joints. They describe one direction pulled at a time: 16.7 compares them with tests where both directions are pulled.

Design principle from the user: **nothing slow (CSV writing, video encoding) may happen while the motor moves or while the load cell is measured.** Data is kept in RAM during the movement and written when the motor is back at the origin.

The user wants all important values as **constants at the top of each script**, easy to change later.

## 2. Hardware

| Part | Details |
|---|---|
| Motor | **Feetech HLS servo**, model HLS3950M (not the SMS/ST series). Controlled through the `hls` class of the `scservo_sdk` Python library (new version containing `hls.py`). Connected to the PC by USB (serial adapter). `MOTOR_ID = 1`, baudrate 1,000,000. |
| Load cell | Capacity **1 kg**, which corresponds to 28 N in the string. The largest pulls of the stiffest joints exceeded it (up to 51 N measured). HX711 amplifier on an **Arduino-type MCU** (`HX711.h` library). Connected to the PC by USB serial, 115200 baud. Pins in the sketches (2027-01-01), DOUT / SCK: 43 / 42 for `ReadLoadCell.ino` (41 / 40 before 2026-12-16); 49 / 48, 41 / 40 and 33 / 32 for the load cells 1, 2 and 3 of `ReadLoadCell2.ino`. |
| Camera | **ELP USB8MP02G-L75**: UVC camera (IMX179 sensor, 8 MP, 75° lens), USB 2.0. Controlled directly from Python with OpenCV. Listings quote 3264x2448 @ 15 fps, 1600x1200 @ 20 fps (**unverified**). Currently used at 640x480. |
| Scene | The joint is screwed flat on a brown board and the camera looks straight at it, with **white paper** behind the moving part (a black/white checkerboard in the first tests of November). The joint is black, the lattice looks whitish, the strings are red. On the image, the fixed part is at the bottom and the strings run down from the moving part. Picture: `docs/joints_on_the_bench.png`. |
| Bench | Wooden board with parts designed in Fusion and printed in PLA. Each string goes from its motor, through its own **force module**, to the moving part. In a module, one wheel guides the string on each side of the load cell, which pushes it out of its straight line (13.2). The two side strings (2nd Dof) are also guided by 3 pulleys each. Pictures: `docs/test_bench.jpg` and `docs/force_module.jpg`. 3D files: `CAD files/Test bench parts/` (section 3). |
| Joints | Cells of 8 x 8 mm, rigid parts in PLA, flexible cells in TPU (85A), made with OpenSCAD scripts of Qinghua Guan (the supervisor) and printed on a Snapmaker U1. Picture of how the cells are counted: `docs/joint_geometry.jpg`. |
| PC | Windows. Motor board on `COM5`, Arduino on `COM4` (2026-12-21). Motor, load cell and camera may share one USB port through a hub (powered hub recommended). |
| Motor board change (2026-12-21) | `limit_test2.py` failed at its first command (`enable_torque`) with "There is no status packet!" on COM3. The user replaced the motor USB board, which came up as COM5. A read-only ping scan then found ID 1 and ID 2 (model 4618, error byte 0) at 1,000,000 baud. `MOTOR_PORT` was set to `"COM5"` in `force_test.py`, `force_test2.py`, `limit_test.py` and `limit_test2.py` (not in `Other/force_test_old.py`). It is not known whether the old board is broken or whether COM3 had just stopped being the motor board. |

## 3. Files

Repository: git repo `Gripper-Semester-Project` (branch `main`). Layout:

| File / folder | Purpose |
|---|---|
| `README.md`, `docs/` | Presentation of the project for someone new: joints and their names, results, installation, hardware, wiring, steps of a test, common problems (2027-01-01). `docs/` has its four pictures. Three of them (`test_bench.jpg`, `force_module.jpg`, `joint_geometry.jpg`) are cut out of the report. See the note in section 9. |
| `docs/Semester_project_report.pdf` | **The user's report** (added on 2027-01-01). See the note in section 9. |
| `CAD files/Test bench parts/` | 17 `.stl` files of the printed parts of the bench, added by the user on 2027-01-01. The role of each file is in the README ("3D files of the bench"). `Shell_1Complete` and `Shell_2Complete` are the outer shell of the force modules, which holds the load cell and the wheels (user). The roles of the others and the unit (mm) were deduced by Claude from the names, the shapes, the sizes and the photos. **The 3D files of the joints are not in the repo:** the folder `CAD files/Joints parts/` is empty, so git ignores it. |
| `ReadLoadCell/ReadLoadCell.ino` | Arduino sketch: streams `Value: <raw>` continuously, supports a tare command. |
| `Other/force_test_old.py` | Main test script **without camera**. |
| `force_test.py` | Same **plus camera** (one video per position, output folder named with date and time). |
| `read_motor_position.py` | Helper: prints the current motor position live (optionally releases torque so the shaft can be turned by hand). Used to choose the origin. **Not in the repository** (kept elsewhere or lost). |
| `Other/camera_test.py` | Helper: takes one picture per run to test camera settings (resolution, fps, exposure...). Saves to `camera_tests/` relative to where it is run. |
| `video_angle_sync.py` | **Post-processing**: joint angle per video frame + synchronization with the force CSV. See section 10. |
| `results_analysis.ipynb` | **Analysis notebook**: force conversion to newtons (F_L, F_T) and angle-force plots of one or several runs. See section 13. |
| `limit_test.py` | **Live limit test**: slow pull, live angle from the camera, stops at the joint's maximum angle, records force and angle on the way out and back, saves CSVs + plot in a `_limit` folder. See section 11. |
| `force_test2.py` | Force test with **2 motors and 3 load cells** (+ camera), positions given as a list or a grid. Writes `force_test_2.csv`. Named `force_test_2.py` until the user renamed it on 2026-12-16. See section 14. |
| `ReadLoadCell2/ReadLoadCell2.ino` | Arduino sketch for 3 HX711s, values tagged with the load cell number, non-blocking. See section 14. |
| `video_angle_sync2.py` | Same as `video_angle_sync.py`, for a run of `force_test2.py` (reads `force_test_2.csv`, all load cells on one plot). See 14.6. |
| `results_analysis2.ipynb` | Analysis notebook for `force_test2.py` runs (after `video_angle_sync2.py`): angle vs force of the 2nd Dof load cells (one plot per motor 1 target), force needed to reach an angle per load cell. Named `results_analysis_2.ipynb` until the user renamed it on 2026-12-16. See 14.7. |
| `limit_test2.py` | Same live limit test as `limit_test.py`, in ONE direction of the 2-motor bench: `DIRECTION` (left / right / middle) chooses the motor, its turning sign and the load cell read (`ReadLoadCell2.ino`). See section 15. |
| `video_angle_sync_homography2.py` | Same as `video_angle_sync2.py`, for the tests where motor 1 also pulls and the moving part tilts out of the image plane. Uses `MOTION_MODEL = "affine"` since 2026-12-29 (the output names still end in `_homography`). See section 12, 14.6 and 14.8. |
| `scservo_sdk/` | Feetech Python SDK (vendor code, includes `hls.py`). Only the `hls` class and `PortHandler` are used. |
| `joint_tests/` | Real runs (git-ignored, so a deleted file cannot be recovered with git). Layout on 2026-12-29: `1Dof/`, `2Dof_1stDof/`, `2Dof_2ndDof/` (13 runs, see 14.8), `2Dof_2ndDof - Backup/` (user's copy of it before the re-processing of 14.8, no longer there on 2026-12-31), `Limit_tests/`, `General_tests/`, `Deprecated/` (the old runs named by date). |
| `comparison.txt` | Blocks of joints compared with each other (a `#` title, then one run name per line), used for the plots and the models. See 13.5 and 14.10. |
| `analysis/1Dof/`, `analysis/2Dof_1stDof/`, `analysis/2Dof_2ndDof/` | Plots of the test results. See 13.5, 13.6 and 14.10. |
| `analysis/1Dof_raw/`, `analysis/2Dof_1stDof_raw/`, `analysis/2Dof_2ndDof_raw/` | Versioned copies of the result files of the runs, without the videos. The models are fitted on their `force_angle_converted.csv`. |
| `analysis/1Dof_raw_converted/` | Sync plots of the 1Dof joints with the force in the tendon instead of `raw_value`, and a document on the force drop during the hold, with their two scripts. See 13.7. |
| `analysis/mathematical_models/` | **Mathematical models of the joints** (the ones to use), general models of the 1Dof joints and of both Dof of the 2Dof joints, comparison with the tests where both directions are pulled (`non linear comparison/`), and their scripts. See section 16. |
| `analysis/mathematical_models_no_correction/`, `analysis/mathematical_models_polynomial/` | Two other solutions, kept to compare. See 16.1. |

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
9. **Testing status:** `force_test.py` has been run on the real hardware by the user and produces CSV + videos (example run: 3 positions, `ANGLE_STEP_DEG = -60`, `MEASURE_DURATION_S = 15`). `video_angle_sync.py` has been run by the user on real runs and works (after lowering `ECC_MIN_CORRELATION`, see 10.7). Claude never ran any code on the real hardware. The example runs are in `joint_tests/` (see section 3). `limit_test.py` (written 2026-12-10) has only been run by Claude against simulated devices, not on the real hardware yet (see 11.8).

## 5. Arduino sketch and serial protocol

Pins: `LOADCELL_DOUT_PIN = 43`, `LOADCELL_SCK_PIN = 42` (41 and 40 before 2026-12-16). Baudrate 115200.

- At boot: prints `Taring... keep the load cell unloaded.`, tares, prints `Ready.` (Python waits `ARDUINO_BOOT_WAIT_S = 3` s because the Arduino resets when the port is opened.)
- Main loop: handles commands, then if the HX711 is ready (timeout 1 s) reads `scale.get_value(20)` (average of 20 readings, tare subtracted; 5 readings before 2026-11-18) and prints **`Value: <integer>`**; otherwise prints `HX711 not found. Check wiring.`; then `delay(10)`. In the real data, values arrive every **~0.222 s (~4.5 values/s)**, i.e. about 90 readings per second: the HX711 is in its 80 Hz mode (at 10 Hz, there would be one value every 2 s).
- **Command `T`**: `scale.tare()` then prints **`TARE_DONE`**.

The "raw value" in the CSV is that `get_value(20)` result (tared, not converted to physical units). With the current setup the values are **negative** when the string pulls.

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

Observed in real data: during the hold the force **relaxes** noticeably (e.g. -90107 -> -69904 over 15 s at position 1), i.e. visco-elastic relaxation of the joint/string. For the 1Dof joints, the drop is 23 % on average (13.7).

### 6.8 Helper scripts

- `read_motor_position.py`: prints position in steps and degrees; `RELEASE_TORQUE = True` switches torque off (turn by hand), back on at Ctrl+C.
- `camera_test.py`: opens the camera with the same settings, saves one image per run in `camera_tests/`, prints requested vs actual resolution/fps and optional manual settings (exposure, gain, focus...).

## 7. Known caveats of the acquisition scripts

- Sampling rate is low (~4.5 values/s) because each value is the average of 20 readings.
- No timestamps exchanged with the Arduino (by choice).
- Going past 0-4095 may be refused or clamped by the servo's stored limits.
- Torque unit and exact HLS behavior against a load are unverified.
- A crash or Ctrl+C in the middle of a position loses that position's data (earlier positions are saved).
- **`force_test_old.py` appends to one shared CSV:** unlike `force_test.py`, it has no per-run folder and writes `OUTPUT_CSV` in the current working directory in append mode. Running it twice mixes both runs in the same file with repeated position numbers. Its constants also differ from `force_test.py` (`NUM_POSITIONS = 8`, `ANGLE_STEP_DEG = -45`).
- **Outdated docstrings:** the module docstring of `force_test.py` says the servo "pushes on a load cell", and `force_test_old.py` says "Feetech ST servo pushes on a load cell". The real setup pulls a string on a flexible joint, and both use the HLS class. Comment-only issue.

## 8. 2 motors and 3 load cells: first discussion (implemented on 2026-12-15, see section 14)

The user will later build a setup with **2 motors daisy-chained** and **3 load cells on the same MCU**.

**User's idea:** motors: same logic, only the ID changes. Load cells: the Arduino reads all of them and sends values tagged with the load cell number; Python stores them per load cell; possibly one array and one CSV per load cell.

**Claude's feedback:**
- Arduino: remove `get_value(5)` averaging and `delay(100)`, poll each HX711 with `is_ready()` without blocking, send each value as soon as available (HX711 ≈ 10 readings/s, 80 with the rate pin high). Each HX711 needs its own data pin.
- Message format: preferably **one line per reading with the load cell number** (e.g. `V,2,-1532`), so channels are independent. Alternative: one line per cycle with all values.
- Tare: one `T` for all (wait ~3x longer, check `TARE_TIMEOUT_S`); per-sensor `T1`, `T2`... easy to add.
- Python: `LoadCellReader` parses the ID; output one CSV per load cell, or one long CSV with a `load_cell` column. **One common time zero** for all channels and the video. Number of load cells / motors as constants, with loops.
- Two motors: unique IDs (`change_id` example), enough power supply; SDK has **sync write / sync read**. Main design question: what is a "position" with two motors. `motor_stopped` = both stopped, or one column per motor. Each motor needs its own origin; range checks for both.

**Open questions at the time:** (1) motors simultaneous or sequential? (2) what defines one position number? (3) load cells sampled at the same instant, or same period enough? (4) one CSV per load cell or one long file? (5) what does each load cell measure? Questions 1, 2 and 4 are answered by section 14; 3 is left open (both Arduino formats exist). For 5, each load cell measures the force of one string (14.1).

For the **video side** of 2-DOF joints (moving part tilting out of the image plane), see `video_angle_sync_homography2.py` (section 12).

## 9. Notes for the assistant reading this

- The user writes in English (once in French). Answer in the language of the user's message.
- The user wants constants at the top of the scripts, easy to change, and concrete explanations.
- When the user says "don't code", only discuss. When the user says "don't test, code once", write the code without running it (the user tests it on the real data/hardware).
- Keep the acquisition principles: no slow operation during motion or measurement; data buffered in RAM and written at the origin; tare only at the origin, confirmed by the Arduino before the next movement.
- Keep `force_test_old.py` (no camera) and `force_test.py` (camera) consistent, and keep the CSV columns of 6.7 unless the user asks to change them.
- `video_angle_sync.py` relies on the output names and timing of `force_test.py` (`video_{n}.mp4`, `force_test.csv`, `VIDEO_PRE_ROLL_S = 1.0`, the True->False transition). If those change, update `video_angle_sync.py` too (`VIDEO_NAME_FORMAT`, `EXPECTED_VIDEO_DELAY_S`).
- `video_angle_sync2.py` is a copy of `video_angle_sync.py` with only the CSV reading, the sync event, the plots and the messages changed (14.6). `video_angle_sync_homography2.py` has the same changes, and its own way to follow the part (section 12). If the sync detection of one of the three scripts is changed, make the same change in the others; the same for the angle measurement of the first two. `MASK_DILATE_PX` differs on purpose: 12 in the two `2` scripts, 4 in `video_angle_sync.py` (14.6). The two `2` scripts rely on `force_test2.py`'s `force_test_2.csv` columns, its `phase` names (`back_motor1` / `back_motor2` / `back_both`) and `VIDEO_PRE_ROLL_S`.
- `results_analysis.ipynb` reads the output names and columns of `video_angle_sync.py` (`force_angle.csv`, `joint_angles.csv`, `sync_summary.csv`) and the `motor_stopped` column of `force_test.csv`. If they change, update the notebook too.
- `limit_test.py` copies the force conversion of `results_analysis.ipynb` (section 13; `LOAD_CELL_CONVERSION = -700` raw per g, `GRAVITY`, `STRING_ANGLE_DEG = 80`). `limit_test2.py` copies the per-load-cell factors of `results_analysis2.ipynb` (`{1: -715, 2: -700, 3: -730}`). If a calibration changes, change it in the script and the matching notebook (and in `convert_sync_plots.py` for the 1Dof joints, see 13.7).
- **`README.md`** repeats some values of the scripts: wiring pins, main settings of `force_test.py`, calibration factors, package versions, steps of a test, accuracy of the general models (error for a joint not used for the fit, as in the report), list of the tested joints. If one of them changes, or if a file is added, renamed or deleted, update the README too. It is written for someone who does not know the project: keep it short and simple, without the history.
- **The report** (`docs/Semester_project_report.pdf`) is the user's own text: do not change it. Its Table 2 has the same formulas, constants and errors as the three general models (checked on 2027-01-01). If a model changes, tell the user that the report and the README no longer match.
  - **Other words in the report:** "tendon" = string, "first / second direction" = 1st / 2nd Dof, "shifted center" = `PLA` joints, and names without `1Dof_` / `2Dof_`.
  - **Hysteresis:** the report says that at half of the largest angle, the force of the 1Dof joints is on average 58 % lower on the way back than during the pull. No script of the repo calculates this value.
  - **Open point:** its section A.2 says that the CAD files of the joints are available with the project, but they are not in the repo. Claude told the user on 2027-01-01.
- The user asked for **no homography correction** in `limit_test.py`: keep it on in-plane rotation + translation, like `video_angle_sync.py`.
- **The 1Dof and the 2Dof joints are two separate groups, with different geometries** (user, 2026-12-31). Never compare their results, and never use one group to check or explain the other. This also holds for the 1st Dof of the 2Dof joints, even if it bends in the same way. For the 1st Dof of the 2Dof joints, starting from the formulas of the 1Dof model is allowed (the user asked for it, see 16.5), with constants fitted on the 2Dof joints only. For the 2nd Dof, the user asked to start from scratch (16.6).
- **Models of the 2Dof joints** (user, 2026-12-31): no comparison with the slow limit tests for now, because there are few of them and they are not always reliable. Where there is too little data, give the limit and do not invent a conclusion. For example, only a few combinations of L and R were measured: only say that there might be groups and that more data is needed.
- **Both directions of a 2Dof joint pulled at the same time** (user, 2026-12-31): only a comparison with the general models was asked, without changing them (16.7). At small angles, the general model of the 2nd Dof does not generalize well to this case. A model for both directions is a possible future improvement, not started.
- For new work on the models, start from `analysis/mathematical_models/` (section 16). Do not change its fitted models or the correction of the delay (`delay_s`) without the user's agreement. **For the 1Dof joints, the 0.25 s is final: never change it** (user, 2026-12-31).
- The model scripts read the copies of the runs in `analysis/*_raw/`, not `joint_tests/`. If a run is processed again, copy its new files there, then run the scripts again (16.8).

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
- Outline: `ROI_POLYGON = None`, `REUSE_SAVED_ROI = True`, `MASK_DILATE_PX = 4`, `ROI_ZOOM = 2` (1 = no zoom; decimals allowed; window is not resizable, so a big zoom may not fit the screen). `ROI_ZOOM` replaced the former `ROI_WINDOW_MAX_WIDTH` (committed in 2ae9927).
- Reference: `REFERENCE_NUM_FRAMES = 5`, `REFERENCE_MODE = "each_video"`, `ANGLE_SIGN = 1`.
- Tracking: `PROCESS_SCALE = 1.0`, `TRACK_MARGIN_PX = 120`, `ECC_MAX_ITERATIONS = 30`, `ECC_EPSILON = 1e-4` (lowered from 100 / 1e-6 in commit 2ae9927), `ECC_GAUSS_FILTER_SIZE = 5`, `ECC_MIN_CORRELATION = 0.6` (the value in the file, as of 2026-11-30; the user lowered it for their runs, see 10.7, but that lower value was not saved in the file), `USE_MOTION_PREDICTION = True`.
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
- In `"each_video"` mode, if the joint has not fully relaxed before a position starts, that video's zero is slightly off the true origin. In the 1Dof runs, it moves by 4 to 8° between the first and the last position (16.4).
- Speed: one ECC alignment per frame (roughly tens of ms at 640x480); `PROCESS_SCALE = 0.5` speeds it up.

## 11. Live limit test: `limit_test.py`

### 11.1 Purpose and usage

Goal (user's request, 2026-12-10): find the angle at which the joint reaches its **maximum deformation / stroke**. The angle is measured **live** with the same method as `video_angle_sync.py`, the motor runs very slowly, and the force is recorded at the same time. What the user asked for:

- The outline of the moving part is clicked on a **live camera image before the motor moves**.
- Only a **fraction of the frames** needs to be analysed (50 %, 25 % or less).
- Limit (first version): the angle stays inside a small margin for a number of analysed frames, double-checked by the force, which keeps rising. **Replaced on 2026-12-12 by a tangent stiffness criterion** (11.4): the real joint never stops bending (TPU creep), see 11.8.
- Force and angle are paired by the time the **force value was received** and the time the **raw image was received (before decoding)**.
- Recording covers the **outward and the return** movement, until the origin is reached again.
- The CSV marks which force-angle pair is the max angle.
- Output folder named like `force_test.py` **plus `_limit`**; a PNG plot of angle vs force with the max angle clearly marked, made by the same script after the return.
- **No homography / out-of-plane correction** (user's instruction): in-plane rotation + translation only, like `video_angle_sync.py`.

```
python limit_test.py
pip install pyserial opencv-python numpy matplotlib   # not opencv "headless" (needs a window to click)
```

### 11.2 Sequence

1. Open the motor, the load cell and the camera; go to the origin (not recorded).
2. Origin image = average of `REFERENCE_NUM_FRAMES` live frames. Click the outline (same zoomed click window as `video_angle_sync.py`) or use `ROI_POLYGON`. A saved `joint_roi.json` is **not** reused (each run has a new folder): to reuse an outline, paste the points printed in the console into `ROI_POLYGON`.
3. Pre-check: `PRECHECK_NUM_FRAMES` new frames are tracked at rest. The tracking must be OK, their spread (max - min) <= `PRECHECK_MAX_SPREAD_DEG` (1°) and |median| <= `PRECHECK_MAX_OFFSET_DEG` (2°) (since 2026-12-13; before: every |angle| <= `PRECHECK_MAX_ANGLE_DEG = 0.5`, which failed on real runs, see 11.8), otherwise the script exits (`sys.exit`, nothing moves, no folder written). Their median sets the angle zero (`ZERO_ANGLE_AT_START`). The analysis time per frame, the measured camera fps and the detection window duration are printed.
4. Tare (confirmed by `TARE_DONE`).
5. Recording starts: phase `rest` for `PRE_ROLL_S`, then the outward move at `OUTWARD_SPEED` (or a ramp at `OUTWARD_RAMP_DEG_S`), up to `MOTOR_TRAVEL_DEG`.
6. The motor stops (goal = its current position) when the limit is detected or for one of the stop reasons (11.4).
7. Hold `HOLD_AT_LIMIT_S`, return to the origin at `RETURN_SPEED` (recorded), `POST_ROLL_S` at the origin, end of the recording.
8. Everything is computed and written at the origin (CSVs, plot, tracked video). The `finally` block brings the motor back to the origin and closes everything. Whatever was recorded is saved even after a user stop or an error.

### 11.3 Live angle, timing and pairing

- **`CameraGrabber` thread:** reads the camera all the time and stamps each frame with `time.perf_counter()` when its image is received; 1 frame out of `ANALYSE_EVERY_N_FRAMES` goes to the analysis. **DirectShow** (the backend used on Windows): `cap.grab()` does NOT wait for a new image (it returns at once); `cap.retrieve()` waits for the next image, already decoded by Windows. So with DirectShow every frame is retrieved (a copy) and stamped after `retrieve()`; a true "before decoding" time does not exist there. Other backends: stamped right after `cap.grab()` (raw image), and only the needed frames are decoded. The backend is detected with `cap.getBackendName()` and printed. (The first version stamped after `grab()` with DirectShow too: see 11.8.) Load cell values are also stamped with `perf_counter` at reception: **one clock for both** (unlike `force_test.py`, where the camera uses `time.time()` and `cap.read()`).
- **`AngleAnalyser` thread:** takes the frames from a queue (`FRAME_QUEUE_SIZE`; when full, frames are dropped and counted). The lag is shown in the live window and the console.
- **`JointTracker`:** Euclidean ECC with the same inverse trick as 10.2 (origin image + mask = input, cropped current frame = template). Differences from `video_angle_sync.py`: the search area follows the part (`SEARCH_AREA_FOLLOWS_PART`, `TRACK_MARGIN_PX = 40` instead of a fixed area of 120 px around the origin outline), and a failed or low-correlation frame is aligned again from the last good result (`RETRY_FROM_LAST_GOOD`). Same ECC settings (30 iterations, 1e-4, smoothing 5). Frame status: `ok`, `low_correlation` or `ecc_failed`.
- **Pairs:** for each force value, the angle is interpolated between the two `ok` frames around its time (`INTERPOLATE_ANGLE`); empty if no `ok` frame is closer than `MAX_PAIR_TIME_DIFF_S`. `FRAME_TIME_CORRECTION_S` can shift the frame times if a constant camera delay is found.
- **Live window** (`SHOW_LIVE_WINDOW`): outline, angle, F_T and lag. Esc or q in it, or Ctrl+C, stops the outward move (the return is still recorded and the results saved).

### 11.4 Limit detection and stop reasons

**Tangent stiffness criterion** (since 2026-12-12; suggestion from someone the user consulted, the user asked for this part only; the force cap and a fixed speed for all tests were already in place). Outward movement only; all angles are |angle|:

1. **Initial stiffness k0 (N/deg):** straight-line fit of F_T vs angle over the force values with `INITIAL_FORCE_RANGE_N = (2, 10)` N, from the start of the outward move until F_T first reaches 10 N. The angle at each force time is interpolated from the `ok` frames. It needs `INITIAL_MIN_POINTS` values over `INITIAL_MIN_ANGLE_SPAN_DEG`, otherwise a warning: no limit detection in that test. It is printed live. `INITIAL_STIFFNESS_N_PER_DEG` (None) can fix k0 for all tests.
2. **Tangent stiffness k = dF_T/dangle** after each analysed frame, over the last `STIFFNESS_WINDOW_S = 4` s: line-fit slope of F_T(t) / line-fit slope of angle(t). k = infinite if the angle no longer increases while F_T rises (hard stop). k describes the middle of the window. A window gives a k only if:
   - it starts after F_T reached 10 N and lies fully in `outward`;
   - it holds >= `LIMIT_MIN_FRAMES` `ok` frames and >= `LIMIT_MIN_FORCE_SAMPLES` force values;
   - F_T rose by >= `LIMIT_MIN_FORCE_RISE_N` in it. So the motor must still pull: a stall or the end of the travel cannot fake a limit, which is what happened with the old criterion in run 18-56-15, see 11.8.
3. **Limit:** k >= `STIFFNESS_RATIO` (5) x k0 at every analysed frame for `STIFFNESS_CONFIRM_S` (1 s).

- **Max angle:** the line-fit angle at the middle of the first window of that run (`t_reach`). The force value nearest that time gets `is_max_angle = True`. Rows from `t_reach` to the motor stop get phase `limit`. The detection comes ≈ window/2 + confirm (≈ 3 s) later, while the motor keeps pulling.
- **Relative criterion:** the same ratio can be used for different joints. k depends on the loading speed, so keep it fixed across tests.
- **Hard stop:** with a sharp corner (simulator), the max angle comes out slightly before the corner (28.2° for a stop at 30° with a 2 s window), because the window straddles the corner.
- k keeps being computed after the detection, until the motor stops (CSV and plot). The live window and the console show k/k0.
- **Stop reasons** (`stop_reason` in `limit_summary.csv`): `limit_detected` (normal), `force_limit` (F_T >= `MAX_STRING_FORCE_N`), `motor_stalled` (`MOTOR_TORQUE` reached or blocked), `travel_end` (`MOTOR_TRAVEL_DEG` reached), `tracking_lost` (`MAX_FAILED_FRAMES_IN_A_ROW` frames not `ok`), `no_camera_frames` (`NO_FRAME_TIMEOUT_S`), `analysis_error`, `timeout`, `user_stop`.
- **Not confirmed:** the max angle saved is the largest |angle| measured (outward + hold), `limit_confirmed = False`, and the plot title says "NOT confirmed (reason)". At the stop the console prints the largest k/k0 reached, or why there was no k0.

### 11.5 Forces and angle sign

- Same conversion as `results_analysis.ipynb`: F_L [N] = raw / `LOAD_CELL_CONVERSION` (-700 raw per g) / 1000 x `GRAVITY`; F_T [N] = F_L / (2 cos `STRING_ANGLE_DEG`) with 80°. All force thresholds are on F_T. The script warns once if F_T < -`NEGATIVE_FORCE_WARNING_N` (sign of the conversion wrong?).
- `POSITIVE_ANGLE_DIRECTION = "left"` (default): angle > 0 = counter-clockwise on the image = the joint bending to the **left as seen from the camera**; < 0 = right. Same as `ANGLE_SIGN = 1` in `video_angle_sync.py`. `"right"` flips it. Both directions work (the detection uses |angle|); the direction is written in `bend_direction`.

### 11.6 Outputs

Folder `<BASE_OUTPUT_DIR>/YYYY-MM-DD_HH-MM-SS_limit/` (launch time), written after the return:

| File | Content |
|---|---|
| `limit_test.csv` | one row per load cell value (outward + return): `sample_index, time_s, phase, motor_stopped, raw_value, load_cell_force_N, string_force_N, angle_deg, frame_index, frame_time_s, frame_time_diff_s, motor_angle_deg, is_max_angle` |
| `limit_frames.csv` | one row per analysed frame: `frame_index, time_s, phase, angle_deg, ecc_correlation, tracking_ok, status, retried, string_force_N, raw_value, stiffness_N_per_deg, stiffness_ratio, in_limit_window, is_max_angle`. The stiffness is that of the window ENDING at the frame; `inf` = the angle did not increase. `in_limit_window` = from the start of the first window above the threshold to the detection |
| `limit_summary.csv` | one row: `stop_reason`, `limit_confirmed`, `max_angle_deg`, `bend_direction`, times and forces at the max / at the detection / at the stop, `initial_stiffness_N_per_deg` (+ source measured/fixed/none), `stiffness_threshold_N_per_deg`, `stiffness_at_max_angle_N_per_deg`, `largest_stiffness_ratio`, largest values, rates, frames dropped, settings used |
| `limit_plot.png` | left: angle vs F_T by phase group (outward, at the limit, return), dashed line + marker at the max angle (filled = confirmed, hollow = not). Right: angle, force and k/k0 vs time (k/k0 drawn at the middle of its window, dashed line at `STIFFNESS_RATIO`, triangles at the top = infinite) with lines at max reached / limit detected / motor stopped. `PLOT_FIGSIZE = (12, 7)` |
| `limit_tracked.mp4` | analysed frames with the tracked outline, "MAX ANGLE REACHED" and "limit detected" overlays (`SAVE_TRACKED_VIDEO`; frames kept in RAM as JPEG) |
| `joint_roi.json`, `limit_reference.png` | clicked outline (same format as 10.1) and the origin image with it |

`time_s = 0` when the recording starts (`PRE_ROLL_S` before the motor). Phases: `rest`, `outward`, `limit`, `hold`, `return`, `origin`.

### 11.7 Constants (top of the file, values in the file on 2026-12-10, including the user's changes)

- Movement: `MOTOR_TRAVEL_DEG = -650` (user; was -450), `OUTWARD_SPEED = 2` (user; was 1), `OUTWARD_RAMP_DEG_S = None`, `RAMP_SERVO_SPEED = 10`, `RETURN_SPEED = 1`, `RETURN_RAMP_DEG_S = None`, `HOLD_AT_LIMIT_S = 2`, `PRE_ROLL_S = 1`, `POST_ROLL_S = 0.5`, `POSITIONING_SPEED = 10`. Speed 1 = 0.732 rpm = 4.39 deg/s of the motor, the slowest the servo can do. **Speed 0 = full speed on Feetech servos, refused by the script.** Slower still: a ramp (`OUTWARD_RAMP_DEG_S`, deg/s of the motor) moves the goal forward in small steps every `MOTOR_POLL_PERIOD_S` (slightly jerky).
- Motor and safety: same motor settings as `force_test.py` (`MOTOR_ACC = 10`, `MOTOR_TORQUE = 1000`, origin, range checks); `ARRIVAL_TOL_STEPS = 5`; stall `STALL_WINDOW_S = 1.0` / `STALL_TOL_STEPS = 3` (window made longer automatically for slow moves); `MOVE_TIMEOUT_FACTOR = 2` + `MOVE_TIMEOUT_EXTRA_S = 30`; `MAX_STRING_FORCE_N = 50` (user; was 40); `MAX_FAILED_FRAMES_IN_A_ROW = 10`; `NO_FRAME_TIMEOUT_S = 2`.
- Detection (2026-12-12, stiffness): `ANALYSE_EVERY_N_FRAMES = 2`, `INITIAL_FORCE_RANGE_N = (2.0, 10.0)`, `INITIAL_STIFFNESS_N_PER_DEG = None`, `INITIAL_MIN_POINTS = 5`, `INITIAL_MIN_ANGLE_SPAN_DEG = 2`, `STIFFNESS_WINDOW_S = 4`, `STIFFNESS_RATIO = 5`, `STIFFNESS_CONFIRM_S = 1`, `LIMIT_MIN_FORCE_RISE_N = 0.5`, `LIMIT_MIN_FORCE_SAMPLES = 8`, `LIMIT_MIN_FRAMES = 10`. The old constants (`LIMIT_STABLE_FRAMES`, `LIMIT_ANGLE_MARGIN_DEG`, `LIMIT_MIN_ANGLE_DEG`, `LIMIT_CHECK_FORCE`, `LIMIT_REACHED_BAND_DEG`) are gone. In the committed file (342b162) the user had `MOTOR_TRAVEL_DEG = -750` and `MAX_STRING_FORCE_N = 55`.
- Camera: same as `force_test.py` (index 1, DirectShow, 640x480 @ 30 requested) plus `CAMERA_BUFFER_SIZE = 1`, `FRAME_QUEUE_SIZE = 30`, `FRAME_TIME_CORRECTION_S = 0`.
- Outline / tracking: `ROI_POLYGON = None`, `MASK_DILATE_PX = 4`, `ROI_ZOOM = 2`, `PRECHECK_MAX_SPREAD_DEG = 1.0`, `PRECHECK_MAX_OFFSET_DEG = 2.0`, `PROCESS_SCALE = 1.0`, `ECC_GAUSS_FILTER_SIZE = 5`, `ECC_MIN_CORRELATION = 0.6`, `USE_MOTION_PREDICTION = True`.
- Plot: `PLOT_FORCE = "string"` (or `"load_cell"`, `"raw"`), `PLOT_ANGLE_ON_X = False`, `PLOT_TIME_PANELS = True`.

### 11.8 Testing status and caveats

- **Only run by Claude against simulated devices** (fake serial ports and fake camera, simulated joint: slack, then a stop at ±30°). Results: max angle +29.97° (left) and -29.99° (right), max-angle pair marked ~0.1 s after the true moment, stop `limit_detected`; a weak motor gave `motor_stalled` with `limit_confirmed = False`; the ramp mode, a user stop and a failed pre-check (clean exit, no folder) also behaved as intended. The simulated camera can behave like DirectShow (`grab()` instant, `retrieve()` waits) or like a backend whose `grab()` waits: both give the right frame rate and results since the fix below.
- **First real run (2026-12-10), stopped at the pre-check (the motor did not move):**
  - **Bug, fixed:** "692488.4 fps measured", "every 0 ms", "limit window = 0.00 s" and a false "analysis too slow" warning. Cause: with DirectShow `grab()` does not wait, so the camera loop spun ~10^5-10^6 times per second, the frame times were taken before the image arrived (up to one frame early), every real frame was analysed instead of 1 in N, and the spinning loop slowed the other threads (in the simulator: analysis 8 -> 64 ms per frame). Fixed as described in 11.3; a warning is now printed if the measured fps is impossible.
  - **Pre-check failure:** all 5 frames `ok`, but the angles at rest were 0.01, 0.03, -0.2, 0.29, 0.54° (> `PRECHECK_MAX_ANGLE_DEG = 0.5`). Not caused by `LIMIT_STABLE_FRAMES` (only used while moving). The earlier `video_angle_sync.py` results show the same thing: in position 1 (sometimes 2) the angle at rest jumps by about ±0.2° from frame to frame, while later positions stay within ~±0.05°. Cause not identified: something changing in the first minute after the camera opens, or the joint settling. The pre-check always runs in that phase. The failure message now says when all frames were tracked and only the angle varies.
- **Real runs with the old angle-plateau criterion (2026-12-10).** Kept in `joint_tests/1Dof_L10_R20_limit_1..3` (18-56-15, 19-28-29, 19-31-52), plus three earlier runs not kept.
  - All at speed 2, 100 % frames ok. The angle noise while moving is only 0.05-0.07° (std about a line fit).
  - **The joint never stops bending:** still 0.7-0.9 °/s above 40 N, i.e. 1-1.4° per 16-frame window vs a 0.3-0.5° margin. The plateau criterion could not fire: most runs ended on `force_limit` at 58-61°.
  - The one early `limit_detected` (18-56-15) was the motor reaching `MOTOR_TRAVEL_DEG = -650`, not the joint.
  - Likely TPU creep, i.e. a stiffening, not a hard stop. Hence the stiffness criterion.
- **Data behind the stiffness defaults** (replay of the 3 kept runs through the new `AngleAnalyser`, `build_results` and `save_plot`):
  - The F_T vs angle stiffness is ≈ 0.6 N/deg at 0-5 N, ≈ 0.4-0.5 N/deg at 10-25 N, then rises fast above ~25 N / 50°.
  - k0 (2-10 N) = 0.530, 0.526 and 0.508 N/deg.
  - With 4 s / 5x / 1 s: max angle 54.65, 54.42 and 53.25° at F_T 33.1, 30.9 and 28.8 N, detected at 41.2, 36.4 and 35.6 N.
  - 6x k0 is not always reached before 50 N, 8x only once. A 6 s window gives similar angles but detects later (42-44 N).
  - The F_T signal has a **ripple of ~±0.5-1 N with a ~3 s period**, which grows with the force. 2 s windows even give negative dF/dt, so the window must be longer than ~3 s.
  - In the simulator (hard stop at 30°): detection OK. A full run where F_T only reaches 10 N after the hard stop ends correctly with `motor_stalled`.
- **Second pre-check failure (2026-12-13):** angles 0.31, 0.21, 0.61, 0.41, 0.61° (all `ok`): an offset of ~0.4° from the origin image + ±0.2° scatter within 5 consecutive frames (~0.17 s, too fast to be the joint: measurement noise). The old check tested each |angle| <= 0.5° although the median is used as zero anyway. Replaced by the spread / offset checks (11.2). Not yet run on the hardware.
- **Not yet run on the real setup with the stiffness criterion.**
- The 2026-12-07 run reached about 29 N of string force; `MAX_STRING_FORCE_N` was set to 40 above it (the user raised it to 50).
- An outline on a **fixed** part tracks at 0° forever: the limit is never detected, and only the force limit, the stall detection or `MOTOR_TORQUE` stops the pull.
- All force checks assume F_T rises when the string pulls (sign of `LOAD_CELL_CONVERSION`).
- The load cell latency of ~0.1-0.3 s (6.5) is not corrected: each force value is paired with the angle ~0.1-0.3 s after the instant it was really measured.

## 12. Post-processing for joints that also tilt: `video_angle_sync_homography2.py`

### 12.1 Purpose and usage

**One script left:** this method was first written for the tests with one motor (`video_angle_sync_homography.py`, commit d7ce7b8, 2026-12-07), then copied for the tests with two motors (`video_angle_sync_homography2.py`, 14.6). The first version never gave any result on real tests, so the user had it deleted on 2027-01-01. It can be found again with `git show 05983a6:video_angle_sync_homography.py`. This section describes the method, which is the same in the remaining script.

Written after a discussion about **2-DOF joints**, whose moving part can also tilt towards / away from the camera. Same job as `video_angle_sync2.py` (input and synchronization: 14.6), but the part is tracked with a **homography** or its simpler **affine** version (the default), so that an out-of-plane tilt does not disturb the in-plane angle. **Only the in-plane angle is measured**; the tilt is only a rough diagnostic.

```
python video_angle_sync_homography2.py <run_folder>   # or set RUN_FOLDER and run without argument
pip install opencv-python numpy                       # matplotlib optional (plots); not "headless"
```

**Outputs:** the same files as 10.1, with `OUTPUT_SUFFIX = "_homography"` added to the names, so the results of `video_angle_sync2.py` are kept:
- `joint_angles_homography.csv`: extra columns `status`, `tilt_estimate_deg`, `scale`, `retried`;
- `force_angle_homography.csv` and `sync_summary_homography.csv`: extra column `bend_direction`;
- `video_n_tracked_homography.mp4` and `sync_position_n_homography.png`.

`joint_roi.json` is **shared** with `video_angle_sync2.py`. With `OUTPUT_SUFFIX = ""`, the script writes the same names as `video_angle_sync2.py` and overwrites them. `results_analysis2.ipynb` finds both versions by itself (14.7).

### 12.2 In-plane angle

- **Outline:** click a **flat face** of the rigid part (its front face). The sides / top that appear when it tilts, the lattice and the string must stay outside.
- **`MOTION_MODEL`:**
  - `"affine"` (6 parameters, **default since 2026-12-29**; more stable, and enough when the part is small compared with its distance to the camera);
  - `"homography"` (8 parameters, the first default; failed on some positions at strong tilt, see 14.8);
  - `"euclidean"` (= `video_angle_sync2.py`, to compare).
- **Angle extraction:**
  - **a)** `CAMERA_FOCAL_LENGTH_PX = None` (default):
    - The homography is replaced by its local 2x2 linear map J at the part centre (`ANGLE_POINT = None` = centre of the outline).
    - J is split by polar decomposition (SVD): J = R · S. R = in-plane angle; the tilt goes into the stretch S.
    - Exact at the image centre or without tilt.
    - Off-centre AND tilted: error ≈ 30° x (distance to the image centre / focal length) x sin(tilt). Synthetic test, part 35 px off-centre, f = 900 px: 0.18° at 10° tilt, 0.55° at 30°.
  - **b)** Focal length given:
    - `cv2.decomposeHomographyMat` gives the 3D rotation of the face; the angle is its part about the camera axis.
    - Synthetic test: errors of 0.02-0.2° at 30° tilt; similar to a) at 0-10° tilt.
    - Noisier on a small part; worth it only for large tilts or a part far from the image centre.
    - `CAMERA_PRINCIPAL_POINT_PX = None` = image centre.
  - In both cases the camera should look at the joint squarely. Lens distortion is ignored.
- **Diagnostics** (not measurements): `scale` (apparent size change) and `tilt_estimate_deg` (unsigned, very imprecise below ~10°). Do not use this estimate as an out-of-plane angle: in the tests where motor 1 pulls, it gives 19 to 26° for all the targets from -45 to -180°, while the angle measured in 16.7 goes from 3 to 17°.
- **Tracking:**
  - The search area follows the part (`SEARCH_AREA_FOLLOWS_PART`, `TRACK_MARGIN_PX = 40`), with motion prediction.
  - When a frame fails, or its correlation is below `RETRY_BELOW_CORRELATION`, it is aligned again: first with rotation + translation (`RETRY_WITH_EUCLIDEAN_PREALIGN`), then with the full model from there. The best result is kept.
- **Plausibility checks, giving the `status` column:**
  - `ok`, `low_correlation`, `ecc_failed`;
  - `rejected_tilt` (> `MAX_TILT_DEG = 45`);
  - `rejected_scale` (outside `MIN_SCALE = 0.8` - `MAX_SCALE = 1.25`);
  - `rejected_flip`;
  - `rejected_outside` (the part was found outside the search area).
- **ECC settings that differ from `video_angle_sync2.py`:**
  - `ECC_GAUSS_FILTER_SIZE = 1` (no smoothing), instead of 5. In the synthetic test, with the mask, OpenCV's ECC plus smoothing made the part look ~4 % too big in affine / homography (a fake 12° tilt, and 3-4x slower).
  - `ECC_MAX_ITERATIONS = 50` instead of 30. In the synthetic test, 30 and 100 iterations gave the same angle.
- **Sign:** `POSITIVE_ANGLE_DIRECTION = "left"`, same convention as 11.5. Left and right bending are both handled, also within one run (each position separately, detection on |angle|).

### 12.3 Testing status and caveats

- The numbers of 12.2 come from tests by Claude on synthetic videos, with `"homography"`. On real 2-DOF videos (14.8), `"homography"` failed on some positions at strong tilt and `"affine"` on none.
- After the deletion of the first version, only the texts that named it were changed in the script (header and one error message). Checked on two videos of `L15_R20_C15`: the angles are identical to those of the run.
- The homography has more freedom than rotation + translation, so it is more sensitive to what is inside the outline. With a checkerboard background, the band around the part can pull it: try `MASK_DILATE_PX` 0-2 if many frames are rejected, or use a plain matte background (10.7).

## 13. Analysis notebook: `results_analysis.ipynb`

### 13.1 Purpose and usage

Jupyter notebook comparing **1-DOF** runs after `video_angle_sync.py` (commit 2ae9927).
- **Reads**, from each run folder in `JOINT_TESTS_DIR` listed in `RESULTS`: `force_angle.csv`, `joint_angles.csv`, `sync_summary.csv`.
- **Optional legend names:** `LABELS`.
- **Phases:** added from `motor_stopped`, per position:
  - `outbound`: before the first True;
  - `hold`: True;
  - `return`: after the last True.

Each plotting cell has its own settings at the top. With `SAVE_FIGURES = True`, figures are saved one file per figure in `FIGURES_DIR/<plot type>/` (default `analysis_figures/`, not git-ignored).

### 13.2 Force conversion (cell 3)

Bench with the **force sensor module** (picture: `docs/force_module.jpg`): the string is deflected by the load cell, at angle theta on each side.
- `F_L [N] = raw_value / LOAD_CELL_CONVERSION / 1000 * GRAVITY`, with `LOAD_CELL_CONVERSION = -700` raw per **gram** (user's calibration) and `GRAVITY = 9.81`.
- `F_T [N] = F_L / (2 cos STRING_ANGLE_DEG)`, with `STRING_ANGLE_DEG = 80`, so F_T ≈ 2.88 x F_L.

Written in each run folder (the originals are not modified, and these files are rewritten at each run of the cell):
- `force_angle_converted.csv`: all columns of `force_angle.csv` + `load_cell_force_FL_N` + `string_force_FT_N`;
- `force_conversion.json`: the parameters used.

A summary table is shown per result and position: max angle, median hold angle, max F_L / F_T, sync method and offset, frames OK %. **All plots use F_T.**

### 13.3 Plots

| Cell | Plot | Main settings |
|---|---|---|
| Sync check | force and angle vs time (twin y-axes), hold shaded, return events; one figure per result and position | `SYNC_RESULTS`, `SYNC_FORCE_MARKERS`, `SYNC_SHADE_HOLD`, `SYNC_SHOW_EVENTS` |
| Angle vs force | one figure per result; colour = position, line style = phase (`PHASE_STYLE`) | `AF_RESULTS`, `AF_PHASES`, `AF_POSITIONS`, `AF_ONE_FIGURE_PER_POSITION` |
| Comparison | several results on one figure; colour = result | `COMPARISON_PLOTS`: list of dicts `title`, `results` (folder name or `("folder", [positions])`), `phases` |
| Force needed to reach an angle | for each target angle, the force at the first sample reaching it (outbound + hold) | `FORCE_AT_ANGLE_PLOTS`, `DEFAULT_TARGET_ANGLES_DEG`, `REACH_METHOD` (`"closest"` / `"interpolate"`), `POSITION_MODE` (`"mean"` with min-max error bars / `"separate"`), `DODGE_DEG`, `CONNECT_POINTS`, `SHOW_TABLES` |

- `ANGLE_ON_X = True`: angle on x, force on y, in the angle/force plots.
- In "force needed": o = reached; x = never reached, drawn at the max force applied.
- The load cell gives ~4.5 values/s, so two consecutive samples can be a few degrees apart: check `angle_used_deg` in the tables.

### 13.4 Status

- Default `RESULTS`: `2026-11-18_13-54-01` and `2026-11-30_16-42-26`. `force_angle_converted.csv` exists in both, so the conversion cell has been run on them.
- The notebook is saved without outputs.
- Since 2026-12-30 the figure titles have no second line in brackets, and chosen positions are written `position x` (user's choice, see 14.10).
- It does **not** read the outputs of `limit_test.py` or the `_homography` files (unless `OUTPUT_SUFFIX = ""`).

### 13.5 1-DOF plots in `analysis/1Dof/` and manual data corrections (2026-12-30)

**Data:** the 12 runs of `joint_tests/1Dof/` (`1Dof_L05_R05` to `1Dof_L15_R20`), with the force conversion of 13.2 (-700 raw/g, 80°).

**Plots:** 26 PNG files, all directly in `analysis/1Dof/` (no sub-folders):

| Plots | File name |
|---|---|
| 12 angle vs force, one per run | `<run>_angle_force.png` |
| 7 comparisons, angle vs force | `<block>_angle_force.png`, e.g. `L05_joints_comparison_angle_force.png` |
| 7 comparisons, force needed to reach an angle | `<block>_force_to_reach_angle.png` |

- The comparison blocks (L05, L10, L15, R05, R10, R15, R20) come from `comparison.txt` at the repo root: a `#` title line, then one run name per line. The file lists all the comparisons made so far: these 7 blocks first, then the 3 blocks of the 1st Dof (13.6) and the 4 blocks of the 2nd Dof (14.10).
- Claude made them with a temporary script (**not in the repo**) that ran the notebook's own code with the settings it had that day. Only the titles and file names differ. The notebook was not changed.
- Settings used: individual plots with outbound + hold + return; both comparison types with **outbound only** (`"phases": ["outbound"]`, `REACH_PHASES = ["outbound"]`); `REACH_METHOD = "interpolate"`, `POSITION_MODE = "mean"`, `DODGE_DEG = 0.0`, targets 2 to 50° every 2°.
- Reading them: colours repeat after position 10 (tab10). At the highest angles, the mean rests on only one or a few positions. `1Dof_L10_R20` never reaches 50° (drawn as x).

**Sync corrections (4 positions).** Found because their curves or offsets did not match the other positions of the run (usual offset about 1.4 to 1.5 s):

| Run | Position | Old offset (s) | New offset (s) | Return start (video frame) | Cause |
|---|---|---|---|---|---|
| `1Dof_L05_R15` | 19 | -0.637 | 1.406 | 494 | a ~1° tracking jitter during the hold was taken for the return |
| `1Dof_L15_R05` | 14 | 1.100 | 1.485 | 440 | return not detected, default `EXPECTED_VIDEO_DELAY_S` used |
| `1Dof_L15_R05` | 15 | 1.100 | 1.580 | 449 | same |
| `1Dof_L15_R15` | 14 | 1.007 | 1.488 | 440 | a ~0.6° angle jump during the hold was taken for the return |

- The return start was read from the angle in `joint_angles.csv`, then checked against the timing of the other positions. Expect an uncertainty of about 0.1 s, similar to the normal spread between positions.
- Only the rows of these positions were changed, in `force_angle.csv` and `force_angle_converted.csv` (video time, frame, angle, tracking flag) and in `sync_summary.csv` (`method` = `manual (return start read at frame N)`). The forces are unchanged.
- Not corrected: position 1 of `1Dof_L10_R10`, `1Dof_L10_R20`, `1Dof_L15_R15` and `1Dof_L15_R20` also uses the default 1.1 s delay (return not detected).

**Rejected frames accepted (`1Dof_L15_R05`, positions 14 and 15).** 276 and 255 frames near the top of the movement and in the hold had `tracking_ok = False`, so the angle was interpolated across long gaps (position 14 held at ~38.5° instead of ~40.5°).
- Their correlation is 0.50 to 0.60. The run seems to have been processed with a limit of 0.6 (**unverified**; `ECC_MIN_CORRELATION` in `video_angle_sync.py` is now 0.4). Their angle is as smooth as in the accepted frames (at most ~0.6° between frames).
- `angle_deg` was recomputed with all the frames, in `force_angle.csv` and `force_angle_converted.csv` only. `frame_tracking_ok` still says `False` for these frames, and `joint_angles.csv` is unchanged.
- Positions 13, 16, 17 and 18 of that run also have rejected frames. They were left as they are (effect below 0.5°).

**Caution:**
- **Running `video_angle_sync.py` again on these three runs overwrites the corrections**; they must then be checked and redone. Running the notebook is safe: it only rewrites the converted files from `force_angle.csv`.
- `sync_position_N.png` of the four positions was redrawn with the corrected sync; `video_N_tracked.mp4` still shows the old one.
- `joint_tests/` is not in git. The corrected CSVs are versioned through their copies in `analysis/1Dof_raw/`; the original (uncorrected) values are not versioned.

### 13.6 1st Dof plots of the 2-DOF joints in `analysis/2Dof_1stDof/` (2026-12-30)

**Data:** the 10 runs of `joint_tests/2Dof_1stDof/` (10 positions each, one motor and one load cell). The 1st Dof is tested like a 1-DOF joint, so the files, the force conversion (-700 raw/g, 80°) and the notebook are those of 13.1 to 13.3. The geometry is different: these results must not be compared with those of the 1Dof joints (user, 2026-12-31).

**Plots:** 16 PNG files, directly in the folder: 10 `<run>_angle_force.png`, and for each block of `comparison.txt` one `<block>_angle_force.png` and one `<block>_force_to_reach_angle.png`.

| Block | Runs (`2Dof_L15_..._1stDof`) |
|---|---|
| Symmetric center | `R20_C05`, `R20_C10`, `R20_C15`, `R20_C20`, `R20_C25` |
| Asymmetric center | `R20_C10`, `R20_CL10_CR15`, `R20_CL10_CR20`, `R20_CL10_CR25` |
| 1st Dof configs | `R20_C15`, `R25_C15`, `R30_C15` |

- Same method and settings as 13.5 (temporary script, not in the repo), except the **targets: 2 to 30° every 2°**. 30° was chosen among 30 / 32 / 34 because 5 of the 10 runs reach it outbound (`R20_C20` stops at 29.9°), while only `R20_CL10_CR15` reaches 32 and 34°.
- `comparison.txt` spells it "Assymetric"; the titles and file names use "Asymmetric".

**Data checks: no correction was needed or made.**
- Detected sync offsets are all between 1.34 and 1.67 s, and no frame was rejected by the tracking.
- The return was not detected in 7 low positions, which use the default 1.1 s delay: position 1 of `R20_C05`, `R20_C10`, `R20_CL10_CR20`, `R20_CL10_CR25` and `R30_C15`, and position 2 of `R20_C05` and `R20_C10`. They stay below 2° and about 1 N, so the effect is negligible.

**Reading the plots:**
- `R20_C05` and `R20_C10` seem to start with more string slack: the joint starts bending about 1 s later than in most other runs, and position 1 does not bend it (0 N, the joint only wobbles by less than 1°). This probably explains at least part of why they stop at about 27°, so 27° should not be read as their mechanical limit.
- `R30_C15` only reaches 23.5°, at about 34 N (x from 24° up). Its curves are regular, so this looks like real stiffness.
- At 28 and 30°, each mean rests on only one or two positions.

### 13.7 Sync plots in tendon force and force drop during the hold: `analysis/1Dof_raw_converted/` (2027-01-01)

**Plots (user's request):** 224 PNG files, one sub-folder per 1Dof joint, with the same names as in `analysis/1Dof_raw/` (`sync_position_N.png`). They show the same data, with `raw_value` converted to the force in the tendon F_T (13.2).
- **Look chosen by the user** (from a picture with two panels), with both curves on a single graph: tendon force in N in red on the left axis, bending angle in ° in blue on the right axis, hold in gray, names of the phases, largest force and force at the end of the hold written on the curve. No title.
- **The 0.25 s delay of 16.2 is not applied**, as in the original sync plots. The user's picture had it (force drawn 0.25 s earlier). Asked about it, the user said that there is no need to change the plots.
- Angle: frames with `tracking_ok = True`, except positions 14 and 15 of `1Dof_L15_R05`, which use all the frames (13.5).
- **Script:** `convert_sync_plots.py` in the same folder (about 15 s, settings at the top). It reads `force_test.csv`, `joint_angles.csv` and `sync_summary.csv` in `analysis/1Dof_raw/`. It chooses the scales of both axes so that the force stays below the angle and its labels stay readable. The force conversion is written again at its top: change it too if the calibration changes.
- Checked by Claude by reading the curves back from the 224 images. The labels touch a curve in one plot only: `1Dof_L15_R20` position 1, where the angle is mostly noise.

**Force drop during the hold (user's request):** the document is `force_drop_during_hold.md` in the same folder, with one figure (`force_drop_during_hold.png`) and the drop of each pull.
- **Script:** `force_drop_during_hold.py` in the same folder (a few seconds). It prints all the numbers and tables of the document and draws the figure, but does not change the `.md` file: update it by hand if the data change. It imports `convert_sync_plots.py` and reads `analysis/1Dof_raw/` and `joint_tests/General_tests/` (not in git). Without these tests, it only prints the numbers of the 12 joints.
- **Definition:** 100 x (F_start - F_end) / F_start. F_start is the largest force of the pull, F_end the last force with `motor_stopped = True`. Not used: `L15_R20` position 1 (the joint barely bends), so 223 pulls.
- **Value:** 23 % on average, 19 to 29 % for 9 pulls out of 10. After 15 s, about 77 % of the largest force is left. Of these 23 points, 10 are lost in the first second and 2 in the last 5 s.
- **Main effect, how the joint is pulled:** 30 % in position 1, 27 % in positions 2 and 3, 21 to 23 % from position 4 on. The force built just before the hold falls the fastest, so a short pull loses more.
- **Force:** no clear effect of its own. In position 5, it goes from 0.48 to 10.9 N depending on the joint, and the drop only from 21 to 24 %.
- **Geometry:** small effect, about 1.4 points less for each cell added (24 % for `L05_R05`, 21 % for `L15_R20`). It cannot be separated from the force, because joints with more cells need more force.
- **Cause (user, 2027-01-01): most of the relaxation comes from the joint itself and the string pulling it.** The document says "probably", because the share of each is not known. Two observations support it:
  - The angle stays constant during the hold, so the joint itself needs less force to keep its angle.
  - With a rigid part instead of a joint, the force still falls by 26 % in 10 s.
- **Limits:** the pulls are always made from the smallest to the largest, so angle, duration and number of earlier pulls increase together. Only one test with a rigid part. Only valid for a hold of 15 s.
- **Not done:** the same calculation for the 2Dof joints.

**Tests used from `joint_tests/General_tests/`** (one pull each; its `notes.txt` describes the `L10_R20` tests, but not the rigid part):

| Test | Difference with the usual test | Force drop |
|---|---|---|
| `1Dof_L10_R20_ref` | none (motor at -400°) | 23.6 % |
| `1Dof_L10_R20_test2` / `test3` / `test4` / `test5` | motor speed and acceleration 5 / 15 / 20 / 25 instead of 10, same angle (about 40°) and force (23 to 25 N) | 17.8 / 24.1 / 24.3 / 26.3 % |
| `Rigid_part_test` | rigid part instead of a joint, hold of 10 s | 26.4 % |

The others were not used: `test1` and `test7` (hold of 1 s), `test6` (motor boost).

## 14. Two motors, three load cells: `force_test2.py` and `ReadLoadCell2.ino`

**Name:** the script was written as `force_test_2.py`. On 2026-12-16 the user renamed it `force_test2.py` (and `results_analysis_2.ipynb` to `results_analysis2.ipynb`). This followed a mix-up about a separate single-direction force test, which the user then deleted. Only the file name changed: the output CSV is still `force_test_2.csv` (`OUTPUT_CSV`), so `video_angle_sync2.py`, `video_angle_sync_homography2.py` and the notebook still read the runs as before. The docstrings, comments and messages of those scripts, of `limit_test2.py` and of `ReadLoadCell2.ino` were updated to the new name the same day (text only, no code change).

Written on 2026-12-15 at the user's request. Only tested by Claude against simulated motors and a simulated Arduino (camera off); the sketch was not compiled by Claude (no Arduino toolchain on the PC used). Since then the user has run it on the hardware (e.g. the 13 runs of `joint_tests/2Dof_2ndDof`, 2026-12-20 / 21, see 14.8).

### 14.1 Hardware assumptions

- Two HLS servos daisy-chained on `MOTOR_PORT`, IDs `MOTOR1_ID = 1`, `MOTOR2_ID = 2`. **Motor 1** moves the joint in one direction; **motor 2** in two directions (positive and negative targets). Each motor has its own speed, acceleration and torque (`MOTOR1_SPEED`, `MOTOR1_ACC`, `MOTOR1_TORQUE`, `MOTOR2_...`; split at the user's request on 2026-12-15). The stall detection settings are shared. `move_motors` takes `{motor number: steps}` and looks up the ID and settings itself.
- Three HX711s on one Arduino, each with its **own DOUT and SCK pins**: 49 / 48, 41 / 40 and 33 / 32 for the load cells 1, 2 and 3 (values of the user's wiring).
- Each string has its own force module: load cell 1 = left string, 2 = middle string (1st Dof), 3 = right string. Motor 2 pulls the left or the right string, depending on its direction of rotation (picture: `docs/test_bench.jpg`).

### 14.2 `ReadLoadCell2/ReadLoadCell2.ino`

- In its own folder (the Arduino IDE needs folder name = sketch name).
- Non-blocking: when an HX711 is ready, one reading is added to its sum; after `NUM_AVERAGE = 20` readings, `sum / 20 - offset` is sent (same as `get_value(20)` of the current `ReadLoadCell.ino`, which the user changed from `get_value(5)` + `delay(100)` to `get_value(20)` + `delay(10)`). The load cells do not wait for each other.
- `SEND_MODE`:
  - `SEND_EACH` (default): `Value <n>: <raw>` as soon as load cell n has a value;
  - `SEND_ALL`: `Values: <raw1> <raw2> <raw3>` once every load cell has a new value. If one load cell is missing, nothing at all is sent.
- `T` = tare of all the load cells (`TARE_READINGS = 10`), then `TARE_DONE`. A load cell that does not answer within 1 s is skipped, so `TARE_DONE` always comes. `HX711 <n> not found. Check wiring.` is printed at most once per second per missing load cell.

### 14.3 Positions (`force_test2.py`)

A position = one target per motor, in degrees from that motor's origin (`ORIGIN1_POS_STEPS`, `ORIGIN2_POS_STEPS`; None = position at launch).
- `CONTROL_METHOD = "list"`: `LIST_MOTOR1_DEG[k]`, `LIST_MOTOR2_DEG[k]` (same length).
- `CONTROL_METHOD = "grid"`:
  - `HOLDING_MOTOR` (default 1) holds a target while the other motor (sweeping motor, default 2) goes through all its positions; then it goes one step further.
  - **Full grid** (user's choice): every combination except both at the origin, so each motor alone is measured too. Example (motor 1: 2 x -30°, motor 2: 1 per side x 20°): (0,+20) (0,-20) (-30,0) (-30,+20) (-30,-20) (-60,0) (-60,+20) (-60,-20).
  - Motor 1: `MOTOR1_NUM_POSITIONS`, `MOTOR1_ANGLE_STEP_DEG`. Motor 2, symmetric: `MOTOR2_NUM_POSITIONS_PER_SIDE`, `MOTOR2_ANGLE_STEP_DEG` (size only), `MOTOR2_SIDE_ORDER` (`"one_side_then_other"` / `"alternate"`), `MOTOR2_FIRST_SIDE` (`"positive"` / `"negative"`). 0 positions = that motor stays at its origin. For asymmetric motor 2 positions, the user uses the list method.

### 14.4 Sequence per position (user's choice)

Both motors start and end every position at their origin, and the tare is done there, like `force_test.py`:
- `MOVE_MODE = "one_at_a_time"` (default): `HOLDING_MOTOR` goes out first, then the other motor; hold `MEASURE_DURATION_S`; the other motor comes back first and `HOLDING_MOTOR` last. Also used for the order in the list method.
- `MOVE_MODE = "together"`: both go out together and come back together. The two `WritePosEx` commands are sent one after the other, ~1 ms apart. The SDK's `SyncWritePosEx` / `RegWritePosEx` + `RegAction` are not used.
- A motor whose target is its origin does not move.
- Then, as in `force_test.py`: stop recording, write the CSV + `video_n.mp4`, `ORIGIN_WAIT_S`, tare.

Start-up check: after the first tare, every load cell must send a value within `LOADCELL_CHECK_S = 5` s. Otherwise the script stops (`REQUIRE_ALL_LOAD_CELLS = True`) or warns. After each position it prints the number of values per load cell.

### 14.5 Output

Folder `YYYY-MM-DD_HH-MM-SS/` with `force_test_2.csv` (long format, one row per load cell value, the load cells mixed in time order) and `video_n.mp4`:

```
position_number,motor1_target_deg,motor2_target_deg,load_cell,raw_value,motor_stopped,phase,time_s
```

- `phase`: `out_motor1` / `out_motor2` / `out_both`, `hold`, `back_motor2` / `back_motor1` / `back_both`.
- `motor_stopped` = True only in `hold`, so the True -> False transition still marks the start of the return.
- `time_s`: since the first value of the position, whatever its load cell. In `SEND_ALL` format, the values of one line share it.

**Not compatible** with `video_angle_sync.py` / `results_analysis.ipynb`. They expect `force_test.csv` with one load cell and no `load_cell` column. The videos are post-processed by `video_angle_sync2.py` / `video_angle_sync_homography2.py` (14.6), then analysed in `results_analysis2.ipynb` (14.7).

### 14.6 Post-processing: `video_angle_sync2.py` and `video_angle_sync_homography2.py`

Written on 2026-12-15 at the user's request. Copies of `video_angle_sync.py` (section 10) and of the 1-motor homography script (deleted since then, section 12): **the angle measurement and the video-side detection are unchanged** (the user said not to focus on them, and that positive and negative angles are already handled). Same usage: `python video_angle_sync2.py <run_folder>`. Changes:
- **Input:** `FORCE_CSV_NAME = "force_test_2.csv"`. The script stops with a clear message if a column of `force_test2.py` is missing (e.g. an old `force_test.csv`). The samples of a position, all load cells mixed, are sorted by `time_s`. The load cells are found in the CSV (no constant).
- **Force-side sync event, `SYNC_FORCE_EVENT`:**
  - `"motor2_back"` (default): first sample of phase `back_motor2` or `back_both`.
  - `"motor1_back"`: the same for motor 1.
  - `"end_of_hold"`: `motor_stopped` True -> False (= the originals).
  - If the chosen motor has no back phase at a position (its target = origin), the end of the hold is used, and `force_event` says so.
  - `FORCE_EVENT_TIME` (midpoint / last_true / first_false) now means the last sample before / first sample after the change, whatever their load cell.
  - **Why:** with `MOVE_MODE = "one_at_a_time"`, the motors come back one after the other. If the camera follows the joint moved by the motor that comes back second, `end_of_hold` matches the video with the wrong motor. The detection is still accepted inside the ±3 s prior window, so the error is silent. Synthetic test: offset 2.575 s instead of 1.05 s.
  - **Confirmed by the user (2026-12-15):** the in-plane angle seen by the camera is moved by **motor 2** (the motor bending in 2 directions), so the default `motor2_back` is the right setting. With the default `force_test2.py` settings (`HOLDING_MOTOR = 1`, motor 2 back first), `motor2_back` and `end_of_hold` give the same result.
- **Outputs:** same names as the originals (`joint_angles.csv`, `force_angle.csv`, `sync_summary.csv`; `_homography` suffix for the homography version). They do not collide, because a `force_test2.py` run folder has no `force_test.csv`.
  - `force_angle.csv`: all columns of `force_test_2.csv` + the video columns, one row per load cell value.
  - `sync_summary.csv`: extra columns `motor1_target_deg`, `motor2_target_deg`, `force_event`.
  - **Caution:** `results_analysis.ipynb` pointed at such a folder would mix the load cells. Use `results_analysis2.ipynb` (14.7).
- **Plots:** `sync_position_n.png` has every load cell on the same y axis (raw values, one colour each, `LOAD_CELL_COLORS`), hold values as dots, the angle on the right axis, and the force and video event lines. The title is `Position n: motor 1 X deg, motor 2 Y deg` on the first line; offset / method (homography: + bend direction and motion model) on the second.
- **Tracking videos:** line 1 = position + motor targets; line 2 = frame / time / angle. The homography version adds the status line, and `RETURN START` moved down.
- **Testing status:** tested by Claude only on a synthetic run: 3 positions, 3 load cells at 4 values/s each, staggered; the angle follows motor 2 only; the second position uses the order of `HOLDING_MOTOR = 2`. Results:
  - Both scripts found the offset (true 1.05 s, found 1.075 s).
  - The motor 1-only position fell back to the expected delay, as intended.
  - Since then run on real videos: see the next point and 14.8.
- **Outline precision, `MASK_DILATE_PX` 4 -> 12 (2026-12-21):** in run `2026-12-21_15-00-05`, tracking failed most of the time.
  - New scene: white paper background (no checkerboard), the moving part is a solid black trapezoid (rigid piece, about x 265–402, y 172–230 in video_1) with no texture inside, and motor 2 goes up to ±400° (joint up to ~34°). The videos are at 16.6 fps.
  - Claude tested the tracker on videos 1, 2, 11, 19 and 20 with the same outline moved inward or outward. With a 4 px margin, an outline 4–6 px **inside** the black piece fails: euclidean version, video 1 at 1 % of frames OK and video 20 at 7 %. The homography version is worse: 100 % of frames still "OK", but the angle jumps by up to 9° between frames, so the error is silent. Outlines on the edge, up to 25 px outside it, or including the lattice all gave the same angles within ~0.4°.
  - With `MASK_DILATE_PX = 12`, outlines from 10 px inside to 6 px outside all tracked 100 % of frames, and their angles agreed within 0.15° (euclidean) and 0.1° (homography). Set to 12 in `video_angle_sync2.py`, `video_angle_sync_homography2.py` and `limit_test2.py` only (not in the 1-motor scripts, which were used with a checkerboard background, where a wide band of static background can pull the tracking).
  - Advice for clicking: stay on the rigid black piece, and rather a little outside its edge (on the white) than inside.

### 14.7 Analysis notebook: `results_analysis2.ipynb`

Written on 2026-12-16 at the user's request ("quick first iteration"). Built from `results_analysis.ipynb` (section 13). It keeps that notebook's look, helper names and settings style. Adapted on 2026-12-30 to the 64-position runs of `joint_tests/2Dof_2ndDof` (this section describes that version). Since then it is saved **with** its outputs.

- **Input:** `force_angle.csv` + `sync_summary.csv` (from `video_angle_sync2.py`) or `force_angle_homography.csv` + `sync_summary_homography.csv` (from `video_angle_sync_homography2.py`, same columns + `bend_direction`). Found automatically in each folder by `find_outputs` (`OUTPUT_VERSIONS`), with no setting; this replaced `OUTPUT_SUFFIX` on 2026-12-16. If a folder has both versions, the one with the most recent `force_angle` file is used. The file and script read are printed for each result. If a column from `force_test_2.csv` is missing, the result is skipped with a message.
- **Results:** `JOINT_TESTS_DIR = Path("joint_tests/2Dof_2ndDof")` and `RESULTS` = `2Dof_L15_R20_C15_2ndDof` and `2Dof_L15_R20_C20_2ndDof` ("for now", user's choice), shown as `L15_R20_C15` / `L15_R20_C20` through `LABELS`. To use another run, add its name in `RESULTS` and in the series of `FORCE_AT_ANGLE_PLOTS`. The angles of the C20 run include a zero correction (14.9).
  - The first runs, test1, test2 (from `video_angle_sync2.py`) and test3 (from `video_angle_sync_homography2.py`, 14 positions, motor 1 also moves), are now in `joint_tests/General_tests/temp/`.
- **Phases:** `phase` from `force_test2.py` is kept as `motor_phase`. It is grouped into `phase` = outbound (`out_*`), hold, or return (`back_*`) through `PHASE_GROUPS`.
- **Bend side:** `hold_angle` = median angle of the hold, per position. Plot settings accept `"positive"` / `"negative"` as positions, meaning a hold angle beyond ±`BEND_SIDE_MIN_DEG` (0.5). A position with motor 2 at 0 can be counted on a side this way (e.g. C20 position 13, seen in a legend). It has no effect on the points, because it never reaches the first target (2°).
- **Force conversion:** same formulas as section 13.2, with one value per load cell: `LOAD_CELL_CONVERSION = {1: -715, 2: -700, 3: -730}` raw per g (set by the user on 2026-12-16; it was -700 for all three at first) and `STRING_ANGLE_DEG = {1: 80, 2: 80, 3: 80}` (the 1-DOF bench value; the notebook still has a comment asking to check the values for each load cell of the 2-motor bench).
  - `FORCE_TO_PLOT` = `"string"` (F_T) or `"load_cell"` (F_L).
  - A raw option was dropped: raw values are negative under tension, so "max force applied" would be wrong.
  - Written in each run folder since 2026-12-30 (user's request), as in section 13.2: `force_angle_converted.csv` (all columns of the source CSV + `load_cell_force_FL_N` + `string_force_FT_N`) and `force_conversion.json` (the parameters used, per load cell). The source is `force_angle.csv` or `force_angle_homography.csv`, whichever `find_outputs` selected; the output name is the same in both cases and `source_csv` in the JSON says which one was used.
  - Summary table: one row per position, with the targets, hold angle, max force of each load cell and sync method.
- **Plot 1, angle vs force (one figure per result), redone on 2026-12-30 at the user's request:** the goal is to study the 2nd Dof. Each figure has **one plot per motor 1 target** of the run (5 for C15 and C20: 0, -45, -90, -135, -180), and the values of load cell 2 (motor 1) are not drawn.
  - Motor 1 targets: `AF_MOTOR1_TARGETS` (`None` = all those of the run, or a list). `AF_ONE_FIGURE_PER_MOTOR1 = True` gives one separate figure per target instead of one figure per result. Layout: `AF_COLUMNS` (2), `AF_PLOT_SIZE`.
  - Load cells: `AF_SERIES = [(1, "positive"), (3, "negative")]`, i.e. on each side only the load cell that pulls.
  - Positions with motor 2 at 0 (13, 26, 39, 52) are left out: load cells 1 and 3 do not pull there, so it would only be a point at 0 N.
  - Encoding: colour = phase (`PHASE_STYLE`): outbound blue with dots, hold thick grey, return orange. The position number (`position x`, `position_number` of the CSV) is written at the maximum force of each curve; it was the motor 2 target until the titles were simplified (see "Titles and labels" below). Outbound and return include the movement of motor 1 alone, where load cells 1 and 3 stay at about 0 N.
  - `AF_SAME_AXES = True`: same axis limits in all the plots of all the results, to compare them (`False`: only in the plots of one result). Other filters: `AF_RESULTS`, `AF_PHASES`.
  - Before: colour = position and line style = load cell, unreadable with 64 positions. Then, for a short time, only the positions with motor 1 at 0 (`AF_MOTOR1_TARGET`, removed): the user wanted all the motor 1 targets, only without load cell 2.
  - Code: `angle_force_plots` (what to draw), `angle_force_limits`, `draw_angle_force` (one plot), `plot_angle_force` (one figure).
- **Plot 2, force needed to reach an angle:** same algorithm as section 13.3 (`force_to_reach`, closest / interpolate, mean / separate, x = not reached, `DODGE_DEG`), with these changes:
  - Each series is `(result, load cell, positions)`, and only that load cell's values are used.
  - `USE_ABS_ANGLE = True` compares |angle| with the target, so both bend sides share one axis.
  - Plot defined now: "L15_R20: C15 vs C20", with load cell 1 on the "positive" positions and load cell 3 on the "negative" positions of each run (4 series). Targets: 2 to 28° every 2° (C15 reaches 28° everywhere, C20 stops at 22-24°).
  - **Split by motor 1 (added 2026-12-16, user's request):** with `SPLIT_BY_MOTOR1 = True` (default), the positions of each series are grouped by their motor 1 target.
    - One figure per motor 1 target, sorted by |value|, then **one comparison figure per load cell** with all the motor 1 targets. For C15 vs C20: 5 + 2 figures. Before 2026-12-30 there was a single comparison figure for all the load cells, whose legend hid the curves.
    - Comparison encoding: the series colour (tab10 by entry index) is shaded from light (motor 1 closest to 0, 50 % white mixed in) to full colour (furthest), and `MOTOR1_LINE_STYLES` gives one line style per motor 1 target (5 defined). Legend outside the axes, with short labels (`L15_R20_C15, 1st Dof position 2`).
    - If there is only one motor 1 value (test1 / test2), there is no comparison figure. Tables (`SHOW_TABLES`) are printed for the per-motor-1 figures only.
    - `False` = one figure with all the positions, as before.
    - Code: `resolve_series` (checks the entries, prints SKIPPED once), `build_series(entries, targets, mode, motor1)`, `shade`, `draw_force_at_angle`, `plot_force_at_angle`. The legend uses proxy handles (marker + line style). A plot with no valid series prints "nothing to plot" instead of drawing an empty figure.
- **Titles and labels (2026-12-30, user's choice, same as the figures of 14.10):** no brackets, "load cell x" or motor angles.
  - A load cell is called "positive side" / "negative side" through `SIDE_OF_LOAD_CELL = {1: "positive", 3: "negative"}` (settings cell). If the chosen positions are not all on the side it pulls, or for load cell 2, its own name is used instead, so that the legend stays correct (`series_name`).
  - Motor 1 targets are called `1st Dof position 1, 2, 3, ...`, from 0 to the furthest, counted over **all the loaded results** (`dof1_targets`, `dof1_name`). The list is printed when the results are loaded. A run or comparison with a single motor 1 target has no such title.
  - The file names (`SAVE_FIGURES = True`) still contain the motor 1 target and the load cell number.
  - Only text changed: the 590 curves of the notebook are identical before and after, and so are the 156 of `results_analysis.ipynb`.
- **Findings on test1 / test2:**
  - In every position motor 1 = 0. When motor 2 > 0, load cell 1 pulls and the angle is positive; when motor 2 < 0, load cell 3 pulls and the angle is negative. Load cell 2 stays ≈ 0, probably motor 1's direction.
  - test2 goes to ±150° motor (≈ ±17° joint). Its position 1 (+30°) has a hold angle of only 1.6° (test1: 3.4°), and its sync fell back to the expected delay. Worth checking that video.
- **Settings of plot 2 on 2026-12-30:** `REACH_PHASES = ["outbound"]` (set by the user; it was outbound + hold, and a target first reached during the hold gave a force that was too low, because the force had already relaxed), `REACH_METHOD = "interpolate"`, `POSITION_MODE = "mean"`, `DODGE_DEG = 0.0`, `SHOW_TABLES = False`.
- **Known limits:** in plot 1 the curves of the same phase share one colour; where they overlap, only the position label at the end tells them apart. The labels are not moved apart automatically: with the PLA runs, those of the largest positive angles overlap (the figures of 14.10 do not have this problem). In plot 2, the highest targets rest on a single position (no error bar).
- **Testing status:** run by Claude in the project's Jupyter kernel (from a script) on C15 and C20, with the figures checked visually. On 2026-12-30, the 280 forces of the per-motor-1 figures of plot 2 matched a separate calculation from the source CSVs, and so did the 14,268 points of plot 1 (load cell, side, phase and motor 1 target of each plot). Other settings also tested: test3, some of the motor 1 targets only, one figure per motor 1 target, angle on x, outbound only, separate positions, no split by motor 1. The first version had been tested on test1, test2 and test3.

### 14.8 Re-processing of the `joint_tests/2Dof_2ndDof` runs (2026-12-29)

**Request:** in the 13 run folders, delete the sync-script outputs wherever at least one frame has `tracking_ok = False`, then process them again with the new parameters. The user had also seen on the videos that the homography worked poorly at large out-of-plane tilt, even where the CSV looked fine.

- **Clean-up:** 10 of the 13 folders had `False` frames. All their script outputs were deleted (616 files, including `joint_roi.json`), and the raw files kept (`force_test_2.csv`, `video_n.mp4`). `2Dof_2ndDof - Backup` was byte-identical before the deletion and still holds the old outputs.
- **Not touched (0 `False`):** `L15_R25_C15`, `L15_R30_C15`, `PLA_CL15_CR45`. Their outputs are the user's own, from 2026-12-21.
- **Outlines:** the user's old ones, copied back from the backup. Nothing was re-clicked.
- **How it was run:** with the scripts' own functions and constants, one video per process (a temporary driver, not in the repository). The outputs have the same format as with `main()`. Check: with the old 4 px margin, the driver gave the same angles as the old CSVs on the 20 videos compared.

**Frames with `tracking_ok = False`** (full folder names: `2Dof_<name>_2ndDof`):

| Folder | Script / model now | Old (4 px margin) | Homography, 12 px | Now (12 px) |
|---|---|---|---|---|
| `L15_R20_C10` (64 positions) | homography2, affine | 259 | 168 | 0 |
| `L15_R20_C15` (64) | homography2, affine | 244 | 42 | 0 |
| `L15_R20_C20` (64) | homography2, affine | 108 | 0 | 0 |
| `L15_R20_C05` (12) | sync2, euclidean | 406 | - | 0 |
| `L15_R20_C25` (12) | sync2, euclidean | 4 | - | 0 |
| `L15_R20_CL10_CR15` (12) | sync2, euclidean | 511 | - | 0 |
| `L15_R20_CL10_CR20` (12) | sync2, euclidean | 1421 | - | 0 |
| `L15_R20_CL10_CR25` (12) | sync2, euclidean | 1276 | - | 0 |
| `PLA_CL20_CR40` (20) | sync2, euclidean | 3236 | - | 0 |
| `PLA_CL25_CR35` (16) | sync2, euclidean | 2322 | - | 0 |

In C10 / C15 / C20, motor 1 goes from 0 to -180° (out-of-plane tilt) and motor 2 to ±240°. In the 7 others motor 1 stays at 0, so rotation + translation is enough.

**Homography -> affine** (the only script change: `MOTION_MODEL = "affine"` in `video_angle_sync_homography2.py`, approved by the user; not committed on 2026-12-29):
- **Problem:** when the joint tilts, the top face of the piece (with a white label) comes into view.
  - With the 4 px margin, the outline jumped between the front and back edges of that face, while still marked `ok`.
  - The 12 px margin removed most of this, but at motor 1 = -180° the homography still slid down over the lattice (C10 positions 60, 62, 64: about 1.2° too large, position 62 also synchronized about 1 s off) or caught the back edge (C15 position 63: about 1.5° too high).
- **Cause:** the bottom of the outline is black on black, with no edge to hold it, so the extra freedom of the homography is not constrained.
- **Affine:** 0 bad frames on the 192 videos, hold angle jumps <= 0.1° between frames, and a tilt estimate that stays nearly the same for a given motor 1 target at strong tilt. It agrees with the 12 px homography within about 0.2° on most positions, and within about 0.7° except where the homography was wrong.
- **No ground truth:** the absolute accuracy is unknown. The slope of the piece's top edge is not a good reference: the edge is scalloped and differs by 1-2° even with motor 1 at 0.
- `CAMERA_FOCAL_LENGTH_PX` was left at None and not tested.

**Results of the 7 folders with `video_angle_sync2.py`:** correlation >= 0.96, hold angle jumps <= 0.11°, outlines checked by eye at the largest angles. Some old hold angles were wrong although marked `ok` (`CL10_CR20` position 12: -71.9° before, -27.3° now). Largest hold angles, right / left:

| Folder | Right | Left |
|---|---|---|
| `L15_R20_C05` | -38.0° | +42.9° |
| `L15_R20_C25` | -14.7° | +17.3° |
| `L15_R20_CL10_CR15` | -26.2° | +27.6° |
| `L15_R20_CL10_CR20` | -27.3° | +25.0° |
| `L15_R20_CL10_CR25` | -17.9° | +20.3° |
| `PLA_CL20_CR40` | -36.4° | +28.8° |
| `PLA_CL25_CR35` | -35.6° | +30.0° |

**Open synchronization problems (not corrected in the outputs):**
- **Real delay about 1.4 s, not 1.1 s:** the median detected offset is 1.39-1.51 s in the 13 folders, but `EXPECTED_VIDEO_DELAY_S` is still 1.1 in both scripts. The positions where the return is not detected (in-plane angle below `MIN_HOLD_ANGLE_DEG` = 2°) use 1.1 s, so they are probably about 0.3 s off: 28 positions of C10 / C15 / C20 (motor 2 at 0 or ±40° with motor 1 pulling), `PLA_CL20_CR40` position 2 and `PLA_CL15_CR45` position 1.
- **Return detected too late at the end of the stroke:** when the joint is at its limit, the string relaxes for about 0.5 s before the joint moves, and the script takes that moment as the start of the return.
  - Offsets of 1.8-2.1 s: `PLA_CL20_CR40` positions 17 and 19, `PLA_CL25_CR35` positions 11, 13 and 15, `L15_R20_C05` position 12 (milder).
  - Hold angles are not affected. While the joint moves, the angle paired with each force can be about 3-4° off, which matters for the angle vs force curves.
- **`L15_R20_C20` position 54:** offset 2.66 s, a wrong detection (hold angle 2.0°, right at the limit).
- **Fix offered by Claude, not done:** use about 1.4 s when the detected offset is far from it, in both sync scripts, and update the CSVs and plots without redoing the tracking. Only the models are corrected, for 7 pulls of `PLA_CL20_CR40` and `PLA_CL25_CR35` (user's choice, 2026-12-31, see 16.1). The comparison of 16.7 also uses the usual offset, for the 28 positions above and `C20` position 54, without changing the files.

**Residual bending:** after large pulls the joint has not fully returned when the next video starts. With `REFERENCE_MODE = "each_video"` the zero moves with it, by up to 2.6° compared with video_1 (`CL10_CR20` position 12), so those hold angles are slightly overestimated. A longer `ORIGIN_WAIT_S` would reduce it in future tests.

**Clicking an outline (advice given to the user):** 4 corners of the front face of the rigid piece, the same way in every folder. Top and sides on the edge or 2-5 px outside, not inside. Bottom about 10-15 px above the lattice (the margin also grows downwards; its exact height matters little). Avoid the lattice and the side strings. No need to re-click a folder that has 0 `False` frames.

### 14.9 Zero angle corrections: `L15_R20_C20` (+1.17°), `L15_R20_C25` and `L15_R30_C15` (+0.5°) (2026-12-30)

The first part is about C20; the other two runs are at the end of the section.

**Correction:** `+1.17°` added to every `angle_deg` of this run (all 64 positions). Decided by the user: a symmetric result with a small remaining bias is preferred to a large asymmetry that comes from the setup.

**Problem:** the joint is symmetric by design, but the positive side (load cell 1) needed about 3 N more than the negative side (load cell 3) at the same angle (22 to 28 %, at every motor 1 target). `L15_R20_C15` is symmetric within about 4 %.

**Cause:** the zero angle, not the joint. With `REFERENCE_MODE = "each_video"`, 0° is wherever the joint rests at the start of each video. In this run it rested about 1.2° to the left (positive side) of straight, so all the angles were about 1.2° too negative.

| Check | Result |
|---|---|
| Top edge of the piece vs edge of the white paper, start of video 1 | C15: 0.1° from parallel, C20: 1.17° to the left (value used) |
| Whole piece aligned between the C15 and C20 images, relative to the black holder | C20 is 1.34° further left |
| Angle shift that best superposes the two sides (forces only) | 1.07 to 1.53° for the 5 motor 1 targets |
| Same shift on the outbound and the return | yes, so not friction |
| String that is not pulled, during the hold | at least -0.11 N, so no hidden tension of the size needed (about 3 N) |
| Joints asymmetric by design (`CL10_CR15`, `CL10_CR20`, `CL10_CR25`), outbound | one side needs a constant **percentage** more force; C20 has a constant **angle shift** instead |

**Result** (outbound, mean per target angle, targets from 6°): average difference between the two sides 2.96 N -> 0.46 N (at most 1.04 N, near 22°).

**What was changed:**
- `force_angle_homography.csv`: `angle_deg` + 1.17, and a new last column `angle_zero_offset_deg` = 1.17. **Original angle = `angle_deg` - `angle_zero_offset_deg`.** If the column is there, the correction is already applied: do not add it twice.
- `force_angle_converted.csv`: rewritten from it by `results_analysis2.ipynb` (forces unchanged).
- Same files in `analysis/2Dof_2ndDof_raw/` (versioned; the original values are in the git history, commit `cf86a86`).
- **Not changed, still with the original zero:** `joint_angles_homography.csv`, `sync_summary_homography.csv` (`plateau_angle_deg`), the sync plots, the tracked videos. `bend_direction` was not recomputed either.

**Limits:**
- Expect an uncertainty of about 0.2 to 0.3° on the offset, i.e. a remaining bias of the order of 0.5 N between the two sides. The top edge alone is not a reliable reference (14.8); the value was kept because the three estimates agree.
- It is one constant for the run. The rest position also moves by about 1 to 1.5° depending on the side bent just before (C15 and C20, "Residual bending" in 14.8). This is not corrected.
- Why the joint rested off-centre is unknown. The first few degrees need almost no force, so nothing holds the joint exactly straight at rest.
- A tilted rest position does not always give an asymmetry: `L15_R20_C05` rests about 1.6° further left than C15 without this clear shift. **Do not apply an offset to another run without the same checks** (shift, not percentage; same on outbound and return; confirmed by the images).

**Caution:** running `video_angle_sync_homography2.py` again on this run overwrites the correction (and removes the column). Running the notebook is safe.

**`2Dof_L15_R20_C25_2ndDof` and `2Dof_L15_R30_C15_2ndDof`: +0.5°** (approved by the user after the checks below)
- **Same cause as C20:** both joints are symmetric by design but do not start straight. The tilt at the start of each video was measured from the piece's own left-right symmetry (half the rotation between the image and its mirror image, minus the same for the black holder), without comparing with another joint:

| Run | Start of video 1 (+ = left, positive side) | Mean of the 12 videos (motor 1 at 0) |
|---|---|---|
| C15 | -0.2° | -0.3° |
| C20 (before its correction) | +1.3° | +1.3° |
| C25 | +0.6° | +0.6° |
| R30_C15 | +1.4° | +0.9° |
| R25_C15 | -0.5° | -0.5° |

- **Other checks:** tracking confirmed by a second measurement, holder rotation at most 0.33°. Before the correction, outbound and return seemed to disagree; this was because both joints bend further on the positive side. Between positions with nearly equal hold angles, the positive side needed about 35 to 50 % more force in both directions.
- **Value:** +0.5° is a compromise between the images and the balance of the forces (outbound). The precision of the image method is about ±0.5°: R25_C15 measures -0.5° although its forces are balanced, so it was **not** corrected.
- **Result** (outbound, mean per target angle, targets from 6°, every 2°): average gap between the two sides 2.19 N -> 0.65 N for C25, 0.81 N -> 0.48 N for R30_C15.
- **Limit:** the largest remaining gaps are at the largest angles, where the negative side is now the harder one: 1.7 N at 14° for C25 (one negative position only) and 1.4 N at 20° for R30_C15. The start position of R30_C15 moved by about 2.2° during the run, so one constant cannot correct everything.
- **Files changed:** same as for C20, but the source is `force_angle.csv` (`angle_deg` + 0.5, last column `angle_zero_offset_deg` = 0.5), then `force_angle_converted.csv` and `force_conversion.json`, in the run folder and in `analysis/2Dof_2ndDof_raw/`. The 8 figures of `analysis/2Dof_2ndDof/` that use these runs with motor 1 at 0 were redone. `joint_angles.csv`, `sync_summary.csv`, the sync plots and the tracked videos keep the original zero.
- **Caution:** running `video_angle_sync2.py` again on these runs overwrites the correction.

### 14.10 2nd Dof plots in `analysis/2Dof_2ndDof/` (2026-12-30)

**Data:** the 13 runs of `joint_tests/2Dof_2ndDof/`, with the force conversion of 14.7 and the zero corrections of 14.9 (C20, C25, R30_C15). `R20_C10`, `R20_C15` and `R20_C20` have 64 positions, with 5 motor 1 targets. The 10 other runs have motor 1 at 0 only (12 positions; 16 to 20 for the PLA runs).

**Plots:** 44 PNG files in sub-folders.

| Folder | Content |
|---|---|
| `angle_force_per_run/` | 13 figures `<run>_angle_force.png`: outbound, hold and return, one curve per position. One plot per motor 1 target for C10 / C15 / C20 |
| `positive_vs_negative_per_run/` | 13 figures `<run>_positive_vs_negative.png`: force to reach each \|angle\|, one curve per side, to check the symmetry (added by Claude) |
| `Symmetric_center_comparison_2nd_Dof/` | 12 figures: `_angle_force_motor1_<target>` and `_force_to_reach_angle_motor1_<target>` for the 5 motor 1 targets, and `_motor1_effect_load_cell_1` (positive side) / `_3` (negative side) |
| `Asymmetric_center_comparison_2nd_Dof/`, `1st_Dof_configs_comparison_for_2nd_Dof/`, `Center_offset_comparison_2nd_Dof/` | 2 figures each: `_angle_force` and `_force_to_reach_angle`, motor 1 at 0 only |

The comparison blocks come from `comparison.txt`, which now has 4 blocks for the 2nd Dof:

| Block | Runs |
|---|---|
| Symmetric center | `R20_C05`, `R20_C10`, `R20_C15`, `R20_C20`, `R20_C25` |
| Asymmetric center | `R20_C10`, `R20_CL10_CR15`, `R20_CL10_CR20`, `R20_CL10_CR25` |
| 1st Dof configs for 2nd Dof | `R20_C15`, `R25_C15`, `R30_C15` |
| Center offset | `R20_C15`, `PLA_CL15_CR45`, `PLA_CL20_CR40`, `PLA_CL25_CR35` |

The three `PLA` joints have the same cells as `R20_C15`, but their center is not in the middle of the two strings (see 16.6).

The user also added ", 1st Dof" to the names of the two older center blocks, so their 4 images in `analysis/2Dof_1stDof/` (13.6) were redone with the new title and file name.

**Method:**
- Made by Claude with a temporary script (**not in the repo**) that runs the functions of `results_analysis2.ipynb`, as they were before the notebook's titles were changed. To make them again, adapt the part of the script that renames the titles.
- **Only measurements with the same motor 1 target are compared** (user's rule). So `R20_C05` and `R20_C25` only appear in the symmetric comparison with motor 1 at 0.
- Positive side = load cell 1 (motor 2 > 0), negative side = load cell 3 (motor 2 < 0). Load cell 2 and the positions with motor 2 at 0 are not drawn.
- **Difference with the notebook:** the side comes from the sign of the motor 2 target, not from the hold angle. With the hold angle, C10 position 53 (+40°, hold at -0.6°) would be on the wrong side and position 40 (hold at +0.25°) would be left out.
- All comparisons and the positive vs negative figures: **outbound only**. Force to reach an angle: interpolated, mean of the positions, bar = min to max, x = first angle not reached (at the max force applied). Targets every 2°, up to the largest angle reached by at least two runs of the block (in the per-run figures: by the run).

**Titles and labels (user's choice):** no brackets, "load cell x", "motor x" or motor angles, which confuse the reader.
- Curves are labelled `position x`, with the `position_number` of the CSV.
- Motor 1 targets are written `1st Dof position 1` to `5`. The file names keep the motor 1 target and the load cell number:

| 1st Dof position | Motor 1 target | `position_number` drawn |
|---|---|---|
| 1 | 0° | 1-12 |
| 2 | -45° | 14-25 |
| 3 | -90° | 27-38 |
| 4 | -135° | 40-51 |
| 5 | -180° | 53-64 |

- The line "(interpolate, positions: mean)" was also removed from the titles of the 10 `_force_to_reach_angle.png` figures of `analysis/1Dof/` and `analysis/2Dof_1stDof/`. Both notebooks now write the same titles and labels (14.7).

**What the plots show** (outbound, mean per target angle):
- The stiffness follows the center thickness: C05 < C10 < C15 < C20 < C25 on both sides (at 10°, positive side: 0.4, 1.1, 2.4, 7.0 and 13.3 N).
- Pulling with motor 1 mostly adds force at small angles (at 6°, positive side, motor 1 from 0 to -180°: 0.4 -> 1.6 N for C10, 0.7 -> 2.1 N for C15, 2.4 -> 5.5 N for C20). At 22° it changes little (at most about 1.2 N).
- The 1st Dof configuration also matters: R20 < R25 < R30. At 16°, R30 needs 29 % (positive side) and 16 % (negative side) more force than R25.
- In the `CL10_CRxx` joints both sides get stiffer although only CR changes: this comes from the design, each side influences the other (user).
- At large angles the `CL10_CRxx` joints are harder on the negative side, the PLA joints `CL15_CR45` and `CL20_CR40` on the positive side. This only comes from how they were named (user).

**Oddities checked with the user, not corrected:**
- **Sync offset too long in a few positions** (usual value 1.40 to 1.51 s): `PLA_CL20_CR40` 13, 15, 17, 19 (1.68 to 2.09 s), `PLA_CL25_CR35` 11, 13, 15 (1.86 to 2.04 s), `R20_C05` 12 (1.76 s), `R20_C20` 54 (2.66 s). The user considers it minor. With one offset per run, the mean forces would change by about 2 % (median), but the positive side of `PLA_CL20_CR40` and `PLA_CL25_CR35` would rise by about 18 % and 24 %: **read these two curves of the center offset comparison with care.** The models use the corrected pulls since 2026-12-31 (16.1), but the plots of this folder do not.
- **The zero moves between videos** (`REFERENCE_MODE = "each_video"`), by up to 3.3° compared with video 1 (C10), because the joint does not fully return after a large pull. Positions of the same run therefore differ (median spread 15 %). A common zero (with one sync offset per run) would bring this down to 6 % but shift the forces by about 11 %, and 24 % below 8°, mostly upwards. Not applied: less variance but a bias.
- `R25_C15` position 9: about 2.8 N at 10°, against 3.5 to 4.7 N in the other positive positions, not explained. Ignored (one position).
- C05: about 1 N or less up to 22°, while the load cells drift by up to 0.2 N. Its symmetry cannot be judged at small angles.
- C10 becomes asymmetric when motor 1 pulls (at 6° and -180°: 1.6 N against 0.8 N). Ignored at that time: probably the non-linearity of the joint or the setup. Explained on 2026-12-31 (16.7): before motor 2 pulls, the string of the 1st direction already moves this joint by about 1.5° towards the negative side. Counted from there, both sides need nearly the same force (1.5 and 1.6 N at 5° and -180°).
- The same motor 2 angle can give different joint angles on the two sides of a symmetric joint: the strings are not mounted with exactly the same length. This does not affect the angle vs force results.
- At large angles the string that is not pulled can become tight (up to 3.9 N in the PLA joints, 2.2 N in C05, 1.1 N in C10). This comes from the setup.
- The highest angles often rest on a single position (no bar).

**Checks:** the forces per angle and the comparison curves match a separate calculation from the source CSVs.

## 15. Live limit test in one direction of the 2-motor bench: `limit_test2.py`

Written on 2026-12-16. The user wrote the name as "limite_test2"; Claude named it `limit_test2.py` to match `limit_test.py`, and told the user. (A single-direction copy of `force_test.py` was also written that day after a misunderstanding. The user deleted it, so there is **no** one-direction force test; `force_test2.py` is now the 2-motor grid test of section 14.)

- **Purpose:** the same test as `limit_test.py` (section 11): sequence, live ECC angle, tangent-stiffness detection, safety stops, outputs, plot, and all constants (the user said "take the same constants"). The difference: it runs in one direction of the 2-motor / 3-load-cell bench. Another direction = another run.
- **Made as:** a copy of `limit_test.py` with targeted edits (script in Claude's scratchpad, 28 replacements). Everything not listed below is identical, so a fix to `limit_test.py` must be copied here too.
- **Choosing the direction:** `DIRECTION = "left" | "right" | "middle"`. `DIRECTIONS` holds `motor_id`, `sign` and `load_cell` for each direction:

  | Direction | Motor ID | Sign | Load cell |
  |---|---|---|---|
  | right | 2 | -1 | 3 |
  | left | 2 | +1 | 1 |
  | middle | 1 | -1 | 2 |

  - This mapping comes from test1 / test2 / test3. With motor 2 at +, load cell 1 loaded; with motor 2 at -, load cell 3 loaded. Motor 1 pulls with negative angles.
  - Claude first guessed right = load cell 1 and left = load cell 3. The user swapped them in the file (seen on 2026-12-16), so the table above is the user's choice.
- **Globals set at start:** `apply_direction()` (called after `check_settings()` at the start of `main`) sets the globals `MOTOR_ID`, `LOAD_CELL` and `TRAVEL_DEG`. The motor helpers use `MOTOR_ID`, as in `limit_test.py`.
- **Travel:** `MOTOR_TRAVEL_DEG = 800.0`; only its size is used, and the sign comes from the direction (in `limit_test.py` it was -800 with the sign giving the direction).
- **Settings checks:** `check_settings` also checks `DIRECTION` and its table entry, and `LOADCELL_CHECK_S`.
- **Motors:** only the motor of the direction gets commands (torque enable, origin = its current position, moves). The other motor gets no command at all.
- **Load cell:**
  - Parses both `ReadLoadCell2.ino` formats with `parse_line`, as `force_test2.py` does, and `LoadCellReader` keeps only `LOAD_CELL`. `VALUE_PREFIX` was removed.
  - **Safety check (new):** after the camera warm-up and before anything moves, the chosen load cell must send a value within `LOADCELL_CHECK_S = 5` s. Otherwise `main` stops with the last Arduino line (e.g. `'Value: -3'` = old `ReadLoadCell.ino` flashed).
  - Why: in `limit_test.py`, with no load cell value, `outward_monitor` never checks `MAX_STRING_FORCE_N` (`latest()` is None), so the force safety would be silently off.
- **Force conversion (per load cell since 2026-12-16, user's request):** `LOAD_CELL_CONVERSION = {1: -715.0, 2: -700.0, 3: -730.0}` raw per g, the same values as `results_analysis2.ipynb`. `apply_direction()` sets the global `CONVERSION` = the factor of `LOAD_CELL`, which `forces_from_raw` uses.
  - `check_settings` stops if `LOAD_CELL_CONVERSION` is not a dict (e.g. the old single `-700`), if a value is 0, or if the direction's load cell has no value.
  - `CONVERSION` is printed at start (`load cell 3 (-730 raw per g)`) and written as `load_cell_conversion_raw_per_g` in `limit_summary.csv`. The negative-force warning names `LOAD_CELL_CONVERSION[n]`.
  - `STRING_ANGLE_DEG = 80` is still one value for every load cell (the notebook has one per load cell, all 80).
  - Tested by Claude in the simulation with a fake Arduino using very different factors (1: -500, 3: -1000). Right (load cell 3) and left (load cell 1) both gave k0 = 0.50 N/deg and a limit at 10 deg, as with one factor; the settings errors were also checked.
- **Outputs:**
  - Folder `YYYY-MM-DD_HH-MM-SS_limit_<direction>`. The plot title shows it, because it uses the run name.
  - `limit_summary.csv` starts with `test_direction`, `motor_id` and `load_cell`; `motor_travel_deg` is signed. `bend_direction` is still the image side ("left" / "right" of the image), which is not the same as `test_direction`.
- **Camera / middle direction:** the angle is in-plane (euclidean ECC, as `limit_test.py`). In test3, motor 1 alone changed the in-plane angle by < 0.3 deg. With the camera there, the "middle" direction gives no k0, and only the safety stops apply: `MAX_STRING_FORCE_N` 50 N, `motor_stalled`, or `travel_end` at 800 deg. This is written in the docstring; nothing in the code prevents it.
- **Testing status:** simulated end to end by Claude, with fake motors (IDs 1 and 2), a fake Arduino (both formats + old format), and a fake camera. The fake camera renders a textured part rotating about a pivot; the model has k0 = 0.5 N/deg, a limit at 10 deg, then 10x stiffer. Faster sim settings were used: speed 10, window 1.5 s.
  - right ("Value n:" format): motor ID 2 to +, only load cell 1 read; k0 = 0.498, limit detected at -10.06 deg.
  - left ("Values:" format): motor ID 2 to -, load cell 3; k0 = 0.500, limit detected at +10.00 deg.
  - middle: motor ID 1 to -, load cell 2; the angle is invisible, so there was no k0 and the motor ran to `travel_end`, as expected.
  - Old firmware: stopped before any motor command.
  - In every run, the other motor got no command.
  - Not yet run on the hardware.

## 16. Mathematical models of the joints: `analysis/mathematical_models/` (2026-12-30 and 2026-12-31)

**Goal (user):** describe the angle vs force curve of every joint with a simple model, then predict the curve of a joint that was never measured from its geometry. This section gives the decisions and the main results. The coefficients, the tables and the limits are in the `.md` files of the folders.

### 16.1 Models fitted on each joint: three solutions

41 models, for the **outbound movement only**:

- **1Dof joints:** 12 models, one per joint.
- **1st Dof of the 2Dof joints:** 10 models, one per joint.
- **2nd Dof of the 2Dof joints:** 19 models, with motor 1 at 0 only (user's request). One model for both sides of the 7 symmetric joints (`Cxx`), and one per side for the 6 asymmetric ones (`CLxx_CRxx`).

| Folder in `analysis/` | Form of the models | Correction of the delay (16.2) | Status |
|---|---|---|---|
| `mathematical_models/` | linear zones | 0.25 s | **the models to use** (user, 2026-12-31) |
| `mathematical_models_no_correction/` | linear zones | none | first solution, kept to compare |
| `mathematical_models_polynomial/` | polynomial of degree 5 | none | kept to compare |

- **Content of each folder**, with the same file names: `mathematical_models.md` (how to use the models, coefficients, limits), `model_coefficients.csv`, and 49 figures in `1Dof/`, `2Dof_1stDof/` and `2Dof_2ndDof/` (one per joint and one per block of `comparison.txt`). The figures of `mathematical_models/` show only the model and the measurements, without the first solution and without mentioning the correction (user, 2026-12-31).
- **Script:** `analysis/mathematical_models/fit_models.py` makes the three solutions. Its settings are at the top, with one entry per solution in `SOLUTIONS`.
- **Method:** the force needed to reach 1, 2, 3... deg is averaged over the positions (same calculation as in the "force to reach an angle" plots). A broken line of up to 3 straight zones is then fitted, with one stiffness (N/deg) per zone. The model with the fewest zones is kept if its RMS error is below 2.5 % and its largest error below 5 % of the largest force.
- **Result (models to use):** all the curves are non-linear, with 2 or 3 zones. The largest error is below 5 % of the largest force for 40 of the 41 models (9.5 % for the 2nd Dof of `C05`).
- **Correction of 7 pulls (user's choice, 2026-12-31), in `mathematical_models/` only:** positions 13, 15, 17 and 19 of `PLA_CL20_CR40`, and 11, 13 and 15 of `PLA_CL25_CR35` (2nd Dof, positive side).
  - Their sync offset was 0.2 to 0.6 s too long (14.8, 14.10). The usual offset of the run (1.45 s) is now used, and the angles are read again in `joint_angles.csv`. The list is `LATE_PULLS` in `fit_models.py`.
  - The positive side of these two joints needs 11 to 46 % more force between 5 and 25° than before. At 10°, the 7 pulls seemed to need only half of the force of the other pulls, and now need 0.9 to 1.0 times this force.
  - The CSV files, the plots of `analysis/2Dof_2ndDof/` and the two other solutions keep the old offsets.
  - Not corrected: four other pulls with an offset 0.2 to 0.4 s longer than usual (positions 10 and 12 of `C05`, 11 of `C10`, 12 of `C15`). Correcting them would mostly change the fitted model of `C05`, between 25 and 40° (up to 19 % more force).
- **Polynomials:** about as accurate, but their coefficients have no meaning and they must not be used outside the measured range. The linear zones are easier to read and to compare.

### 16.2 Delay of the force

- **The force values arrive late compared with the angle.** In `mathematical_models/`, the force of the time t is paired with the angle at t - 0.25 s (`delay_s` in `fit_models.py`). The CSV files are not modified, and the plots of `analysis/1Dof/`, `1Dof_raw_converted/`, `2Dof_1stDof/` and `2Dof_2ndDof/` and the two notebooks do not have this correction.
- **Signs of the delay:** at the start of the return, the joint moves back before the force drops. After the pull, the force keeps rising while the joint does not move any more. A part of the delay is certain: each force value is the mean of the last 0.22 s.
- **Effect on the models** (with the 7 pulls of 16.1): the curves move by 1.2 to 1.4° towards smaller angles. The same angle needs more force, mostly at small angles (+29 to +72 % at 5°, +7 to +12 % at 20°). The stiffness of the main zone changes by 2 to 5 % only.
- **1Dof joints: 0.25 s is final (user, 2026-12-31), never change it.** Later checks (one joint pulled at 5 speeds, shape of the curves of the slow limit tests) gave 0.4 to 0.5 s, but with 0.4 s the forces would only rise by about 3 %.
- **2Dof joints: open question.** With 0.4 s instead of 0.25 s, the forces at 5 / 10 / 20° would rise by 32 / 14 / 5 % for the 1st Dof and 25 / 12 / 5 % for the 2nd Dof. The user knows this and has not decided for these joints: the correction stays at 0.25 s. If it changes, the general models of 16.5 and 16.6 must be fitted again, and the comparison of 16.7 made again. With 0.4 s, the start angle of the 1st Dof would be 2.4° instead of 2.8° and its k1 4 % higher, and the k of the 2nd Dof 7 % higher.

### 16.3 General model of the 1Dof joints

It predicts the curve of a 1Dof joint from its number of cells only: x on the left and y on the right, counted from the center (`L10_R15`: x = 1.0, y = 1.5). The curve has two straight zones, joined at the "knee", the angle where the right cells are almost closed and the joint becomes stiffer.

| | Formula | Constants |
|---|---|---|
| Stiffness below the knee (N/deg) | `k1 = a * ((x + y)^2 - 0.5)` | a = 0.0631 |
| Angle of the knee (deg) | `knee = b * y / (y + 0.5 * x)` | b = 57.6 |
| Stiffness above the knee (N/deg) | `k2 = m * k1` | m = 4.71 (group 1), 2.35 (group 2) |

- **Two groups:** group 1 = `y < 1 and x + y < 2` (`L05_R05` and `L10_R05`), group 2 = all the other joints. It is close to the user's first guess (a small group of soft joints, and all the others). A third group does not predict new joints better.
- **Origin of the formulas:** the joint is seen as a row of springs between its two rigid parts, which gives the form of k1 and of the knee. They were compared with other solutions on joints not used for the fit: 12 formulas for k1, 9 for the knee, 7 rules for m and 10 ways to make the groups.
- **Origin of the constants:** a, b and the two m are fitted on the 12 joints together (error in angle, same weight for every joint).
- **Accuracy**, as the RMS error of the angle for a given force:

| Case | Error |
|---|---|
| Models fitted on each joint (16.1), for comparison | 0.6° |
| General model, on the 12 joints | 1.9° (largest error: 10°, above the knee) |
| Joint not used for the fit | 2.1° |
| Joint not used for the fit nor for the choice of the formulas | 2.7° |

- **Limits:** bending movement at about 5 deg/s, same cells, print and string position, at least half a cell on each side, angles up to about 50°. A new size is always larger than the measured ones (`L20`, `R25`...), and its real force above the knee is probably higher than the prediction.

**Files** in `analysis/mathematical_models/`:

| File | Content |
|---|---|
| `general_model_1Dof.md` | Written for the user's report: the model, how to use it, comparison with the fitted models, how the formulas and the values were found, checks, limits |
| `general_model_1Dof.py` | Makes the model: fit, test without each joint, figures and `general_model_1Dof.csv`. The groups (`GROUPS`) and the new joints to predict (`NEW_JOINTS`) are set at the top |
| `general_model_1Dof_study.py` | Comparison of the formulas and of the groups (tables of sections 5 and 6 of the `.md`), scheme of the springs, video frames at the knee. Takes about 1 minute and needs the videos of `joint_tests/1Dof/` |
| `1Dof_general_model/` | The 24 figures of the general model. New ones go there (the user wants them in their own subfolder) |

**Decisions and history:**

- **1Dof joints only.** The 1st Dof of the 2Dof joints got its own general model afterwards (16.5).
- **Comparison with the 2Dof joints removed (user, 2026-12-31).** The first version of `general_model_1Dof.md` compared the model with the 1st Dof of the 2Dof joints. Their geometry is different, so this comparison is not possible. The model did not change, because the 2Dof joints were never used to make it.
- **Checks done once by Claude with temporary scripts (not in the repo):** the choice of the formulas repeated without each joint, the movement of the joint measured on the videos and the complete spring model (section 7 of the `.md`), the errors in force and on each side of the knee (section 3), and the results about the slow limit tests, the start position and the delay (section 8).

### 16.4 Findings on the 1Dof joints

- **The joints do not come back completely between two positions.** From the first to the last position of a run, the start position moves by 4 to 8° in the direction of the bending, for all 12 joints. The angles are counted from the start of each pull (`REFERENCE_MODE = "each_video"`), which is the right choice here: late and early positions need the same force within about 4 %. With one zero for the whole run, the spread between positions at 10° would be 25 % instead of 5 %.
- **The point around which the joint turns** (measured on the videos) is about 0.35 * (y - x) cells from the center, on the side that has more cells.
- **The knee** comes when the outer right cells have lost about one third of their height (33 % on average in the videos, 26 to 41 % depending on the joint).
- **`L05_R20`, `L10_R15`, `L15_R15` and `L15_R20`** become much stiffer over the last 3 to 7° of their curve. The general model does not describe this.
- **`L10_R10`, `L10_R15` and `L10_R20`** are 6 to 10 % stiffer than the formula. They also stand out in the slow limit tests, so it does not come from one test session. Not explained: it could be the print, or the whole cell on the left (`L05` and `L15` end with half a cell).

### 16.5 General model of the 2Dof joints, 1st Dof

Made on 2026-12-31 as the user asked: the 1Dof model with other coefficients, plus a correction for the cells of the 2nd direction. It only covers the 1st Dof (the 2nd Dof has its own model, 16.6). It predicts the curve of a 2Dof joint pulled in its 1st direction from its numbers of cells, counted from the center:

- **1st direction:** x on the left and y on the right (`L15_R20`: x = 1.5, y = 2.0).
- **2nd direction:** cl on the left and cr on the right (`C15`: cl = cr = 1.5, `CL10_CR20`: cl = 1.0, cr = 2.0).

| | Formula | Constants |
|---|---|---|
| Start angle (deg), reached almost without force | same for all the joints | start = 2.84 |
| Stiffness from the start angle to the knee (N/deg) | `k1 = a * (x + y)^3 * (1 + cl + cr)` | a = 0.00401 |
| Angle of the knee (deg) | same for all the joints | knee = 24.5 |
| Stiffness above the knee (N/deg) | `k2 = m * k1` | m = 3.46 |

- **Main result:** the 10 measured joints follow nearly the same curve, and only its stiffness k1 changes with the cells. The factor `1 + cl + cr` is the correction for the C cells.
- **Steps from the 1Dof model** (error on the 10 joints, all the constants fitted again each time):
  1. Formulas of the 1Dof model: 2.9°.
  2. k1 multiplied by `1 + cl + cr`: 2.1°.
  3. Start angle added: 1.5°.
  4. `(x + y)^3` instead of `(x + y)^2 - 0.5`: 1.2°.
  5. Same knee for all the joints: still 1.2°, and simpler.
- **Why a factor on k1:** the C cells acting on the knee, on the start angle or as an offset on k1 give 1.8 to 1.9°. The offset is only as good as the factor with a power of 6.7 for x + y, which nothing in the geometry explains. The measurements alone cannot decide, because `R25` and `R30` were only measured with `C15`.
- **Check with the springs:** the joint is seen as springs, as for the 1Dof joints, but with its own geometry (the moving part is cut at 45° in the 1st direction, the fixed part in the 2nd one). With one constant, they give k1 within 15 % for 9 joints out of 10. They also explain the factor and a power close to 3 (2.76).
- **No groups.** The C cells do not need any. For L and R, the `.md` only says that there might be groups and that more data is needed (user's instruction, see section 9).
- **Accuracy**, as the RMS error of the angle for a given force:

| Case | Error |
|---|---|
| Models fitted on each joint (16.1), for comparison | 0.4° |
| General model, on the 10 joints | 1.2° (largest error: 2.9°, at the end of the curve of `L15_R20_C05`) |
| Joint not used for the fit | 1.3° |
| Joint not used for the fit nor for the choice of the formulas | 1.7° |

- **Limits:**
  - Only `L15` was measured, with `R20`, `R25` and `R30`. The power 3 depends mostly on `L15_R30_C15`, and the C cells were only changed with `R20`. The coefficients could change with more combinations.
  - Range: 0.5 to 2.5 cells on each side of the 2nd direction, angles up to about 30°. Above the knee, the joints were measured over less than 10°.
  - At 10°, the predicted force is 28 to 46 % too high for `L15_R20_C15` and for the three asymmetric joints. This is about 2° of angle.
- **Findings on these joints:**
  - The start position moves by 1.5 to 4.2° from the first to the last pull of a run, in the direction of the bending. For the same angle, the second half of the pulls needs less force than the first half (11 % less at 10°, 6 % less at 20°).
  - `C15` and `CL10_CR20` have the same total cl + cr (3 cells), and need the same force within 4 % from 12 to 28°. Below 12°, the asymmetric joint is softer.
  - The point around which the joint turns (measured on the videos) is close to the center: 0.16 cell to the left on average.

**Files** in `analysis/mathematical_models/`:

| File | Content |
|---|---|
| `general_model_2Dof_1stDof.md` | Written for the user's report, with the same structure as `general_model_1Dof.md` |
| `general_model_2Dof_1stDof.py` | Makes the model: fit, tests on joints not used, figures and `general_model_2Dof_1stDof.csv`. The new joints to predict (`NEW_JOINTS`) are set at the top. A new measured joint is used automatically once its folder is in `analysis/2Dof_1stDof_raw/` and its model is fitted (16.1). It imports a few tools from `general_model_1Dof.py`, but no 1Dof data |
| `general_model_2Dof_1stDof_study.py` | Comparison of the formulas and of the groups (tables of section 5 of the `.md`), values and scheme of the springs, video frames at the knee. Takes about 1 minute and needs the videos of `joint_tests/2Dof_1stDof/` |
| `2Dof_1stDof_general_model/` | The 18 figures of this model |

**Decisions and history:**

- **The geometry is confirmed by the user (2026-12-31).** Claude took it from the user's text and from the videos, and the user checked the scheme of the joint (`principle_general_model.png`).
- **Checks done once by Claude with temporary scripts (not in the repo):** the choice of the formulas repeated without each joint, the movement of the joint measured on the videos, the errors in force and on each side of the knee, and the results about the pulls and the delay (sections 3, 5.7, 7 and 8 of the `.md`).

### 16.6 General model of the 2Dof joints, 2nd Dof

Made on 2026-12-31, with motor 1 at 0 only. The user asked to start from scratch (not from the 1Dof joints or the 1st Dof) and to keep what works best: separate models for the different kinds of joints, or one model for all of them. **One single model was chosen.** It predicts the curve of each side of a 2Dof joint pulled in its 2nd direction, from:

- **1st direction:** x cells on the left and y on the right (`L15_R20`: x = 1.5, y = 2.0).
- **2nd direction:** cl cells on the left and cr on the right (`C15`: cl = cr = 1.5, `CL10_CR20`: cl = 1.0, cr = 2.0).
- **Strings:** dl and dr, the distances between the center and the left / right string, in cells. They are the same for all the joints (3.0 on both sides), except for the `PLA` ones.

**The `PLA` joints (explained by the user):** they have the same materials as the other joints, a non-deformable PLA part and a deformable TPU part. The TPU part has the same geometry as in `2Dof_L15_R20_C15`. The difference is where the center is located, and so the distance between the strings and the center. This is what their name gives:

| Joint | Left string to the center | Right string to the center |
|---|---|---|
| `PLA_CL15_CR45` | 1.5 cells | 4.5 cells |
| `PLA_CL20_CR40` | 2 cells | 4 cells |
| `PLA_CL25_CR35` | 2.5 cells | 3.5 cells |

**The model:**

| | Formula | Constants |
|---|---|---|
| Lever arm of the string that pulls (cells) | left string: `A = dl + (cr - cl) / 3`<br>right string: `A = dr - (cr - cl) / 3` | - |
| Stiffness (N/deg^1.5) | `k = a * (x + y) * (cl^2 + cr^2) * (1 + 0.1 * (cl + cr)) / A` | a = 0.0178 |
| Angle of the knee (deg) | same for all the joints | knee = 31.9 |
| Force up to the knee (N) | `F = k * angle^1.5` | - |
| Stiffness above the knee (N/deg) | `k2 = e * k` | e = 43.8 |

- **Sides:** the left string pulls on the positive side, the right string on the negative side. Both sides have the same formulas, only the lever arm changes.
- **Main result:** the 13 measured joints follow nearly the same curve on both sides, and only its stiffness k changes with the geometry.
- **Why one model:** for a joint not used for the fit, the error is 1.3° with one model (3 constants). It is also 1.3° if the symmetric, the asymmetric and the `PLA` joints have their own constants (9 constants), and 1.9° if they also have their own formulas (14 constants).
- **Steps** (error on the 13 joints, all the constants fitted again each time):
  1. Same k for all the joints: 6.4°.
  2. C cells, `cl^2 + cr^2`: 2.8°.
  3. Divided by the distance of the string that pulls: 1.8°. Only the `PLA` joints change.
  4. Lever arm A instead of this distance: 1.7°. This separates the two sides of the asymmetric joints.
  5. Small correction `1 + 0.1 * (cl + cr)`: 1.5°.
  6. L and R cells, `x + y`: 1.2°.
- **Shape of the curve:** the power 3/2 comes from the measurements only (1.46 with a free fit). The springs do not explain it.
- **Check with the springs:** the joint is seen as springs, as for the 1st Dof. They give the squares of the C cells, the small correction (0.095 instead of 0.1) and the lever arm. With two constants, they give k within 12 % on 16 of the 19 lines (one line per symmetric joint, one per side for the others).
- **L and R:** more R cells make the 2nd Dof stiffer. They act as a factor and not as an offset. How strong this effect is stays uncertain, because only `R20`, `R25` and `R30` show it.
- **No groups.** The C cells do not need any. For L and R, the `.md` only says that there might be groups and that more data is needed (user's instruction, see section 9).
- **Accuracy**, as the RMS error of the angle for a given force:

| Case | Error |
|---|---|
| Models fitted on each joint (16.1), for comparison | 0.7° |
| General model, on the 13 joints | 1.2° (largest error: 4.0°, at the end of the curve of `L15_R20_C15`) |
| Joint not used for the fit | 1.3° |
| Joint not used for the fit nor for the choice of the formulas | 1.5° |

- **Limits:**
  - Only `L15` was measured, with `R20`, `R25` and `R30`, and the last two only with `C15`. The coefficients could change with more combinations.
  - Range: 0.5 to 2.5 cells on each side of the 2nd direction, strings at 1.5 to 4.5 cells from the center, angles up to about 30° (measured up to 24° for `C20` and 17° for `C25`).
  - Above the knee: only 31 of the 700 points, on six sides. The error is about 3° there for a joint not used for the fit.
  - At 10°, the predicted force is 33 % too low to 38 % too high, which is about 2° of angle. At 20°, it is within 16 % of the fitted models.
  - Only when the 1st direction is not pulled, or a little (out-of-plane angle up to about 4°). With a stronger pull, the model does not generalize well below about 15° (16.7).
- **Findings on these joints:**
  - `L15_R20_C15` is softer than the model, by up to 4° at the end of its curve. The `PLA` joints have the same cells and follow the formula on average, so it could come from this print (not verified).
  - `PLA_CL25_CR35` needs nearly the same force on both sides. Not explained.
  - `L15_R20_C05` has a nearly straight curve up to 25°, unlike the others.
  - The point around which the joint turns (measured on the videos) moves towards the side with more cells: by 0.15, 0.26 and 0.54 cell for `CL10_CR15`, `CL10_CR20` and `CL10_CR25`. The lever arm of the model uses 0.17, 0.33 and 0.50.
  - The start position moves between -3.0 and +2.6° compared with the first pull of a run. For the same angle, the second half of the pulls needs less force than the first half (16 % less at 10°, 11 % less at 20°).

**Files** in `analysis/mathematical_models/`:

| File | Content |
|---|---|
| `general_model_2Dof_2ndDof.md` | Written for the user's report, in the same spirit as the two other ones |
| `general_model_2Dof_2ndDof.py` | Makes the model: fit, tests on joints not used, figures and `general_model_2Dof_2ndDof.csv`. The new joints to predict (`NEW_JOINTS`) are set at the top, with the distances of their strings. A new measured joint is used automatically once its folder is in `analysis/2Dof_2ndDof_raw/` and its model is fitted (16.1). Its geometry is read in its name. It imports a few tools from `general_model_1Dof.py`, but no 1Dof data |
| `general_model_2Dof_2ndDof_study.py` | Comparison of the formulas, of the groups and of the separate models (tables of sections 4 and 6 of the `.md`), values and scheme of the springs, turning point in the videos. Takes about 1 minute and needs the videos of `joint_tests/2Dof_2ndDof/` |
| `2Dof_2ndDof_general_model/` | The 22 figures of this model |

**Decisions and history:**

- **Strings at 3.0 cells** from the center on both sides for all the joints except the `PLA` ones (user, 2026-12-31).
- **The model uses the corrected pulls** (16.1). Without this correction, the error on the 13 joints is 1.35° instead of 1.19°.
- **Not compared with the slow limit tests** (user, see section 9).
- **Checks done once by Claude with temporary scripts (not in the repo):** the choice of the formulas repeated without each joint, the errors in force and on each side of the knee, and the results about the pulls and the delay (sections 3, 7, 8 and 9 of the `.md`).

### 16.7 Comparison: 2nd Dof while the 1st direction is pulled (`non linear comparison/`)

Made on 2026-12-31. The general models of 16.5 and 16.6 were made with one direction pulled at a time. The user asked to compare them with the tests of `C10`, `C15` and `C20` (all `L15_R20`) where both directions are pulled: motor 1 pulls the 1st direction and keeps it pulled, then motor 2 pulls the 2nd direction. **This is only a comparison: the models were not changed** (user). What does not generalize well must be clearly stated, as a limit of the work and for future improvements.

**General model of the 2nd Dof (16.6): it generalizes only partly.**

| 1st Dof position (motor 1 target) | 1 (0°) | 2 (-45°) | 3 (-90°) | 4 (-135°) | 5 (-180°) |
|---|---|---|---|---|---|
| Out-of-plane angle in the videos, `C10` / `C15` / `C20` | 0° | 3.6 / 3.0 / 3.0° | 7.7 / 5.9 / 7.8° | 12.1 / 9.8 / 12.1° | 16.8 / 14.4 / 15.6° |
| Error of the model up to 10° (RMS of the 6 sides) | 0.7° | 0.9° | 2.0° | 2.4° | 3.1° |
| Error of the model above 10° | 1.6° | 1.5° | 1.6° | 1.7° | 2.0° |
| Measured force / force of the model at 5° (mean) | 0.9 | 1.1 | 1.7 | 1.9 | 2.1 |
| Power of the angle that fits the curves best (mean) | 1.47 | 1.39 | 1.17 | 1.12 | 0.99 |

- **It works** in position 2, and above about 15° in all the positions (error above 15°: 1.5 to 1.8°, and 1.8° in position 1).
- **It does not generalize well** at small angles from position 3 on. The joints need more force than the model, so the predicted angle is too large. Worst case: positive side of `C10` in position 5, with 3.1 times the force of the model at 5° and an error of 5.6° at 3°. `C15` still follows the model in position 3.
- **The curve changes its shape:** the soft start disappears and the force becomes proportional to the angle (0.242 / 0.485 / 1.09 N/deg for `C10` / `C15` / `C20` in position 5). The ratio between the joints stays the same. The reason is not known. A hypothesis, not verified: the string of the 1st direction presses the two parts together.
- **The two directions are not independent,** so the two general models cannot simply be used side by side for a joint bent in both directions.
- **The string of the 1st direction also moves the 2nd Dof** before motor 2 pulls, by 0.2 to 1.5° on average towards the negative side. This explains the asymmetry of `C10` (14.10).

**Out-of-plane angle from the force of the 1st direction (general model of 16.5):**

- **At the end of the pull of motor 1,** the model is 1.8° above the videos on average: at most 2.7° in positions 2 to 4, and 4.7° in position 5 (`C10` and `C20`). For the same force, it is up to 3.5° above the tests of the 1st direction.
- **Reason:** at the end of a pull, the joint nearly stops while the force still rises. During the pull, the model is right on average (RMS error 1.7°).
- **The force must be read at the end of the pull.** During the hold, it falls by 23 to 29 % in 15 s while the joint does not move, and it changes again while motor 2 pulls.

**Out-of-plane angle in the videos:**

- `tilt_estimate_deg` cannot be used for it: 19 to 26° at the end of the pull for all the motor 1 targets from -45 to -180°, and 4 to 15° at rest.
- `out_of_plane_videos.py` uses the outline of the moving part instead. The side videos of the 1st Dof tests give the position of the part for each angle. The outline that the front camera should see is then calculated for each angle and compared with the image.
- These angles are precise to about 1.5° and probably a little too small. They are not a reference for correcting a model.
- The part does not come back completely between two pulls: in position 5, it is still bent out of the plane by 1.2 to 1.6° at the start of the pulls, compared with the first pull.

**Choices made by Claude** (the conclusion is the same without them):

- The angle of the 2nd Dof is counted from the start of each video, before both pulls. The other choice is the position just before motor 2 pulls.
- The angle of 29 pulls is read again with the usual offset of the run: the 28 positions that use 1.1 s and `C20` position 54 (14.8). This is only done in this comparison, the files are not modified.

**Files** in `analysis/mathematical_models/non linear comparison/`:

| File | Content |
|---|---|
| `non_linear_comparison.md` | Written for the user's report: results, measurement in the videos and its checks, effect of the choices, limits and future improvements. Its last section lists the checks done once by Claude with temporary scripts (not in the repo) |
| `non_linear_comparison.py` | Comparison with the two general models (about 10 s): 3 figures, `non_linear_comparison.csv` and `out_of_plane_angle.csv`. The constants of the general models are written at the top (`FIRST_MODEL`, `SECOND_MODEL`): change them if these models are fitted again |
| `out_of_plane_videos.py` | Out-of-plane angle in the videos (about 1 minute, needs the videos of `joint_tests/`): `out_of_plane_videos.csv`, which the other script reads, and `out_of_plane_videos.png` |

### 16.8 Status and next steps

- **Git:** the general models of the 1Dof joints and of the 1st Dof are in the commit `8e71ca9` (2026-12-31). The general model of the 2nd Dof and the correction of the 7 pulls (16.1) are in the commit `7efdfab` (2026-12-31). The comparison of 16.7 is in the commit `8210ca8` (2026-12-31). The folder `analysis/1Dof_raw_converted/` (13.7) is in the commit `05983a6` (2027-01-01). The `README.md`, the folders `docs/` and `CAD files/`, and the deletion of `video_angle_sync_homography.py` (section 12) came after it.
- **Without the videos:** on a fresh copy of the repo, the four model scripts, `non_linear_comparison.py` and `convert_sync_plots.py` run and give exactly the committed files. Both notebooks also run if the content of `analysis/1Dof_raw/` and `analysis/2Dof_2ndDof_raw/` is copied to `joint_tests/1Dof/` and `joint_tests/2Dof_2ndDof/` (checked on 2027-01-01).
- **To run everything again,** from the root of the repo and in this order: `fit_models.py`, `general_model_1Dof.py`, `general_model_1Dof_study.py`, `general_model_2Dof_1stDof.py`, `general_model_2Dof_1stDof_study.py`, `general_model_2Dof_2ndDof.py`, `general_model_2Dof_2ndDof_study.py`, then `out_of_plane_videos.py` and `non_linear_comparison.py` in `non linear comparison/`. They read `force_angle_converted.csv` in `analysis/*_raw/`, and `comparison.txt`. The three study scripts and `out_of_plane_videos.py` also need the videos of `joint_tests/`. They never write the `.md` files, so the tables must be updated if the values change.
- **Ideas of joints to print and measure:**
  - 1Dof: `L20_R10`. It tests the formulas outside the measured range, with moderate forces (about 30 N at 40°).
  - 2Dof: `L15_R30_C10`, to know if the effects of both directions multiply. 1st Dof: k1 = 1.10 N/deg with the model, 1.39 if the C cells are an offset. 2nd Dof: k = 0.064 N/deg^1.5 with the model, 0.078 with the springs.
  - 2Dof: `L10_R20_C15`, to know if the left cells count as much as the right ones. 1st Dof: k1 = 0.43 N/deg with the model, 0.53 with the springs, 0.68 if only the right cells count. 2nd Dof: k = 0.104 N/deg^1.5 with the model, 0.110 with the springs, 0.080 with the product `x * y`.
  - 2Dof, 2nd Dof: `L15_R20_C20` with the strings at 2.0 and 4.0 cells from the center, to know if their distance acts in the same way with other cells (k = 0.349 N/deg^1.5 on the left and 0.174 on the right with the model).
  - 2Dof, 2nd Dof: a second print of `L15_R20_C15`, to know if it is softer than the model because of its print.
- **Idea of tests on the relaxation (13.7):** more pulls with the rigid part, at several forces and durations, to separate the share of the string from the share of the joint.
- **Ideas of tests with both directions pulled (16.7):**
  - An asymmetric joint, a `PLA` joint and a joint with other L and R cells.
  - Positions of the 1st Dof between 4 and 8° of out-of-plane angle, where the model of the 2nd Dof stops working for `C10` and `C20`.
  - The 2nd direction pulled first, to know if the order matters.
  - A second camera on the side, to measure the out-of-plane angle directly, also while motor 2 pulls.
