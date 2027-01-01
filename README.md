# Gripper Semester Project

This repository is about **flexible 3D-printed joints for a robotic gripper**. Each joint has two rigid parts linked by a few flexible cells. A string pulls on the moving part and bends the joint, like a tendon in a finger. The string is called "tendon" in the report and in some pictures.

![Joints on the test bench](docs/joints_on_the_bench.png)

The idea is to build a gripper whose fingers use several of these joints. The number of cells changes the stiffness of a joint a lot, so the right joint has to be chosen for each place in the finger. To do this without printing every option, the project answers one question: **how much does a joint bend for a given force in the string?**

The repository contains:

1. **Test bench scripts.** A motor pulls the string, a load cell measures the force, and a camera films the joint.
2. **Video processing.** The bending angle is measured in every frame, then matched in time with the force.
3. **Results.** Angle vs force measurements of 25 joints, with different numbers of cells or positions of the strings.
4. **Mathematical models.** Simple formulas that predict the angle vs force curve of a joint from its number of cells, even if it was never printed.
5. **3D files** of the printed parts of the test bench.
6. **[Report](docs/Semester_project_report.pdf)** of the project (PDF): background, method, results and limits.

**Where to start:**

| You want to... | Go to |
|---|---|
| understand the project in detail | [Report](docs/Semester_project_report.pdf) |
| use the results or predict a new joint | [Results and models](#results-and-models) |
| run the analysis without any hardware | [Installation](#installation), then [Try it without hardware](#try-it-without-hardware) |
| test a joint on the bench | [Hardware](#hardware), then [Test a joint with one motor](#test-a-joint-with-one-motor) |

## The joints and their names

There are two families of joints. Their geometries are different, so their results are not compared with each other.

- **1Dof joints** bend in one direction.
- **2Dof joints** bend in two directions. The **1st Dof** has one string (in the middle). The **2nd Dof** has two strings, one to bend to the left and one to bend to the right.

The rigid parts are in PLA and the flexible cells in TPU. All the cells have the same size, 8 x 8 mm. The name of a joint gives its number of flexible cells on each side of its center, multiplied by 10:

![How the cells are counted](docs/joint_geometry.jpg)

*Left: `1Dof_L10_R15`. Right: `2Dof_L15_R20_C15`, seen in its 2nd direction. Dotted line: center of the joint. Red lines: strings.*

| In the name | Meaning | Example |
|---|---|---|
| `Lxx`, `Rxx` | cells on the left and on the right, 1st direction | `1Dof_L10_R15`: 1.0 cell on the left, 1.5 on the right |
| `Cxx` | cells on each side, 2nd direction (symmetric joint) | `2Dof_L15_R20_C15`: 1.5 cells on both sides |
| `CLxx_CRxx` | cells on the left and on the right, 2nd direction (asymmetric joint) | `2Dof_L15_R20_CL10_CR20`: 1.0 and 2.0 cells |
| `PLA_CLxx_CRxx` | **not the cells:** distance from the left and right strings to the center, in cells | `2Dof_PLA_CL20_CR40`: strings at 2.0 and 4.0 cells. The cells are those of `L15_R20_C15` |

In the 1st direction, the string is on the right side, 3.5 cells from the center, so the right cells are the ones that are compressed when it pulls. In the test videos, the joint is seen the other way round and this string is on the left. In the 2nd direction, the strings are 3 cells from the center, except for the `PLA` joints.

**Joints that were tested:**

| Family | Joints | Number |
|---|---|---|
| 1Dof | `L05`, `L10` and `L15`, each with `R05`, `R10`, `R15` and `R20` | 12 |
| 2Dof, symmetric | `L15_R20` with `C05`, `C10`, `C15`, `C20` and `C25`, then `L15_R25_C15` and `L15_R30_C15` | 7 |
| 2Dof, asymmetric | `L15_R20_CL10` with `CR15`, `CR20` and `CR25` | 3 |
| 2Dof, other positions of the strings ("shifted center" in the report), 2nd direction only | `PLA_CL15_CR45`, `PLA_CL20_CR40` and `PLA_CL25_CR35` | 3 |

The test folders of the 2Dof joints also end in `_1stDof` or `_2ndDof`, the direction that was tested.

## Results and models

One pull looks like this. The motor pulls, holds the joint for 15 s, then comes back. During the hold, the angle stays the same but the force drops, probably because the joint and the string relax. On the way back, the force is much lower than during the pull for the same angle (hysteresis).

![Force and angle during one pull](analysis/1Dof_raw_converted/1Dof_L10_R15/sync_position_13.png)

**Predict a joint from its number of cells.** There are three general models, each with its formulas, an example, Python code and its limits:

| Model | Inputs | Error of the angle for a new joint | Document |
|---|---|---|---|
| 1Dof joints | cells L and R | about 2.1°, for angles up to about 55° | [general_model_1Dof.md](analysis/mathematical_models/general_model_1Dof.md) |
| 2Dof joints, 1st Dof | cells L, R, CL and CR | about 1.3°, for angles up to about 30° | [general_model_2Dof_1stDof.md](analysis/mathematical_models/general_model_2Dof_1stDof.md) |
| 2Dof joints, 2nd Dof | cells L, R, CL and CR, distance of the strings | about 1.3°, for angles up to about 30° | [general_model_2Dof_2ndDof.md](analysis/mathematical_models/general_model_2Dof_2ndDof.md) |

The error is the RMS error for a measured joint that was not used to make the model.

![General model of the 1Dof joints](analysis/mathematical_models/1Dof_general_model/overview_general_model.png)

**Other results:**

- [mathematical_models.md](analysis/mathematical_models/mathematical_models.md): one model fitted on each measured joint. It is more accurate than the general models, but only for that joint.
- [non_linear_comparison.md](analysis/mathematical_models/non%20linear%20comparison/non_linear_comparison.md): what happens when both directions of a 2Dof joint are pulled at the same time. The general models only work partly in this case.
- [force_drop_during_hold.md](analysis/1Dof_raw_converted/force_drop_during_hold.md): how much force the 1Dof joints lose during the hold (23 % on average).
- [analysis/1Dof/](analysis/1Dof/), [analysis/2Dof_1stDof/](analysis/2Dof_1stDof/), [analysis/2Dof_2ndDof/](analysis/2Dof_2ndDof/): plots of the measurements.

**Main limits:**

- The models describe a single joint while it is pulled, in one direction at a time, at the speed of the tests and without any load on it. They do not include the force drop and the hysteresis.
- They are made for geometries close to the measured ones. For the 2Dof joints, only three combinations of L and R were measured.
- Only one sample of each joint was tested, so the difference between two prints of the same joint is not known.

## Installation

The scripts were used on Windows with Python 3.13 (NumPy 2.5, pandas 3.1, Matplotlib 3.11, OpenCV 5.1, pyserial 3.5).

```
git clone https://github.com/g-noe/Gripper-Semester-Project.git
cd Gripper-Semester-Project
conda create -n gripper-project python=3.13
conda activate gripper-project
pip install pyserial opencv-python numpy pandas matplotlib jupyter
```

- Do not install `opencv-python-headless`: some scripts open a window in which you click on the joint.
- The motor library ([scservo_sdk/](scservo_sdk/), from Feetech) is already in the repository.
- Run all the commands below from the root of the repository.

**Settings are constants at the top of each script.** There are almost no command line options: open the script, change the values, run it.

## Try it without hardware

The measurements are in the repository, so the whole analysis after the video processing can be run again. The videos are too large for git and are not included.

**Models:** these commands make the coefficients and the figures again.

```
python analysis/mathematical_models/fit_models.py
python analysis/mathematical_models/general_model_1Dof.py
python analysis/mathematical_models/general_model_2Dof_1stDof.py
python analysis/mathematical_models/general_model_2Dof_2ndDof.py
```

To predict a new joint, add its cells to `NEW_JOINTS` at the top of a `general_model_...` script. The scripts that end in `_study.py`, and `out_of_plane_videos.py`, need the videos.

**Notebooks:** they read the folder `joint_tests/`, which is not in git. Fill it first with the measurements (PowerShell):

```
New-Item -ItemType Directory -Force joint_tests/1Dof, joint_tests/2Dof_2ndDof
Copy-Item -Recurse analysis/1Dof_raw/* joint_tests/1Dof/
Copy-Item -Recurse analysis/2Dof_2ndDof_raw/* joint_tests/2Dof_2ndDof/
```

Then open [results_analysis.ipynb](results_analysis.ipynb) (tests with one motor) or [results_analysis2.ipynb](results_analysis2.ipynb) (tests with two motors), and choose the joints to plot in `RESULTS`, in the first cell.

## Hardware

| Part | Used here | Notes |
|---|---|---|
| Motor | Feetech **HLS3950M** servo, 1 or 2 | Other servos of the HLS series should work. The SMS/STS series uses other commands and does not work with these scripts |
| Motor board | USB adapter for Feetech bus servos | Plus the power supply of the servo |
| Load cell | 1 or 3, with a capacity of 1 kg | This corresponds to 28 N in the string, which was exceeded in the largest pulls of the stiffest joints. Choose a larger capacity if you test stiff joints |
| Amplifier | one **HX711** per load cell | It must be in its 80 readings per second mode: 20 readings are averaged per value, which gives about 4.5 values per second |
| Microcontroller | Arduino, connected by USB | The sketches use pins 32 to 49 (Arduino Mega size). Change them for a smaller board |
| Camera | ELP USB8MP02G-L75 (USB) | Any USB camera seen by OpenCV should work. Used at 640x480 |
| Bench | board, printed parts in PLA | See [3D files](#3d-files-of-the-bench) |
| Background | matte white paper | The moving part is black, so its edges are easy to follow |

### Mechanical setup

![Test bench seen from above](docs/test_bench.jpg)

- **Joint:** its fixed part is held by a printed support, screwed on the board.
- **Path of a string:** it goes from the motor, through a force module, to the moving part of the joint. The two side strings are also guided by pulleys, three for each string.
- **Test with one motor** (1Dof joints, and 1st Dof of the 2Dof joints): motor 1 and one force module are enough.
- **Test with two motors** (2nd Dof): motor 2 pulls the left or the right string, depending on its direction of rotation. Each side string has its own force module.
- **Camera:** it looks straight at the joint, so that the bending is in the plane of the image. To test the 1st Dof of a 2Dof joint, mount the joint so that the camera sees this direction.

**Force module:** the string passes over one wheel on each side of the load cell. Between them, the load cell pushes it out of its straight line.

<img src="docs/force_module.jpg" alt="Force module" width="600">

The string makes an angle α = **80°** with the force on the load cell. The force in the string is therefore 2.9 times larger than the force on the load cell: `F_string = F_load_cell / (2 · cos 80°)`. In the picture, F<sub>T</sub> is the force in the string and F<sub>L</sub> the force on the load cell.

### 3D files of the bench

The printed parts are in [CAD files/Test bench parts/](CAD%20files/Test%20bench%20parts/), as `.stl` files in mm. They were designed in Fusion and printed in PLA.

| Part of the bench | Files |
|---|---|
| Force module | `Shell_1Complete` and `Shell_2Complete`: outer shell, which holds the load cell and the wheels<br>`LoadCellWheelSupport`: fixed on the load cell, this is where the string pushes on it<br>`Wheel` |
| Pulleys of the side strings | `WheelTower_1Complete`, `WheelTower_2Complete`, `Wheel` |
| Wheel of the motor, on which the string is wound | `MotorWheelBase`, `MotorWheelTop`, `MotorWheelTop_2` |
| Support of the joint | `JointHold_1DOF` and `JointHoldBlock_1DOF`, or `JointHold_2DOF` and `JointHoldBlock_2DOF` |
| Support of the camera | `Camera_Hold`, or `Camera_Hold_2Dof` |
| Blocks that raise the motors and the load cells | `MotorElevation`, `LoadCellElevation` |

**The 3D files of the joints are not in this repository.** The joints were made with OpenSCAD scripts provided by Qinghua Guan, and printed in PLA and TPU (hardness 85A) on a multi-material printer, a Snapmaker U1.

### Wiring and preparation

**Wiring of the HX711:**

| Sketch | Load cell | DOUT (DAT) | SCK (CLK) |
|---|---|---|---|
| [ReadLoadCell.ino](ReadLoadCell/ReadLoadCell.ino), one motor | the only one | 43 | 42 |
| [ReadLoadCell2.ino](ReadLoadCell2/ReadLoadCell2.ino), two motors | 1 (left string, 2nd Dof) | 49 | 48 |
| | 2 (middle string, 1st Dof) | 41 | 40 |
| | 3 (right string, 2nd Dof) | 33 | 32 |

**Preparation, once:**

1. **Arduino:** install the library "HX711" by Bogdan Necula (bogde) in the Arduino IDE, then upload the sketch that matches the test. Open the serial monitor at 115200 baud: you should see lines like `Value: -1532`. Close it before running a Python script, because only one program can use the port.
2. **Motors:** with two motors, they share the same cable and need different IDs (1 and 2). Change the ID with the Feetech software, with only one motor connected.
3. **Ports:** find the two COM ports in the Windows Device Manager. Write them in `MOTOR_PORT` and `LOADCELL_PORT` in the test scripts.
4. **Camera:** run `python Other/camera_test.py`. It saves one picture in `camera_tests/`. If it is the wrong camera, change `CAMERA_INDEX`, there and in the test scripts.
5. **Calibration of the load cell:** hang a known weight and divide the change of the raw value by the weight in grams. Here it is about -700 per gram, and negative when the string pulls. With your own load cells, change it where it is used: see [Calibration](#calibration).

## Test a joint with one motor

For the 1Dof joints and the 1st Dof of the 2Dof joints, with the sketch `ReadLoadCell.ino`.

> **Safety.** `force_test.py` has no limit on the force: the motor goes to its target, or stops when it reaches its maximum torque (`MOTOR_TORQUE`). The strings were pulled with up to about 50 N, and a string can break. Wear safety glasses, keep your hands away while the motor moves, and start with a few small positions. `Ctrl+C` stops the test and brings the motor back to its start position.

**1. Measure with [force_test.py](force_test.py)**

1. Mount the joint and adjust the string so that it is straight but does not pull yet. The position of the motor at launch is the origin of the test.
2. Set the test at the top of the script:

   | Constant | Meaning | Value in the script |
   |---|---|---|
   | `NUM_POSITIONS` | number of pulls | 10 |
   | `ANGLE_STEP_DEG` | each pull turns the motor by this angle more than the one before. The sign gives the direction | -30° |
   | `MEASURE_DURATION_S` | duration of the hold | 15 s |
   | `ORIGIN_WAIT_S` | rest between two pulls | 10 s |

3. For the first try, use `NUM_POSITIONS = 2` and check that the motor pulls the string. If it releases it, change the sign of `ANGLE_STEP_DEG`.
4. Run `python force_test.py`. For each position, the motor pulls, holds, and goes back to the origin. The load cell is then set to zero again. This takes about one minute per position. To compare, the 1Dof joints of this project were tested with 18 or 19 positions, and the 1st Dof of the 2Dof joints with 10.

The results are in a new folder named after the date and time: `force_test.csv` and one video per position. Rename this folder after the joint and move it, for example to `joint_tests/1Dof/1Dof_L10_R15/`.

**2. Measure the angle with [video_angle_sync.py](video_angle_sync.py)**

```
python video_angle_sync.py joint_tests/1Dof/1Dof_L10_R15
```

A window shows the first image. Click the corners of the **rigid moving part**, on its edges or slightly outside, without the flexible cells and the string. Then press Enter. The script follows this part in all the videos, and matches them with the force by looking for the start of the return movement.

Then check the results:

- `video_n_tracked.mp4`: the green outline must follow the part. Red means that the tracking is not reliable.
- `sync_position_n.png`: the force and the angle must start to fall at about the same time at the end of the hold.

The file to use afterwards is `force_angle.csv`, which gives the angle of the joint for each force value. The force values arrive about 0.25 s after the angle. The model scripts correct this delay, but `force_angle.csv` and the plots of the notebooks do not.

**3. Plot with [results_analysis.ipynb](results_analysis.ipynb)**

Write the name of the folder in `RESULTS` and run the cells. The notebook converts the raw values to newtons (`force_angle_converted.csv`) and plots the angle vs force curves.

**4. Add the joint to the models (optional)**

Copy the CSV and JSON files of the run to `analysis/1Dof_raw/<name of the joint>/` (or `analysis/2Dof_1stDof_raw/`) and run the model scripts again. New joints are found from the name of their folder, so it must follow the [same rules](#the-joints-and-their-names) as the others. The scripts update the figures and the CSV files, but not the text of the `.md` files.

## Test a joint with two motors

For the 2nd Dof of the 2Dof joints, alone or while the 1st Dof is pulled, with the sketch `ReadLoadCell2.ino`. The steps are the same with other scripts:

| Step | Script | What changes |
|---|---|---|
| Measure | [force_test2.py](force_test2.py) | Motor 1 pulls the 1st Dof. Motor 2 pulls the 2nd Dof, to the left (positive angles) or to the right (negative angles). `CONTROL_METHOD` gives the positions as a list or as a grid |
| Angle, when only motor 2 pulls | [video_angle_sync2.py](video_angle_sync2.py) | Same method as with one motor |
| Angle, when motor 1 also pulls | [video_angle_sync_homography2.py](video_angle_sync_homography2.py) | The joint also tilts towards the camera, and this script takes it into account. The names of its output files end in `_homography` |
| Plot | [results_analysis2.ipynb](results_analysis2.ipynb) | One conversion factor per load cell |
| Models | `analysis/2Dof_2ndDof_raw/<name of the joint>/` | They only use the pulls where motor 1 stays at its origin |

## Find the maximum angle of a joint

[limit_test.py](limit_test.py) (one motor) and [limit_test2.py](limit_test2.py) (one direction of the bench with two motors, chosen with `DIRECTION`) pull the joint slowly. They measure the angle live and stop when the joint becomes much stiffer, which is the end of its stroke. They also stop when the force in the string reaches `MAX_STRING_FORCE_N` (50 N).

You click the moving part before the motor moves. `Esc` in the live window stops the pull. The results are in a folder that ends in `_limit`, or `_limit_` and the direction.

## Calibration

`F_load_cell [N] = raw value / conversion / 1000 · 9.81`, with the conversion in raw units per gram. If you change a load cell or the angle of the string, update `LOAD_CELL_CONVERSION` and `STRING_ANGLE_DEG` in:

| Bench | Files | Conversion used here |
|---|---|---|
| One motor | `results_analysis.ipynb`, `limit_test.py`, `analysis/1Dof_raw_converted/convert_sync_plots.py` | -700 |
| Two motors | `results_analysis2.ipynb`, `limit_test2.py` | -715, -700 and -730 (load cells 1, 2 and 3) |

## Common problems

| Problem | What to check |
|---|---|
| `There is no status packet!` | Power supply of the motor, `MOTOR_PORT`, ID of the motor |
| The port cannot be opened | Another program uses it, often the serial monitor of the Arduino IDE. The COM number may also have changed |
| `HX711 not found. Check wiring.` | DOUT and SCK pins, and power of the HX711 |
| Only one force value every 2 s | The HX711 is in its 10 readings per second mode |
| The outline is red or jumps in the tracked video | Click the outline again: delete `joint_roi.json` in the folder of the run first. Use a white background without reflections |
| `return not detected in the video` | Normal for very small angles (below 2°). Otherwise, look at the tracked video |

Running a `video_angle_sync` script again on a folder overwrites its results. A few runs of this project were corrected by hand afterwards, so keep a copy before doing it.

## Folders and files

| Path | Content |
|---|---|
| `force_test.py`, `force_test2.py` | Tests with one and two motors |
| `limit_test.py`, `limit_test2.py` | Search of the maximum angle |
| `video_angle_sync.py`, `video_angle_sync2.py`, `video_angle_sync_homography2.py` | Angle from the videos, matched with the force |
| `results_analysis.ipynb`, `results_analysis2.ipynb` | Conversion to newtons and plots |
| `ReadLoadCell/`, `ReadLoadCell2/` | Arduino sketches for 1 and 3 load cells |
| `scservo_sdk/` | Feetech motor library |
| `CAD files/Test bench parts/` | 3D files (`.stl`) of the printed parts of the bench |
| `docs/` | Report of the project, and pictures of this README |
| `analysis/*_raw/` | Measurements of each joint (CSV files) |
| `analysis/1Dof/`, `analysis/2Dof_1stDof/`, `analysis/2Dof_2ndDof/` | Plots of the measurements |
| `analysis/1Dof_raw_converted/` | Force and angle of each pull of the 1Dof joints, and study of the force drop |
| `analysis/mathematical_models/` | **Models to use**, with their documents, scripts and figures |
| `analysis/mathematical_models_no_correction/`, `analysis/mathematical_models_polynomial/` | Two other solutions, kept to compare |
| `comparison.txt` | Groups of joints drawn together in the comparison plots |
| `Other/` | Camera test, and a first version of the force test without camera |
| `joint_tests/` | Complete runs with the videos (not in git) |
| `project_context.md` | Detailed notes: how each script works, decisions and history of the project |

## About the project

Semester project of Noé Guigue (MSc in Robotics, EPFL) at the CREATE Lab, September 2026 to January 2027. Supervisor: Qinghua Guan. Professor: Josie Hughes.

It continues two earlier works: the lattice joints of Guan et al. (*Science Advances*, 2025) and the three-finger gripper of Tifaine Mezencev (CREATE Lab, 2026). The full references are in the [report](docs/Semester_project_report.pdf).
