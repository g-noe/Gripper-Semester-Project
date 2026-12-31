# Mathematical models of the joints: angle vs force

This file describes the 41 models of the joints. They are fitted after two corrections: a delay of 0.25 s of the force, and a wrong synchronization of 7 pulls. The [first solution](../mathematical_models_no_correction/mathematical_models.md), without these corrections, has the same method, subfolders and file names, so the tables and the figures can be compared one by one.

Three general models also predict the curve of a joint that was never measured, from its geometry: one for the [1Dof joints](general_model_1Dof.md), one for the [1st Dof](general_model_2Dof_1stDof.md) of the 2Dof joints, and one for their [2nd Dof](general_model_2Dof_2ndDof.md).

- **Main difference:** every curve moves by about 1.3° towards smaller angles. The same angle therefore needs more force: +29 to +72 % at 5°, +7 to +12 % at 20°. The stiffness of the main zone hardly changes.
- **Linear or not:** all the models are non-linear and are described by 2 or 3 linear zones.
- **Accuracy:** the largest error is below 5 % of the largest force for 40 of the 41 models.
- **Weak point:** the delay of 0.25 s is an estimate, and it is probably a little too short. This matters mainly for the 2Dof joints, below about 10°.

## Differences with the first solution

**The two corrections.** For all the joints, the force value of the time t is paired with the angle at t − 0.25 s. For two joints, the synchronization of 7 pulls is also corrected ([details](#correction-of-7-pulls)). The files of the analysis are not modified.

**What they change** (corrected solution compared with the first one, median of the joints):

| | 1Dof | 1st Dof | 2nd Dof |
|---|---|---|---|
| Shift of the curve towards smaller angles | 1.3° | 1.2° | 1.4° |
| Force needed at 5° | +29 % | +55 % | +72 % |
| Force needed at 10° | +14 % | +23 % | +26 % |
| Force needed at 20° | +7 % | +10 % | +12 % |
| Stiffness of the main zone | +2 % | +3 % | +5 % |

- **1Dof joints:** the start angle almost disappears. It is 0 to 0.3°, instead of 0.5 to 1.5° for most joints. The exception is `L05_R10` (1.2°), a compromise of the fit: its measured points start at 0°.
- **2Dof joints:** the soft start is still there, but 1.2 to 2.6 times stiffer. Only the negative side of `PLA_CL25_CR35` lost it (section 5). The ten models of the 1st Dof now all have the same shape: soft start, main zone, stiffer end.
- **Number of zones:** it changes for 8 models. It goes from 3 to 2 for `1Dof_L05_R05`, `1Dof_L05_R10` and, in the 2nd Dof, for `R25_C15` and the negative side of `CL10_CR15`, `CL10_CR20` and `PLA_CL25_CR35`. It goes up to 3 for `1Dof_L10_R20` and for the 1st Dof of `R30_C15`.
- **Errors:** `CL10_CR20` (1st Dof) is now within 5 % (3.0 % instead of 7.4 %). `C05` (2nd Dof) is still above (9.5 % instead of 8.7 %).

**Is it closer to the slow limit tests?** These tests were made at about 1 deg/s, so a delay has almost no effect on them. Each cell gives the first solution, then the corrected one (median of the joints).

| | 1Dof | 1st Dof | 2nd Dof |
|---|---|---|---|
| Force of the model / force of the slow test, 2 to 5° | 0.71 → 0.90 | 0.70 → 1.14 | 0.51 → 0.78 |
| Same, 6 to 12° | 0.85 → 0.96 | 0.78 → 0.99 | 0.73 → 0.90 |
| Same, above 12° | 1.05 → 1.09 | 1.00 → 1.10 | 0.88 → 0.98 |
| RMS difference over the whole curve, in % of the largest force | 6.4 → 8.6 % | 4.5 → 7.7 % | 8.3 → 4.4 % |
| RMS difference of shape, from 3° on: a constant factor is allowed between the two curves, for the effect of the speed | 16 → 6 % | 29 → 12 % | 26 → 11 % |

- **2nd Dof:** the corrected models are closer at all angles.
- **1Dof and 1st Dof:** they are closer up to 12°, but not above, where they need 9 to 10 % more force than the slow tests.
- **Possible reason:** the speed. The joints bend about 5 times faster than in the slow tests, and their force depends on time: it drops by 22 to 25 % during the hold (section 7).
- **Shape of the curves:** if a constant factor is allowed for the speed, the corrected models are much closer for the three families (last line).

**How sure is the delay?** Each sign gives its own value (median of the joints):

| Sign | 1Dof | 1st Dof | 2nd Dof |
|---|---|---|---|
| Start of the return: the joint moves back before the force drops. The delay is at least this long. | 0.09 s | 0.24 s | 0.24 s |
| End of the pull: the force keeps rising after the joint stops. The delay is probably not longer. | 0.43 s | 0.46 s | 0.34 s |
| Best agreement with the slow tests, 2 to 12° | 0.27 s | 0.24 s | 0.35 s |
| Best agreement with the shape of the slow tests, from 3° on | 0.45 s | 0.49 s | 0.52 s |
| Best agreement between 5 speeds, same joint (`L10_R20` in `General_tests`) | 0.4 to 0.5 s |  |  |

- **The delay is real.** Without correction, `L10_R20` seems to need about 7 times less force between 4 and 10° when it is pulled 5 times faster. With 0.25 s the ratio is 1.3, and with 0.4 s the difference disappears. A part of the delay is also certain: each force value is the mean of the last 0.22 s, so it is about 0.1 s late.
- **0.25 s is probably a little too short.** The last two signs do not depend on the effect of the speed, and they give 0.4 to 0.5 s.
- **Effect of a longer delay.** With 0.4 s instead of 0.25 s, the models would change as follows (median of the joints):

| | 1Dof | 1st Dof | 2nd Dof |
|---|---|---|---|
| Force needed at 5° | +3 % | +32 % | +25 % |
| Force needed at 10° | +3 % | +14 % | +12 % |
| Force needed at 20° | +3 % | +5 % | +5 % |
| Stiffness of the main zone | +2 % | +2 % | +1 % |

### Correction of 7 pulls

The video and the force of each pull are matched at the start of the return, when the force drops and the joint moves back. In 7 pulls close to the end of the range, on the positive side of two `PLA` joints, the string relaxes before the joint comes back. The start of the return was then found too late in the video, by 0.2 to 0.6 s. Each force was paired with the angle of a later moment, so these joints seemed to need less force than they do.

| Joint, positive side | Positions | Offset found | Usual offset of the run |
|---|---|---|---|
| `PLA_CL20_CR40` | 13, 15, 17 and 19 | 1.68, 1.71, 2.02 and 2.09 s | 1.45 s |
| `PLA_CL25_CR35` | 11, 13 and 15 | 1.86, 1.95 and 2.04 s | 1.45 s |

- **Correction:** the usual offset (median of the run) is used for these pulls.
- **Check:** at 10°, these pulls seemed to need only half of the force of the other pulls of the same side. After the correction, they need 0.9 times this force for `PLA_CL20_CR40` and the same force for `PLA_CL25_CR35`.
- **Effect:** only the two models of the positive side change. They need more force:

| Force needed at | 5° | 10° | 15° | 20° | 25° |
|---|---|---|---|---|---|
| `PLA_CL20_CR40`, positive side | +32 % | +18 % | +14 % | +12 % | +11 % |
| `PLA_CL25_CR35`, positive side | +46 % | +32 % | +20 % | +17 % | +21 % |

The two other solutions (without correction and with polynomials) and the plots of the analysis still use the offsets that were found.

## 1. What the models describe

- **Movement:** the joint bending while the string is pulled (outbound), at the speed of the tests (about 5 deg/s). The hold and the return are not modelled.
- **Angle:** measured from the rest position of the joint.
- **2Dof joints:** each degree of freedom has its own model. The 2nd Dof models are for the 1st Dof not pulled (motor 1 at 0°).
- **2nd Dof, symmetric joints** (`C05`, `C10`, `C15`, `C20`, `C25`, `R25_C15`, `R30_C15`): one model for both sides.
- **2nd Dof, asymmetric joints** (`CL10_CR15`, `CL10_CR20`, `CL10_CR25` and the three `PLA` joints): one model per side. The positive side is the one pulled when motor 2 turns to positive angles, the negative side is the other one.

## 2. How to use a model

Inside a zone that starts at (θ_start, F_start), with the stiffness k:

- force needed for an angle: **F = F_start + k · (θ − θ_start)**
- angle reached with a force: **θ = θ_start + (F − F_start) / k**

In the tables, each zone reads "stiffness up to angle (force at that angle)". The end of a zone is the start of the next one. The 1Dof models start at the angle "Starts at" with 0 N, the 2Dof models start at 0° with 0 N.

**Example, `1Dof_L10_R10`:** starts at 0°, zone 1 is "0.234 up to 40.3° (9.43 N)", zone 2 is "0.668 up to 55° (19.25 N)".

- Force for 50° (zone 2): F = 9.43 + 0.668 · (50 − 40.3) = 15.91 N (first solution: 15.06 N)
- Angle for 5 N (zone 1): θ = 0 + 5 / 0.234 = 21.4° (first solution: 22.7°)

The coefficients are also in `model_coefficients.csv`. In Python:

```python
import numpy as np
import pandas as pd

models = pd.read_csv("analysis/mathematical_models/model_coefficients.csv")

def model_points(joint, side="-"):      # 2nd Dof: side = "both", "positive" or "negative"
    zones = models[(models["joint"] == joint) & (models["side"] == side)]
    return [zones["angle_from_deg"].iloc[0], *zones["angle_to_deg"]], [0, *zones["force_to_N"]]

angle, force = model_points("1Dof_L10_R10")
print(np.interp(50, angle, force))      # force needed for 50 deg: 15.91 N
print(np.interp(5, force, angle))       # angle reached with 5 N: 21.4 deg
```

`np.interp` does not extrapolate: beyond the last point of a model it keeps returning the last value.

## 3. 1Dof joints

Click on a joint to see its figure. The errors compare the model with the mean of the positions; the percentage is relative to the largest force.

| Joint | Model | Starts at | Zone 1 (N/deg) | Zone 2 (N/deg) | Zone 3 (N/deg) | RMS error | Largest error |
|---|---|---|---|---|---|---|---|
| [L05_R05](1Dof/1Dof_L05_R05_model.png) | 2 zones | 0.3° | 0.0310 up to 37.5°<br>(1.15 N) | 0.146 up to 58°<br>(4.15 N) |  | 0.05 N | 0.19 N<br>(4.4 %) |
| [L05_R10](1Dof/1Dof_L05_R10_model.png) | 2 zones | 1.2° | 0.115 up to 50.2°<br>(5.63 N) | 0.244 up to 59°<br>(7.78 N) |  | 0.12 N | 0.29 N<br>(3.6 %) |
| [L05_R15](1Dof/1Dof_L05_R15_model.png) | 2 zones | 0° | 0.212 up to 51.3°<br>(10.88 N) | 0.405 up to 60°<br>(14.40 N) |  | 0.12 N | 0.41 N<br>(2.8 %) |
| [L05_R20](1Dof/1Dof_L05_R20_model.png) | 2 zones | 0° | 0.346 up to 55.8°<br>(19.31 N) | 1.49 up to 59°<br>(24.07 N) |  | 0.24 N | 1.04 N<br>(4.3 %) |
| [L10_R05](1Dof/1Dof_L10_R05_model.png) | 3 zones | 0° | 0.104 up to 20.8°<br>(2.16 N) | 0.350 up to 43.3°<br>(10.04 N) | 0.572 up to 54°<br>(16.16 N) | 0.15 N | 0.49 N<br>(3.0 %) |
| [L10_R10](1Dof/1Dof_L10_R10_model.png) | 2 zones | 0° | 0.234 up to 40.3°<br>(9.43 N) | 0.668 up to 55°<br>(19.25 N) |  | 0.14 N | 0.49 N<br>(2.5 %) |
| [L10_R15](1Dof/1Dof_L10_R15_model.png) | 2 zones | 0° | 0.400 up to 47.6°<br>(19.04 N) | 1.92 up to 55°<br>(33.25 N) |  | 0.42 N | 1.15 N<br>(3.3 %) |
| [L10_R20](1Dof/1Dof_L10_R20_model.png) | 3 zones | 0.2° | 0.759 up to 10.2°<br>(7.59 N) | 0.522 up to 44.3°<br>(25.39 N) | 1.54 up to 48°<br>(31.09 N) | 0.31 N | 1.12 N<br>(3.5 %) |
| [L15_R05](1Dof/1Dof_L15_R05_model.png) | 3 zones | 0.3° | 0.185 up to 16.8°<br>(3.05 N) | 0.451 up to 45.7°<br>(16.09 N) | 0.619 up to 55°<br>(21.84 N) | 0.19 N | 0.81 N<br>(3.7 %) |
| [L15_R10](1Dof/1Dof_L15_R10_model.png) | 2 zones | 0° | 0.360 up to 37.7°<br>(13.57 N) | 0.822 up to 54°<br>(26.97 N) |  | 0.34 N | 1.35 N<br>(4.8 %) |
| [L15_R15](1Dof/1Dof_L15_R15_model.png) | 2 zones | 0° | 0.543 up to 46.5°<br>(25.25 N) | 2.36 up to 52°<br>(38.23 N) |  | 0.46 N | 1.00 N<br>(2.7 %) |
| [L15_R20](1Dof/1Dof_L15_R20_model.png) | 2 zones | 0° | 0.702 up to 45.5°<br>(31.94 N) | 3.32 up to 50°<br>(46.88 N) |  | 0.70 N | 1.15 N<br>(2.4 %) |

`L10_R20` is stiffer during its first 10°, then linear up to 44°.

![L05 joints](1Dof/L05_joints_comparison_model.png)
![L10 joints](1Dof/L10_joints_comparison_model.png)
![L15 joints](1Dof/L15_joints_comparison_model.png)

The same models grouped by R: [R05](1Dof/R05_joints_comparison_model.png), [R10](1Dof/R10_joints_comparison_model.png), [R15](1Dof/R15_joints_comparison_model.png), [R20](1Dof/R20_joints_comparison_model.png).

## 4. 2Dof joints, 1st Dof

Zone 1 is a soft start, zone 2 the main zone and zone 3 a stiffer end.

| Joint | Model | Zone 1 (N/deg) | Zone 2 (N/deg) | Zone 3 (N/deg) | RMS error | Largest error |
|---|---|---|---|---|---|---|
| [L15_R20_C05](2Dof_1stDof/2Dof_L15_R20_C05_1stDof_model.png) | 3 zones | 0.215 up to 8.5°<br>(1.83 N) | 0.381 up to 23.4°<br>(7.50 N) | 1.97 up to 26°<br>(12.63 N) | 0.16 N | 0.58 N<br>(4.5 %) |
| [L15_R20_C10](2Dof_1stDof/2Dof_L15_R20_C10_1stDof_model.png) | 3 zones | 0.275 up to 8.4°<br>(2.31 N) | 0.655 up to 25°<br>(13.18 N) | 1.52 up to 27°<br>(16.22 N) | 0.20 N | 0.36 N<br>(2.2 %) |
| [L15_R20_C15](2Dof_1stDof/2Dof_L15_R20_C15_1stDof_model.png) | 3 zones | 0.239 up to 7.5°<br>(1.79 N) | 0.759 up to 26.3°<br>(16.06 N) | 2.38 up to 31°<br>(27.25 N) | 0.38 N | 1.19 N<br>(4.2 %) |
| [L15_R20_C20](2Dof_1stDof/2Dof_L15_R20_C20_1stDof_model.png) | 3 zones | 0.320 up to 5.6°<br>(1.79 N) | 1.05 up to 25.5°<br>(22.69 N) | 2.72 up to 29°<br>(32.21 N) | 0.31 N | 0.71 N<br>(2.2 %) |
| [L15_R20_C25](2Dof_1stDof/2Dof_L15_R20_C25_1stDof_model.png) | 3 zones | 0.358 up to 5.5°<br>(1.97 N) | 1.11 up to 25.7°<br>(24.39 N) | 2.95 up to 30°<br>(37.08 N) | 0.36 N | 0.85 N<br>(2.3 %) |
| [L15_R20_CL10_CR15](2Dof_1stDof/2Dof_L15_R20_CL10_CR15_1stDof_model.png) | 3 zones | 0.214 up to 7.6°<br>(1.63 N) | 0.724 up to 27.5°<br>(16.03 N) | 3.24 up to 34°<br>(37.09 N) | 0.27 N | 0.75 N<br>(2.0 %) |
| [L15_R20_CL10_CR20](2Dof_1stDof/2Dof_L15_R20_CL10_CR20_1stDof_model.png) | 3 zones | 0.197 up to 7.4°<br>(1.46 N) | 0.803 up to 26.3°<br>(16.63 N) | 2.39 up to 31°<br>(27.87 N) | 0.29 N | 0.84 N<br>(3.0 %) |
| [L15_R20_CL10_CR25](2Dof_1stDof/2Dof_L15_R20_CL10_CR25_1stDof_model.png) | 3 zones | 0.223 up to 7.6°<br>(1.69 N) | 0.880 up to 27.6°<br>(19.29 N) | 3.62 up to 30°<br>(27.98 N) | 0.38 N | 1.04 N<br>(3.7 %) |
| [L15_R25_C15](2Dof_1stDof/2Dof_L15_R25_C15_1stDof_model.png) | 3 zones | 0.368 up to 5.4°<br>(1.99 N) | 1.02 up to 26.5°<br>(23.51 N) | 4.02 up to 29°<br>(33.56 N) | 0.44 N | 1.45 N<br>(4.2 %) |
| [L15_R30_C15](2Dof_1stDof/2Dof_L15_R30_C15_1stDof_model.png) | 3 zones | 0.476 up to 2.4°<br>(1.14 N) | 1.40 up to 21°<br>(27.18 N) | 2.50 up to 23°<br>(32.18 N) | 0.32 N | 0.83 N<br>(2.6 %) |

![Symmetric center](2Dof_1stDof/Symmetric_center_comparison_1st_Dof_model.png)
![Asymmetric center](2Dof_1stDof/Asymmetric_center_comparison_1st_Dof_model.png)
![1st Dof configs](2Dof_1stDof/1st_Dof_configs_comparison_model.png)

## 5. 2Dof joints, 2nd Dof

### Symmetric joints: one model for both sides

Above the angle "Both sides measured up to", the model rests on one side only.

| Joint | Model | Zone 1 (N/deg) | Zone 2 (N/deg) | Zone 3 (N/deg) | Both sides measured up to | RMS error | Largest error |
|---|---|---|---|---|---|---|---|
| [L15_R20_C05](2Dof_2ndDof/2Dof_L15_R20_C05_2ndDof_model.png) | 3 zones | 0.0502 up to 25.7°<br>(1.29 N) | 0.209 up to 39.6°<br>(4.20 N) | 1.37 up to 42°<br>(7.48 N) | 37° | 0.17 N | **0.71 N**<br>**(9.5 %)** |
| [L15_R20_C10](2Dof_2ndDof/2Dof_L15_R20_C10_2ndDof_model.png) | 3 zones | 0.161 up to 14.5°<br>(2.33 N) | 0.403 up to 29.4°<br>(8.34 N) | 1.44 up to 34°<br>(14.96 N) | 31° | 0.23 N | 0.44 N<br>(2.9 %) |
| [L15_R20_C15](2Dof_2ndDof/2Dof_L15_R20_C15_2ndDof_model.png) | 2 zones | 0.172 up to 6.3°<br>(1.08 N) | 0.609 up to 30°<br>(15.52 N) |  | 29° | 0.21 N | 0.77 N<br>(4.7 %) |
| [L15_R20_C20](2Dof_2ndDof/2Dof_L15_R20_C20_2ndDof_model.png) | 2 zones | 0.358 up to 4.6°<br>(1.65 N) | 1.27 up to 24°<br>(26.28 N) |  | 23° | 0.30 N | 0.86 N<br>(3.2 %) |
| [L15_R20_C25](2Dof_2ndDof/2Dof_L15_R20_C25_2ndDof_model.png) | 2 zones | 0.328 up to 2.7°<br>(0.89 N) | 1.93 up to 17°<br>(28.48 N) |  | 14° | 0.36 N | 0.98 N<br>(3.4 %) |
| [L15_R25_C15](2Dof_2ndDof/2Dof_L15_R25_C15_2ndDof_model.png) | 2 zones | 0.247 up to 5.4°<br>(1.33 N) | 0.776 up to 24°<br>(15.77 N) |  | 23° | 0.23 N | 0.81 N<br>(4.9 %) |
| [L15_R30_C15](2Dof_2ndDof/2Dof_L15_R30_C15_2ndDof_model.png) | 2 zones | 0.248 up to 3.3°<br>(0.82 N) | 0.810 up to 26°<br>(19.21 N) |  | 20° | 0.27 N | 0.78 N<br>(4.0 %) |

![Symmetric center](2Dof_2ndDof/Symmetric_center_comparison_2nd_Dof_model.png)
![1st Dof configs](2Dof_2ndDof/1st_Dof_configs_comparison_for_2nd_Dof_model.png)

### Asymmetric joints: one model per side

| Joint | Side | Model | Zone 1 (N/deg) | Zone 2 (N/deg) | Zone 3 (N/deg) | RMS error | Largest error |
|---|---|---|---|---|---|---|---|
| [L15_R20_CL10_CR15](2Dof_2ndDof/2Dof_L15_R20_CL10_CR15_2ndDof_model.png) | positive | 3 zones | 0.159 up to 5.4°<br>(0.86 N) | 0.413 up to 20.4°<br>(7.05 N) | 0.748 up to 27°<br>(11.99 N) | 0.14 N | 0.40 N<br>(3.2 %) |
| [L15_R20_CL10_CR15](2Dof_2ndDof/2Dof_L15_R20_CL10_CR15_2ndDof_model.png) | negative | 2 zones | 0.181 up to 7.7°<br>(1.39 N) | 0.610 up to 26°<br>(12.56 N) |  | 0.18 N | 0.54 N<br>(4.1 %) |
| [L15_R20_CL10_CR20](2Dof_2ndDof/2Dof_L15_R20_CL10_CR20_2ndDof_model.png) | positive | 3 zones | 0.125 up to 5.6°<br>(0.70 N) | 0.694 up to 21.5°<br>(11.73 N) | 1.38 up to 24°<br>(15.18 N) | 0.17 N | 0.46 N<br>(3.0 %) |
| [L15_R20_CL10_CR20](2Dof_2ndDof/2Dof_L15_R20_CL10_CR20_2ndDof_model.png) | negative | 2 zones | 0.319 up to 7.5°<br>(2.39 N) | 0.933 up to 27°<br>(20.59 N) |  | 0.26 N | 0.49 N<br>(2.4 %) |
| [L15_R20_CL10_CR25](2Dof_2ndDof/2Dof_L15_R20_CL10_CR25_2ndDof_model.png) | positive | 3 zones | 0.135 up to 3.7°<br>(0.50 N) | 0.829 up to 17.3°<br>(11.77 N) | 1.40 up to 20°<br>(15.55 N) | 0.10 N | 0.28 N<br>(1.8 %) |
| [L15_R20_CL10_CR25](2Dof_2ndDof/2Dof_L15_R20_CL10_CR25_2ndDof_model.png) | negative | 2 zones | 0.251 up to 4.5°<br>(1.13 N) | 1.17 up to 17°<br>(15.75 N) |  | 0.19 N | 0.30 N<br>(1.9 %) |
| [PLA_CL15_CR45](2Dof_2ndDof/2Dof_PLA_CL15_CR45_2ndDof_model.png) | positive | 3 zones | 0.273 up to 4.5°<br>(1.23 N) | 1.41 up to 19.6°<br>(22.52 N) | 2.13 up to 24°<br>(31.89 N) | 0.20 N | 0.38 N<br>(1.2 %) |
| [PLA_CL15_CR45](2Dof_2ndDof/2Dof_PLA_CL15_CR45_2ndDof_model.png) | negative | 3 zones | 0.134 up to 7.4°<br>(0.99 N) | 0.432 up to 28.7°<br>(10.19 N) | 1.37 up to 33°<br>(16.08 N) | 0.13 N | 0.33 N<br>(2.0 %) |
| [PLA_CL20_CR40](2Dof_2ndDof/2Dof_PLA_CL20_CR40_2ndDof_model.png) | positive | 3 zones | 0.304 up to 5.4°<br>(1.64 N) | 0.999 up to 25.9°<br>(22.12 N) | 3.05 up to 28°<br>(28.53 N) | 0.17 N | 0.43 N<br>(1.5 %) |
| [PLA_CL20_CR40](2Dof_2ndDof/2Dof_PLA_CL20_CR40_2ndDof_model.png) | negative | 3 zones | 0.130 up to 7.5°<br>(0.97 N) | 0.569 up to 30.3°<br>(13.95 N) | 1.65 up to 36°<br>(23.35 N) | 0.24 N | 0.56 N<br>(2.3 %) |
| [PLA_CL25_CR35](2Dof_2ndDof/2Dof_PLA_CL25_CR35_2ndDof_model.png) | positive | 3 zones | 0.153 up to 7.2°<br>(1.10 N) | 0.797 up to 23.7°<br>(14.25 N) | 1.44 up to 29°<br>(21.88 N) | 0.23 N | 0.77 N<br>(3.6 %) |
| [PLA_CL25_CR35](2Dof_2ndDof/2Dof_PLA_CL25_CR35_2ndDof_model.png) | negative | 2 zones | 0.488 up to 25.5°<br>(12.44 N) | 1.39 up to 35°<br>(25.65 N) |  | 0.47 N | 0.94 N<br>(3.5 %) |

The negative side of `PLA_CL25_CR35` has no separate soft start: 2 zones are enough for the error limits, but this model is 0.6 to 0.8 N too high between 2 and 10°.

![Asymmetric center](2Dof_2ndDof/Asymmetric_center_comparison_2nd_Dof_model.png)
![Center offset](2Dof_2ndDof/Center_offset_comparison_2nd_Dof_model.png)

## 6. What the coefficients show

The conclusions are the same as for the first solution, with slightly different values.

**1Dof joints.** The stiffness of zone 1 rises with both L and R, except for the first 10° of `L10_R20`:

| Zone 1 (N/deg) | R05 | R10 | R15 | R20 |
|---|---|---|---|---|
| L05 | 0.0310 | 0.115 | 0.212 | 0.346 |
| L10 | 0.104 | 0.234 | 0.400 | 0.759, then 0.522 from 10° |
| L15 | 0.185 | 0.360 | 0.543 | 0.702 |

- The R05 joints are soft up to 17 to 38°, then become 2.4 to 4.7 times stiffer.
- The R10, R15 and R20 joints are linear, or almost, up to 38 to 56°, except `L10_R20` during its first 10°. They then become 1.9 to 4.8 times stiffer.

**2Dof joints.** The stiffness of the main zone (zone 2) rises with the center thickness and with R:

| Zone 2 (N/deg) | R20_C05 | R20_C10 | R20_C15 | R20_C20 | R20_C25 | R25_C15 | R30_C15 |
|---|---|---|---|---|---|---|---|
| 1st Dof | 0.381 | 0.655 | 0.759 | 1.05 | 1.11 | 1.02 | 1.40 |
| 2nd Dof | 0.209 | 0.403 | 0.609 | 1.27 | 1.93 | 0.776 | 0.810 |

- The center thickness matters more for the 2nd Dof. Up to C15 the 2nd Dof is softer than the 1st Dof, from C20 it is stiffer.
- 1st Dof: the stiffer end starts at 21 to 28°.
- 2nd Dof, `CL10_CRxx`: the negative side is 1.3 to 1.5 times stiffer in the main zone.
- 2nd Dof, `PLA`: the positive side is stiffer in the main zone, and the difference shrinks with the offset: 3.3 times for `CL15_CR45`, 1.8 times for `CL20_CR40` and 1.6 times for `CL25_CR35`.

## 7. Limits of the models

**The delay is an estimate** (see the differences above). The forces at small angles stay the least certain: for the 2nd Dof, the models are still about 22 % below the slow limit tests between 2 and 5°.

**Four other pulls have an unusual offset** and are not corrected: positions 10 and 12 of `C05`, 11 of `C10` and 12 of `C15` (2nd Dof). It is 0.2 to 0.4 s longer than usual. With the usual offset, the force of these three models would typically change by 2 to 3 %, and by up to 19 % at some angles, mostly for `C05` between 25 and 40°.

**Only while the joint is bending.** During the hold and the return the force is different. Measured force divided by the force of the model at the same angle (median of the joints):

| | 1Dof | 1st Dof | 2nd Dof |
|---|---|---|---|
| Peak, just after the motor stops | 1.07 | 1.11 | 1.10 |
| After 15 s of hold | 0.83 | 0.85 | 0.83 |
| Return, at 60 % of the hold angle | 0.46 | 0.52 | 0.41 |

The peak is higher for the negative side of `C05` (1.9).

**Only inside the measured range.** The last angle of a model is the largest angle measured while bending, not the mechanical limit of the joint.

**The last zone is the least certain.** It often rests on one or two positions (points without a bar in the figures). When the positions used for the fit are drawn at random, its stiffness varies by about 8 % (median of the standard deviations), and by about 40 % in the worst case (positive side of `PLA_CL25_CR35`). The main zone varies by 4 % or less for the 1Dof joints and the 1st Dof, and by 2 to 17 % for the 2nd Dof.

**One model is above 5 % of error:** `C05`, 2nd Dof. Above about 32° the negative side stiffens earlier than the positive side, and the common model lies between them. At 37° the negative side needs 2.1 N more than the model.

**One pull is not the mean.** For a given force, the angle of a single pull is typically 0.4 to 1.4° away from the model (RMS). It is 2.3° for `C05` (2nd Dof).

## 8. How the models were fitted

The method is the one of the first solution ([section 8](../mathematical_models_no_correction/mathematical_models.md#8-how-the-models-were-fitted)), applied to the corrected pairs of force and angle. The angle at t − 0.25 s is interpolated between the angles of the analysis files. With the angles of the video images instead, the models would change by at most 1.6 % of the largest force. For the 7 corrected pulls, the angles are read again in the video angles (`joint_angles.csv`) with the usual offset of the run.

The script `fit_models.py` writes the figures and the CSV of the three solutions, each in its folder. The delay (`delay_s`) and the list of the 7 pulls (`LATE_PULLS`) are at its top. Run it from the root of the repository with `python analysis/mathematical_models/fit_models.py`. It does not update the description files.
