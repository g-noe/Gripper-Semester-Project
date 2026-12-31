# Mathematical models of the joints: angle vs force, without the delay correction

This file describes the 41 models of the joints of the `analysis/` folder: 12 for the 1Dof joints, 10 for the 1st Dof and 19 for the 2nd Dof of the 2Dof joints. Each model links the **string force F** (F_T in the plots, in N) to the **joint angle θ** (deg), in both directions.

- **Form of the models:** straight zones joined end to end, each with its own stiffness. The force needed for one more degree is constant inside a zone.
- **Linear or not:** only `1Dof_L10_R20` is linear over its whole range. All the others are non-linear and are described by 2 or 3 linear zones.
- **Accuracy:** the largest error is below 5 % of the largest force for 39 of the 41 models.
- **Weak point:** at small angles (below about 5°) the forces are probably too low, because the force seems to arrive late in the data (section 7).

This is the first solution. The models to use are now the ones fitted [after correcting the delay of the force](../mathematical_models/mathematical_models.md). A third solution, with the same file names, uses [polynomials of degree 5](../mathematical_models_polynomial/mathematical_models.md) instead of linear zones.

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

**Example, `1Dof_L10_R10`:** starts at 1.1°, zone 1 is "0.232 up to 41.2° (9.30 N)", zone 2 is "0.654 up to 55° (18.33 N)".

- Force for 50° (zone 2): F = 9.30 + 0.654 · (50 − 41.2) = 15.06 N
- Angle for 5 N (zone 1): θ = 1.1 + 5 / 0.232 = 22.7°

The coefficients are also in `model_coefficients.csv`. In Python:

```python
import numpy as np
import pandas as pd

models = pd.read_csv("analysis/mathematical_models_no_correction/model_coefficients.csv")

def model_points(joint, side="-"):      # 2nd Dof: side = "both", "positive" or "negative"
    zones = models[(models["joint"] == joint) & (models["side"] == side)]
    return [zones["angle_from_deg"].iloc[0], *zones["angle_to_deg"]], [0, *zones["force_to_N"]]

angle, force = model_points("1Dof_L10_R10")
print(np.interp(50, angle, force))      # force needed for 50 deg: 15.06 N
print(np.interp(5, force, angle))       # angle reached with 5 N: 22.7 deg
```

`np.interp` does not extrapolate: beyond the last point of a model it keeps returning the last value.

## 3. 1Dof joints

Click on a joint to see its figure. The errors compare the model with the mean of the positions; the percentage is relative to the largest force.

| Joint | Model | Starts at | Zone 1 (N/deg) | Zone 2 (N/deg) | Zone 3 (N/deg) | RMS error | Largest error |
|---|---|---|---|---|---|---|---|
| [L05_R05](1Dof/1Dof_L05_R05_model.png) | 3 zones | 1.4° | 0.0305 up to 37.4°<br>(1.10 N) | 0.124 up to 51.5°<br>(2.85 N) | 0.191 up to 59°<br>(4.28 N) | 0.03 N | 0.13 N<br>(3.0 %) |
| [L05_R10](1Dof/1Dof_L05_R10_model.png) | 3 zones | 0.9° | 0.101 up to 26.6°<br>(2.60 N) | 0.127 up to 51.8°<br>(5.80 N) | 0.202 up to 59°<br>(7.25 N) | 0.07 N | 0.20 N<br>(2.7 %) |
| [L05_R15](1Dof/1Dof_L05_R15_model.png) | 2 zones | 1.4° | 0.212 up to 52.3°<br>(10.79 N) | 0.365 up to 60°<br>(13.60 N) |  | 0.12 N | 0.44 N<br>(3.2 %) |
| [L05_R20](1Dof/1Dof_L05_R20_model.png) | 2 zones | 1.1° | 0.342 up to 54.9°<br>(18.40 N) | 0.830 up to 59°<br>(21.80 N) |  | 0.23 N | 0.85 N<br>(3.8 %) |
| [L10_R05](1Dof/1Dof_L10_R05_model.png) | 3 zones | 1.3° | 0.105 up to 22.4°<br>(2.22 N) | 0.355 up to 46°<br>(10.59 N) | 0.598 up to 54°<br>(15.38 N) | 0.17 N | 0.54 N<br>(3.4 %) |
| [L10_R10](1Dof/1Dof_L10_R10_model.png) | 2 zones | 1.1° | 0.232 up to 41.2°<br>(9.30 N) | 0.654 up to 55°<br>(18.33 N) |  | 0.12 N | 0.59 N<br>(3.1 %) |
| [L10_R15](1Dof/1Dof_L10_R15_model.png) | 2 zones | 0.5° | 0.390 up to 48.4°<br>(18.68 N) | 1.89 up to 55°<br>(31.16 N) |  | 0.38 N | 1.41 N<br>(4.5 %) |
| [L10_R20](1Dof/1Dof_L10_R20_model.png) | linear | 0° | 0.574 up to 48°<br>(27.55 N) |  |  | 0.58 N | 0.97 N<br>(3.4 %) |
| [L15_R05](1Dof/1Dof_L15_R05_model.png) | 3 zones | 1.5° | 0.185 up to 18.1°<br>(3.07 N) | 0.450 up to 47.2°<br>(16.17 N) | 0.618 up to 55°<br>(20.99 N) | 0.16 N | 0.77 N<br>(3.6 %) |
| [L15_R10](1Dof/1Dof_L15_R10_model.png) | 2 zones | 1° | 0.352 up to 37.7°<br>(12.92 N) | 0.763 up to 54°<br>(25.36 N) |  | 0.27 N | 0.90 N<br>(3.5 %) |
| [L15_R15](1Dof/1Dof_L15_R15_model.png) | 2 zones | 0.7° | 0.531 up to 47.4°<br>(24.80 N) | 2.50 up to 52°<br>(36.30 N) |  | 0.41 N | 0.98 N<br>(2.7 %) |
| [L15_R20](1Dof/1Dof_L15_R20_model.png) | 2 zones | 0° | 0.670 up to 45.1°<br>(30.22 N) | 2.29 up to 50°<br>(41.44 N) |  | 0.51 N | 1.32 N<br>(3.2 %) |

`L10_R20` bends slightly like an S around its line: the model is up to 1 N too low near 17° and up to 1 N too high near 38°.

![L05 joints](1Dof/L05_joints_comparison_model.png)
![L10 joints](1Dof/L10_joints_comparison_model.png)
![L15 joints](1Dof/L15_joints_comparison_model.png)

The same models grouped by R: [R05](1Dof/R05_joints_comparison_model.png), [R10](1Dof/R10_joints_comparison_model.png), [R15](1Dof/R15_joints_comparison_model.png), [R20](1Dof/R20_joints_comparison_model.png).

## 4. 2Dof joints, 1st Dof

Zone 1 is a soft start, zone 2 the main zone and zone 3 a stiffer end. Two joints differ: `C10` stiffens progressively, and no stiffer end was seen for `R30_C15`, which stopped at 23°.

| Joint | Model | Zone 1 (N/deg) | Zone 2 (N/deg) | Zone 3 (N/deg) | RMS error | Largest error |
|---|---|---|---|---|---|---|
| [L15_R20_C05](2Dof_1stDof/2Dof_L15_R20_C05_1stDof_model.png) | 3 zones | 0.135 up to 6.6°<br>(0.89 N) | 0.348 up to 23.6°<br>(6.81 N) | 1.26 up to 26°<br>(9.83 N) | 0.14 N | 0.37 N<br>(3.7 %) |
| [L15_R20_C10](2Dof_1stDof/2Dof_L15_R20_C10_1stDof_model.png) | 3 zones | 0.104 up to 4.7°<br>(0.49 N) | 0.452 up to 13.5°<br>(4.47 N) | 0.701 up to 27°<br>(13.93 N) | 0.19 N | 0.69 N<br>(4.7 %) |
| [L15_R20_C15](2Dof_1stDof/2Dof_L15_R20_C15_1stDof_model.png) | 3 zones | 0.142 up to 7.5°<br>(1.06 N) | 0.729 up to 26.5°<br>(14.92 N) | 1.91 up to 31°<br>(23.51 N) | 0.31 N | 0.79 N<br>(3.3 %) |
| [L15_R20_C20](2Dof_1stDof/2Dof_L15_R20_C20_1stDof_model.png) | 3 zones | 0.213 up to 6.3°<br>(1.34 N) | 1.04 up to 25.6°<br>(21.41 N) | 2.09 up to 29°<br>(28.52 N) | 0.26 N | 0.63 N<br>(2.2 %) |
| [L15_R20_C25](2Dof_1stDof/2Dof_L15_R20_C25_1stDof_model.png) | 3 zones | 0.172 up to 5.6°<br>(0.96 N) | 1.08 up to 25.9°<br>(22.89 N) | 2.42 up to 30°<br>(32.81 N) | 0.36 N | 0.85 N<br>(2.6 %) |
| [L15_R20_CL10_CR15](2Dof_1stDof/2Dof_L15_R20_CL10_CR15_1stDof_model.png) | 3 zones | 0.153 up to 8.4°<br>(1.29 N) | 0.715 up to 28.8°<br>(15.87 N) | 3.59 up to 34°<br>(34.54 N) | 0.48 N | 1.64 N<br>(4.5 %) |
| [L15_R20_CL10_CR20](2Dof_1stDof/2Dof_L15_R20_CL10_CR20_1stDof_model.png) | 3 zones | 0.141 up to 8.3°<br>(1.17 N) | 0.787 up to 26.4°<br>(15.41 N) | 1.91 up to 31°<br>(24.20 N) | 0.41 N | **1.78 N**<br>**(7.4 %)** |
| [L15_R20_CL10_CR25](2Dof_1stDof/2Dof_L15_R20_CL10_CR25_1stDof_model.png) | 3 zones | 0.160 up to 8.3°<br>(1.33 N) | 0.851 up to 27.9°<br>(18.01 N) | 2.90 up to 30°<br>(24.10 N) | 0.34 N | 0.94 N<br>(3.9 %) |
| [L15_R25_C15](2Dof_1stDof/2Dof_L15_R25_C15_1stDof_model.png) | 3 zones | 0.210 up to 5.7°<br>(1.20 N) | 0.990 up to 26.6°<br>(21.89 N) | 3.42 up to 29°<br>(30.10 N) | 0.33 N | 0.83 N<br>(2.7 %) |
| [L15_R30_C15](2Dof_1stDof/2Dof_L15_R30_C15_1stDof_model.png) | 2 zones | 0.291 up to 3.4°<br>(0.99 N) | 1.40 up to 23°<br>(28.43 N) |  | 0.45 N | 1.18 N<br>(4.0 %) |

![Symmetric center](2Dof_1stDof/Symmetric_center_comparison_1st_Dof_model.png)
![Asymmetric center](2Dof_1stDof/Asymmetric_center_comparison_1st_Dof_model.png)
![1st Dof configs](2Dof_1stDof/1st_Dof_configs_comparison_model.png)

## 5. 2Dof joints, 2nd Dof

### Symmetric joints: one model for both sides

Above the angle "Both sides measured up to", the model rests on one side only.

| Joint | Model | Zone 1 (N/deg) | Zone 2 (N/deg) | Zone 3 (N/deg) | Both sides measured up to | RMS error | Largest error |
|---|---|---|---|---|---|---|---|
| [L15_R20_C05](2Dof_2ndDof/2Dof_L15_R20_C05_2ndDof_model.png) | 3 zones | 0.0421 up to 25.6°<br>(1.08 N) | 0.171 up to 39.9°<br>(3.52 N) | 1.26 up to 42°<br>(6.17 N) | 37° | 0.15 N | **0.54 N**<br>**(8.7 %)** |
| [L15_R20_C10](2Dof_2ndDof/2Dof_L15_R20_C10_2ndDof_model.png) | 3 zones | 0.101 up to 11.6°<br>(1.17 N) | 0.341 up to 29.4°<br>(7.24 N) | 1.37 up to 34°<br>(13.54 N) | 31° | 0.24 N | 0.57 N<br>(4.1 %) |
| [L15_R20_C15](2Dof_2ndDof/2Dof_L15_R20_C15_2ndDof_model.png) | 2 zones | 0.121 up to 7.3°<br>(0.88 N) | 0.596 up to 30°<br>(14.41 N) |  | 29° | 0.20 N | 0.66 N<br>(4.4 %) |
| [L15_R20_C20](2Dof_2ndDof/2Dof_L15_R20_C20_2ndDof_model.png) | 2 zones | 0.244 up to 5.5°<br>(1.34 N) | 1.27 up to 24°<br>(24.84 N) |  | 23° | 0.39 N | 1.05 N<br>(4.1 %) |
| [L15_R20_C25](2Dof_2ndDof/2Dof_L15_R20_C25_2ndDof_model.png) | 2 zones | 0.268 up to 3.6°<br>(0.96 N) | 1.91 up to 17°<br>(26.56 N) |  | 14° | 0.43 N | 1.30 N<br>(4.8 %) |
| [L15_R25_C15](2Dof_2ndDof/2Dof_L15_R25_C15_2ndDof_model.png) | 3 zones | 0.140 up to 5.5°<br>(0.77 N) | 0.730 up to 21.9°<br>(12.74 N) | 1.45 up to 24°<br>(15.79 N) | 23° | 0.15 N | 0.28 N<br>(1.8 %) |
| [L15_R30_C15](2Dof_2ndDof/2Dof_L15_R30_C15_2ndDof_model.png) | 2 zones | 0.168 up to 4.3°<br>(0.72 N) | 0.796 up to 26°<br>(18.00 N) |  | 20° | 0.29 N | 0.80 N<br>(4.4 %) |

![Symmetric center](2Dof_2ndDof/Symmetric_center_comparison_2nd_Dof_model.png)
![1st Dof configs](2Dof_2ndDof/1st_Dof_configs_comparison_for_2nd_Dof_model.png)

### Asymmetric joints: one model per side

| Joint | Side | Model | Zone 1 (N/deg) | Zone 2 (N/deg) | Zone 3 (N/deg) | RMS error | Largest error |
|---|---|---|---|---|---|---|---|
| [L15_R20_CL10_CR15](2Dof_2ndDof/2Dof_L15_R20_CL10_CR15_2ndDof_model.png) | positive | 3 zones | 0.0862 up to 5.7°<br>(0.49 N) | 0.397 up to 21.1°<br>(6.61 N) | 0.737 up to 27°<br>(10.95 N) | 0.13 N | 0.30 N<br>(2.7 %) |
| [L15_R20_CL10_CR15](2Dof_2ndDof/2Dof_L15_R20_CL10_CR15_2ndDof_model.png) | negative | 3 zones | 0.110 up to 7.6°<br>(0.84 N) | 0.564 up to 23.5°<br>(9.80 N) | 0.994 up to 26°<br>(12.29 N) | 0.14 N | 0.32 N<br>(2.6 %) |
| [L15_R20_CL10_CR20](2Dof_2ndDof/2Dof_L15_R20_CL10_CR20_2ndDof_model.png) | positive | 3 zones | 0.0944 up to 6.5°<br>(0.61 N) | 0.661 up to 21.9°<br>(10.79 N) | 1.37 up to 24°<br>(13.67 N) | 0.16 N | 0.48 N<br>(3.5 %) |
| [L15_R20_CL10_CR20](2Dof_2ndDof/2Dof_L15_R20_CL10_CR20_2ndDof_model.png) | negative | 3 zones | 0.129 up to 5.5°<br>(0.71 N) | 0.710 up to 14.3°<br>(6.96 N) | 1.01 up to 27°<br>(19.78 N) | 0.30 N | 0.92 N<br>(4.4 %) |
| [L15_R20_CL10_CR25](2Dof_2ndDof/2Dof_L15_R20_CL10_CR25_2ndDof_model.png) | positive | 3 zones | 0.0997 up to 4.5°<br>(0.45 N) | 0.793 up to 17.6°<br>(10.84 N) | 1.49 up to 20°<br>(14.41 N) | 0.12 N | 0.31 N<br>(2.1 %) |
| [L15_R20_CL10_CR25](2Dof_2ndDof/2Dof_L15_R20_CL10_CR25_2ndDof_model.png) | negative | 2 zones | 0.189 up to 5.4°<br>(1.02 N) | 1.16 up to 17°<br>(14.48 N) |  | 0.25 N | 0.48 N<br>(3.4 %) |
| [PLA_CL15_CR45](2Dof_2ndDof/2Dof_PLA_CL15_CR45_2ndDof_model.png) | positive | 3 zones | 0.195 up to 5.6°<br>(1.09 N) | 1.37 up to 19.5°<br>(20.14 N) | 2.07 up to 24°<br>(29.45 N) | 0.24 N | 0.42 N<br>(1.4 %) |
| [PLA_CL15_CR45](2Dof_2ndDof/2Dof_PLA_CL15_CR45_2ndDof_model.png) | negative | 3 zones | 0.109 up to 8.3°<br>(0.90 N) | 0.431 up to 29.4°<br>(10.00 N) | 1.36 up to 33°<br>(14.89 N) | 0.14 N | 0.33 N<br>(2.2 %) |
| [PLA_CL20_CR40](2Dof_2ndDof/2Dof_PLA_CL20_CR40_2ndDof_model.png) | positive | 3 zones | 0.184 up to 7.3°<br>(1.34 N) | 0.909 up to 25.5°<br>(17.89 N) | 1.61 up to 28°<br>(21.91 N) | 0.23 N | 0.45 N<br>(2.0 %) |
| [PLA_CL20_CR40](2Dof_2ndDof/2Dof_PLA_CL20_CR40_2ndDof_model.png) | negative | 3 zones | 0.107 up to 8.5°<br>(0.91 N) | 0.562 up to 31.4°<br>(13.78 N) | 1.75 up to 36°<br>(21.83 N) | 0.25 N | 0.64 N<br>(2.8 %) |
| [PLA_CL25_CR35](2Dof_2ndDof/2Dof_PLA_CL25_CR35_2ndDof_model.png) | positive | 3 zones | 0.0695 up to 8.7°<br>(0.60 N) | 0.694 up to 24.8°<br>(11.78 N) | 1.06 up to 29°<br>(16.23 N) | 0.26 N | 0.66 N<br>(4.2 %) |
| [PLA_CL25_CR35](2Dof_2ndDof/2Dof_PLA_CL25_CR35_2ndDof_model.png) | negative | 3 zones | 0.133 up to 4.4°<br>(0.59 N) | 0.552 up to 27.5°<br>(13.34 N) | 1.42 up to 35°<br>(23.99 N) | 0.25 N | 0.83 N<br>(3.3 %) |

![Asymmetric center](2Dof_2ndDof/Asymmetric_center_comparison_2nd_Dof_model.png)
![Center offset](2Dof_2ndDof/Center_offset_comparison_2nd_Dof_model.png)

## 6. What the coefficients show

**1Dof joints.** The stiffness of zone 1 rises with both L and R:

| Zone 1 (N/deg) | R05 | R10 | R15 | R20 |
|---|---|---|---|---|
| L05 | 0.0305 | 0.101 | 0.212 | 0.342 |
| L10 | 0.105 | 0.232 | 0.390 | 0.574 |
| L15 | 0.185 | 0.352 | 0.531 | 0.670 |

- The R05 joints are soft up to 18 to 37°, then become 2.4 to 4 times stiffer.
- The R10, R15 and R20 joints are linear, or almost, up to 38 to 55°. Most of them then become 1.6 to 5 times stiffer.

**2Dof joints.** The stiffness of the main zone (zone 2) rises with the center thickness and with R:

| Zone 2 (N/deg) | R20_C05 | R20_C10 | R20_C15 | R20_C20 | R20_C25 | R25_C15 | R30_C15 |
|---|---|---|---|---|---|---|---|
| 1st Dof | 0.348 | 0.452 | 0.729 | 1.04 | 1.08 | 0.990 | 1.40 |
| 2nd Dof | 0.171 | 0.341 | 0.596 | 1.27 | 1.91 | 0.730 | 0.796 |

- The center thickness matters more for the 2nd Dof. Up to C15 the 2nd Dof is softer than the 1st Dof, from C20 it is stiffer.
- 1st Dof: the stiffer end starts at 24 to 29° for all the joints that reach it, except `C10`.
- 2nd Dof, `CL10_CRxx`: the negative side is stiffer. Zone 2 is 1.4 times stiffer for CR15 and 1.5 times for CR25. For CR20 the difference mostly appears above 14°.
- 2nd Dof, `PLA`: the positive side is stiffer, and the difference shrinks with the offset: zone 2 is 3.2 times stiffer for `CL15_CR45`, 1.6 times for `CL20_CR40` and 1.3 times for `CL25_CR35`.

## 7. Limits of the models

**Forces at small angles are probably too low.** In the data of the analysis, the force seems to arrive about 0.25 s late compared with the angle.

- *Why it is suspected:* the slow limit tests (about 1 deg/s, where a delay has almost no effect) needed about twice the force between 2 and 5°. Above 12° the difference is only about 10 % or less (medians of the joints).
- *Likely causes:* each force value is the mean of 20 readings taken over the previous 0.2 s, and the synchronization places the first visible motion of the joint at the time of the motor command, although the joint reacts a little later.
- *Effect on the models:* the start angle of the 1Dof joints (about 1°) is probably not real, and the soft start of the 2Dof joints is probably stiffer than written here (1.2 to 2.6 times stiffer after a correction of 0.25 s). The stiffness of the main zone is reliable: correcting a delay of 0.25 s changes it by 3 % (median), and by less than 5 % for 31 of the 41 models. The last zones can change more.
- *What was done:* nothing was corrected here, the models follow the data of the analysis. The same models with a correction of 0.25 s are in [the main folder](../mathematical_models/mathematical_models.md).

**`PLA_CL20_CR40` and `PLA_CL25_CR35`, positive side: forces probably too low.** The synchronization is off in several positions (`project_context.md`, section 14.10). With one offset per run, these forces would rise by about 18 % and 24 %. In the slow limit tests, the positive side of the three `PLA` joints needed 1.4 to 1.5 times the force of the model.

**Only while the joint is bending.** During the hold and the return the force is different. Measured force divided by the force of the model at the same angle (median of the joints):

| | 1Dof | 1st Dof | 2nd Dof |
|---|---|---|---|
| Peak, just after the motor stops | 1.14 | 1.25 | 1.25 |
| After 15 s of hold | 0.89 | 0.94 | 0.95 |
| Return, at 60 % of the hold angle | 0.54 | 0.79 | 0.73 |

The peak is higher for the negative side of `C05` (2.3) and for the positive side of `PLA_CL20_CR40` and `PLA_CL25_CR35` (1.4 and 1.5).

**Only inside the measured range.** The last angle of a model is the largest angle measured while bending, not the mechanical limit of the joint.

**The last zone is the least certain.** It often rests on one or two positions (points without a bar in the figures). When the positions used for the fit are drawn at random, its stiffness varies by about 13 % (median of the standard deviations), and by up to 48 % in the worst case. The main zone varies by 2 % or less for the 1Dof joints, 1 to 8 % for the 1st Dof and 1 to 17 % for the 2nd Dof.

**Two models are above 5 % of error.**

- `C05`, 2nd Dof: above about 32° the negative side stiffens earlier than the positive side, and the common model lies between them. At 37° the negative side needs 1.6 N more than the model.
- `CL10_CR20`, 1st Dof: the error comes from one angle (29°), where the measured mean jumps.

**One pull is not the mean.** For a given force, the angle of a single pull is typically 0.6 to 1.2° away from the model (RMS). It is 1.5 to 2.4° for `C05` and `C10` (2nd Dof) and for the positive side of `PLA_CL20_CR40` and `PLA_CL25_CR35`.

## 8. How the models were fitted

1. For each position, the force needed to reach 1, 2, 3, ... degrees was read on the outbound movement, with the same method as the "force to reach an angle" plots of the analysis.
2. These forces were averaged over the positions. For the symmetric joints, both sides count the same.
3. The zones were fitted by least squares on the force, with limits rounded to 0.1° and stiffness to 3 digits.
4. The model with the fewest zones was kept if its RMS error is below 2.5 % and its largest error below 5 % of the largest force. Otherwise it has 3 zones, the maximum.

Single functions were also tried on the same curves, with the same error limits:

| Function | Coefficients | Models within the limits |
|---|---|---|
| **Linear zones (chosen)** | 2 to 6 | **39 of 41** |
| One line with a start angle | 2 | 7 of 41 |
| Exponential, a · (exp(θ/b) − 1) | 2 | 7 of 41 |
| Power law, a · θ^b | 2 | 15 of 41 |
| Polynomial of degree 3 | 3 | 20 of 41 |
| Polynomial of degree 5 | 5 | 39 of 41 |

Degree 5 is as accurate, but its coefficients have no physical meaning and it cannot be inverted by hand. These polynomials are in [another folder](../mathematical_models_polynomial/mathematical_models.md).

**Files**

- `../mathematical_models/fit_models.py`: fits the models, writes the CSV and draws the figures of the three solutions, each in its folder. The settings are at the top. Run it from the root of the repository with `python analysis/mathematical_models/fit_models.py`. It does not update the description files.
- `model_coefficients.csv`: one row per zone, with the limits, the stiffness, the errors and R².
- `1Dof/`, `2Dof_1stDof/`, `2Dof_2ndDof/`: one figure per joint, and the comparisons of `comparison.txt`.
