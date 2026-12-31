# Mathematical models of the joints: polynomials of degree 5

This file describes the same 41 curves as the [first solution](../mathematical_models_no_correction/mathematical_models.md), with one polynomial per curve instead of linear zones:

**F = a1·θ + a2·θ² + a3·θ³ + a4·θ⁴ + a5·θ⁵**, with F in N and θ in deg, from 0° to the last angle of the tables.

The data are those of the first solution, without the correction of the delay, so that only the function changes. In the figure of each joint, the dashed line is the model with linear zones.

**In short:** the polynomials are about as accurate as the linear zones, but they are harder to read and to use. The linear zones remain the better choice to understand and compare the joints. A polynomial is useful if a smooth curve is needed, for example in a controller.

## 1. Differences with the linear zones

| | Linear zones | Polynomial |
|---|---|---|
| RMS error, in % of the largest force (median) | 1.2 % | 1.0 % |
| Largest error, in % of the largest force (median) | 3.4 % | 2.8 % |
| Models with a largest error above 5 % | 2 | 2 (the same ones) |
| Error on a position left out of the fit (median) | 2.3 % | 2.0 % |
| Coefficients per model | 2 to 6 | 5 |
| Stiffness | one value per zone | changes at every angle, must be calculated |
| Angle for a given force | one formula | must be searched numerically |

- **Accuracy:** the RMS error of the polynomial is lower for 31 of the 41 models, but only slightly.
- **Shape:** the polynomial follows progressive changes better. For example, the largest error of `C15` (2nd Dof) is 1.7 % instead of 4.4 %, and that of `1Dof_L10_R20` is 2.0 % instead of 3.4 %. It rounds off the sharp bends: 4.5 % instead of 3.2 % for `1Dof_L15_R20`.
- **Coefficients:** they have no physical meaning and cannot be compared between joints. Large terms cancel each other: for `1Dof_L15_R20` at 50°, the five terms are 32, 3, 59, −177 and 123 N, for a total of 41 N. All the digits are therefore needed.
- **Small angles:** 10 of the 41 polynomials go slightly below 0 N during the first 1 to 3° (0.08 N at most).
- **Outside the measured range:** a polynomial must not be used. 5° after the last angle, they give 1.1 to 2.5 times the last force.

The limits of the first solution also apply here ([section 7](../mathematical_models_no_correction/mathematical_models.md#7-limits-of-the-models)): forces probably too low at small angles, bending movement only, end of the curves less certain.

## 2. How to use a polynomial

```python
import numpy as np
import pandas as pd

models = pd.read_csv("analysis/mathematical_models_polynomial/model_coefficients.csv")

def polynomial(joint, side="-"):        # 2nd Dof: side = "both", "positive" or "negative"
    m = models[(models["joint"] == joint) & (models["side"] == side)].iloc[0]
    return np.poly1d([m["a5"], m["a4"], m["a3"], m["a2"], m["a1"], 0]), m["angle_to_deg"]

force, last_angle = polynomial("1Dof_L10_R10")
print(force(50))                        # force needed for 50 deg: 14.84 N (linear zones: 15.06 N)
print(force.deriv()(50))                # stiffness at 50 deg: 0.700 N/deg (linear zones: 0.654 N/deg)

angles = np.linspace(0, last_angle, 1000)
print(np.interp(5, force(angles), angles))      # angle reached with 5 N: 22.5 deg (linear zones: 22.7 deg)
```

`model_coefficients.csv` has one row per polynomial, with the last angle, the force at this angle, the coefficients a1 to a5, the errors and R².

## 3. 1Dof joints

Click on a joint to see its figure. The header of each column gives the factor of the coefficients: for `L05_R05`, a2 = 2.99626 · 10⁻³. The errors compare the polynomial with the mean of the positions; the percentage is relative to the largest force.

| Joint | Up to | a1 | a2 (·10⁻³) | a3 (·10⁻⁴) | a4 (·10⁻⁵) | a5 (·10⁻⁷) | RMS error | Largest error | Largest error, linear zones |
|---|---|---|---|---|---|---|---|---|---|
| [L05_R05](1Dof/1Dof_L05_R05_model.png) | 59° | 0.0112696 | 2.99626 | -1.80537 | 0.415237 | -0.280614 | 0.04 N | 0.14 N<br>(3.1 %) | 0.13 N<br>(3.0 %) |
| [L05_R10](1Dof/1Dof_L05_R10_model.png) | 59° | 0.108504 | -3.52216 | 2.23930 | -0.489665 | 0.370371 | 0.08 N | 0.20 N<br>(2.7 %) | 0.20 N<br>(2.7 %) |
| [L05_R15](1Dof/1Dof_L05_R15_model.png) | 60° | 0.190827 | -1.73342 | 1.68460 | -0.444099 | 0.380680 | 0.13 N | 0.40 N<br>(2.9 %) | 0.44 N<br>(3.2 %) |
| [L05_R20](1Dof/1Dof_L05_R20_model.png) | 59° | 0.261456 | 6.32326 | -1.89066 | 0.169915 | 0.0300270 | 0.27 N | 0.94 N<br>(4.2 %) | 0.85 N<br>(3.8 %) |
| [L10_R05](1Dof/1Dof_L10_R05_model.png) | 54° | 0.171855 | -18.5418 | 11.7370 | -2.43474 | 1.79596 | 0.17 N | 0.55 N<br>(3.5 %) | 0.54 N<br>(3.4 %) |
| [L10_R10](1Dof/1Dof_L10_R10_model.png) | 55° | 0.0873610 | 20.6684 | -10.6420 | 2.12440 | -1.31040 | 0.13 N | 0.38 N<br>(2.0 %) | 0.59 N<br>(3.1 %) |
| [L10_R15](1Dof/1Dof_L10_R15_model.png) | 55° | 0.403256 | -11.6008 | 11.4141 | -3.75656 | 3.93638 | 0.33 N | 1.27 N<br>(4.0 %) | 1.41 N<br>(4.5 %) |
| [L10_R20](1Dof/1Dof_L10_R20_model.png) | 48° | 0.423589 | 39.0170 | -23.6800 | 5.23045 | -3.84015 | 0.23 N | 0.58 N<br>(2.0 %) | 0.97 N<br>(3.4 %) |
| [L15_R05](1Dof/1Dof_L15_R05_model.png) | 55° | 0.198355 | -17.3828 | 14.5972 | -3.43146 | 2.66397 | 0.18 N | 0.82 N<br>(3.8 %) | 0.77 N<br>(3.6 %) |
| [L15_R10](1Dof/1Dof_L15_R10_model.png) | 54° | 0.203579 | 21.2916 | -11.9859 | 2.67974 | -1.88196 | 0.20 N | 0.65 N<br>(2.5 %) | 0.90 N<br>(3.5 %) |
| [L15_R15](1Dof/1Dof_L15_R15_model.png) | 52° | 0.558095 | -14.2918 | 12.3494 | -3.98699 | 4.28391 | 0.51 N | 1.43 N<br>(3.9 %) | 0.98 N<br>(2.7 %) |
| [L15_R20](1Dof/1Dof_L15_R20_model.png) | 50° | 0.647744 | 1.30800 | 4.73135 | -2.83421 | 3.94851 | 0.52 N | 1.89 N<br>(4.5 %) | 1.32 N<br>(3.2 %) |

![L05 joints](1Dof/L05_joints_comparison_model.png)
![L10 joints](1Dof/L10_joints_comparison_model.png)
![L15 joints](1Dof/L15_joints_comparison_model.png)

The same models grouped by R: [R05](1Dof/R05_joints_comparison_model.png), [R10](1Dof/R10_joints_comparison_model.png), [R15](1Dof/R15_joints_comparison_model.png), [R20](1Dof/R20_joints_comparison_model.png).

## 4. 2Dof joints, 1st Dof

| Joint | Up to | a1 | a2 (·10⁻³) | a3 (·10⁻⁴) | a4 (·10⁻⁵) | a5 (·10⁻⁷) | RMS error | Largest error | Largest error, linear zones |
|---|---|---|---|---|---|---|---|---|---|
| [L15_R20_C05](2Dof_1stDof/2Dof_L15_R20_C05_1stDof_model.png) | 26° | 0.194109 | -43.5757 | 81.8853 | -45.9958 | 84.5700 | 0.11 N | 0.28 N<br>(2.8 %) | 0.37 N<br>(3.7 %) |
| [L15_R20_C10](2Dof_1stDof/2Dof_L15_R20_C10_1stDof_model.png) | 27° | 0.0892208 | 1.96872 | 30.3209 | -16.5584 | 26.9517 | 0.18 N | 0.46 N<br>(3.2 %) | 0.69 N<br>(4.7 %) |
| [L15_R20_C15](2Dof_1stDof/2Dof_L15_R20_C15_1stDof_model.png) | 31° | 0.0954417 | -19.0936 | 68.0564 | -35.7944 | 58.3873 | 0.20 N | 0.56 N<br>(2.3 %) | 0.79 N<br>(3.3 %) |
| [L15_R20_C20](2Dof_1stDof/2Dof_L15_R20_C20_1stDof_model.png) | 29° | 0.000444924 | 27.7507 | 52.1236 | -36.7720 | 67.3641 | 0.17 N | 0.47 N<br>(1.6 %) | 0.63 N<br>(2.2 %) |
| [L15_R20_C25](2Dof_1stDof/2Dof_L15_R20_C25_1stDof_model.png) | 30° | -0.0551313 | 60.1371 | 17.7683 | -22.3194 | 46.6007 | 0.33 N | 1.20 N<br>(3.6 %) | 0.85 N<br>(2.6 %) |
| [L15_R20_CL10_CR15](2Dof_1stDof/2Dof_L15_R20_CL10_CR15_1stDof_model.png) | 34° | 0.205049 | -63.4023 | 113.374 | -54.1282 | 83.6342 | 0.29 N | 0.85 N<br>(2.4 %) | 1.64 N<br>(4.5 %) |
| [L15_R20_CL10_CR20](2Dof_1stDof/2Dof_L15_R20_CL10_CR20_1stDof_model.png) | 31° | 0.00637093 | -5.35630 | 57.5662 | -31.3913 | 51.6315 | 0.46 N | **2.20 N**<br>**(9.2 %)** | **1.78 N**<br>**(7.4 %)** |
| [L15_R20_CL10_CR25](2Dof_1stDof/2Dof_L15_R20_CL10_CR25_1stDof_model.png) | 30° | 0.111392 | -34.4646 | 91.6697 | -46.5190 | 74.3427 | 0.29 N | 0.76 N<br>(3.1 %) | 0.94 N<br>(3.9 %) |
| [L15_R25_C15](2Dof_1stDof/2Dof_L15_R25_C15_1stDof_model.png) | 29° | 0.135040 | 1.77570 | 77.4618 | -49.4627 | 90.3100 | 0.32 N | 0.72 N<br>(2.4 %) | 0.83 N<br>(2.7 %) |
| [L15_R30_C15](2Dof_1stDof/2Dof_L15_R30_C15_1stDof_model.png) | 23° | 0.158695 | 73.4277 | 73.8144 | -80.2948 | 188.991 | 0.29 N | 0.76 N<br>(2.6 %) | 1.18 N<br>(4.0 %) |

![Symmetric center](2Dof_1stDof/Symmetric_center_comparison_1st_Dof_model.png)
![Asymmetric center](2Dof_1stDof/Asymmetric_center_comparison_1st_Dof_model.png)
![1st Dof configs](2Dof_1stDof/1st_Dof_configs_comparison_model.png)

## 5. 2Dof joints, 2nd Dof

### Symmetric joints: one model for both sides

| Joint | Up to | a1 | a2 (·10⁻³) | a3 (·10⁻⁴) | a4 (·10⁻⁵) | a5 (·10⁻⁷) | RMS error | Largest error | Largest error, linear zones |
|---|---|---|---|---|---|---|---|---|---|
| [L15_R20_C05](2Dof_2ndDof/2Dof_L15_R20_C05_2ndDof_model.png) | 42° | 0.0782276 | -12.0158 | 10.2715 | -3.34633 | 3.93639 | 0.25 N | **0.72 N**<br>**(11.6 %)** | **0.54 N**<br>**(8.7 %)** |
| [L15_R20_C10](2Dof_2ndDof/2Dof_L15_R20_C10_2ndDof_model.png) | 34° | 0.0547175 | -6.51072 | 21.6812 | -11.1311 | 18.2425 | 0.11 N | 0.42 N<br>(3.0 %) | 0.57 N<br>(4.1 %) |
| [L15_R20_C15](2Dof_2ndDof/2Dof_L15_R20_C15_2ndDof_model.png) | 30° | -0.0339217 | 21.6029 | 18.2309 | -13.4908 | 23.3204 | 0.09 N | 0.26 N<br>(1.7 %) | 0.66 N<br>(4.4 %) |
| [L15_R20_C20](2Dof_2ndDof/2Dof_L15_R20_C20_2ndDof_model.png) | 24° | -0.102640 | 94.6393 | -0.925036 | -20.0204 | 51.7439 | 0.25 N | 0.78 N<br>(3.0 %) | 1.05 N<br>(4.1 %) |
| [L15_R20_C25](2Dof_2ndDof/2Dof_L15_R20_C25_2ndDof_model.png) | 17° | -0.255267 | 202.700 | 36.7646 | -119.023 | 378.824 | 0.39 N | 1.24 N<br>(4.6 %) | 1.30 N<br>(4.8 %) |
| [L15_R25_C15](2Dof_2ndDof/2Dof_L15_R25_C15_2ndDof_model.png) | 24° | 0.00893124 | 18.3275 | 52.8784 | -41.5946 | 87.7527 | 0.11 N | 0.26 N<br>(1.6 %) | 0.28 N<br>(1.8 %) |
| [L15_R30_C15](2Dof_2ndDof/2Dof_L15_R30_C15_2ndDof_model.png) | 26° | 0.0186470 | 53.3526 | 8.99105 | -17.3145 | 37.7424 | 0.25 N | 0.62 N<br>(3.4 %) | 0.80 N<br>(4.4 %) |

![Symmetric center](2Dof_2ndDof/Symmetric_center_comparison_2nd_Dof_model.png)
![1st Dof configs](2Dof_2ndDof/1st_Dof_configs_comparison_for_2nd_Dof_model.png)

### Asymmetric joints: one model per side

| Joint | Side | Up to | a1 | a2 (·10⁻³) | a3 (·10⁻⁴) | a4 (·10⁻⁵) | a5 (·10⁻⁷) | RMS error | Largest error | Largest error, linear zones |
|---|---|---|---|---|---|---|---|---|---|---|
| [L15_R20_CL10_CR15](2Dof_2ndDof/2Dof_L15_R20_CL10_CR15_2ndDof_model.png) | positive | 27° | -0.0384748 | 31.8328 | -3.05377 | -5.11558 | 15.4906 | 0.09 N | 0.30 N<br>(2.7 %) | 0.30 N<br>(2.7 %) |
| [L15_R20_CL10_CR15](2Dof_2ndDof/2Dof_L15_R20_CL10_CR15_2ndDof_model.png) | negative | 26° | 0.0602342 | -12.0728 | 51.1315 | -27.9832 | 47.8511 | 0.09 N | 0.24 N<br>(2.0 %) | 0.32 N<br>(2.6 %) |
| [L15_R20_CL10_CR20](2Dof_2ndDof/2Dof_L15_R20_CL10_CR20_2ndDof_model.png) | positive | 24° | 0.0166177 | -11.6274 | 78.8238 | -50.2990 | 97.7267 | 0.14 N | 0.48 N<br>(3.5 %) | 0.48 N<br>(3.5 %) |
| [L15_R20_CL10_CR20](2Dof_2ndDof/2Dof_L15_R20_CL10_CR20_2ndDof_model.png) | negative | 27° | 0.0543993 | 8.06435 | 44.1599 | -25.2437 | 41.8983 | 0.27 N | 0.79 N<br>(3.8 %) | 0.92 N<br>(4.4 %) |
| [L15_R20_CL10_CR25](2Dof_2ndDof/2Dof_L15_R20_CL10_CR25_2ndDof_model.png) | positive | 20° | -0.0699578 | 29.3640 | 92.0749 | -89.8237 | 231.857 | 0.12 N | 0.32 N<br>(2.2 %) | 0.31 N<br>(2.1 %) |
| [L15_R20_CL10_CR25](2Dof_2ndDof/2Dof_L15_R20_CL10_CR25_2ndDof_model.png) | negative | 17° | -0.0350933 | 31.9456 | 77.9371 | -52.7977 | 80.4264 | 0.16 N | 0.33 N<br>(2.3 %) | 0.48 N<br>(3.4 %) |
| [PLA_CL15_CR45](2Dof_2ndDof/2Dof_PLA_CL15_CR45_2ndDof_model.png) | positive | 24° | -0.152314 | 62.6110 | 73.3967 | -66.4154 | 146.165 | 0.23 N | 0.47 N<br>(1.6 %) | 0.42 N<br>(1.4 %) |
| [PLA_CL15_CR45](2Dof_2ndDof/2Dof_PLA_CL15_CR45_2ndDof_model.png) | negative | 33° | 0.0929003 | -16.0854 | 40.4236 | -19.5988 | 29.7851 | 0.08 N | 0.20 N<br>(1.3 %) | 0.33 N<br>(2.2 %) |
| [PLA_CL20_CR40](2Dof_2ndDof/2Dof_PLA_CL20_CR40_2ndDof_model.png) | positive | 28° | 0.00650081 | 11.5775 | 51.7034 | -31.6828 | 54.5115 | 0.17 N | 0.44 N<br>(2.0 %) | 0.45 N<br>(2.0 %) |
| [PLA_CL20_CR40](2Dof_2ndDof/2Dof_PLA_CL20_CR40_2ndDof_model.png) | negative | 36° | 0.0198042 | 0.600108 | 29.9642 | -15.4741 | 23.2701 | 0.10 N | 0.28 N<br>(1.3 %) | 0.64 N<br>(2.8 %) |
| [PLA_CL25_CR35](2Dof_2ndDof/2Dof_PLA_CL25_CR35_2ndDof_model.png) | positive | 29° | -0.0207769 | -5.78488 | 42.8592 | -20.5817 | 30.5631 | 0.25 N | 0.77 N<br>(4.9 %) | 0.66 N<br>(4.2 %) |
| [PLA_CL25_CR35](2Dof_2ndDof/2Dof_PLA_CL25_CR35_2ndDof_model.png) | negative | 35° | -0.0817177 | 76.6489 | -39.4387 | 7.80319 | -2.73785 | 0.16 N | 0.50 N<br>(2.0 %) | 0.83 N<br>(3.3 %) |

![Asymmetric center](2Dof_2ndDof/Asymmetric_center_comparison_2nd_Dof_model.png)
![Center offset](2Dof_2ndDof/Center_offset_comparison_2nd_Dof_model.png)

## 6. How the polynomials were fitted

By least squares on the same mean curves as the linear zones, with 0 N at 0°. The script `../mathematical_models/fit_models.py` writes this folder. The degree (`POLYNOMIAL_DEGREE`) and the delay to correct (`delay_s`) are set at its top. It does not update this file.
