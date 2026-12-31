# General model of the 2Dof joints, 2nd Dof

This model predicts the angle vs force curve of a 2Dof joint bent in its 2nd direction, from its geometry only. It therefore also works for a joint that was never measured. One single model describes the three kinds of joints: symmetric (`C15`), asymmetric (`CL10_CR20`), and with a center that is not in the middle of the two strings (`PLA_CL20_CR40`). The inputs are:

| Input | Meaning | In the name of the joint |
|---|---|---|
| **x** | cells on the left, 1st direction | `L15`: x = 1.5 |
| **y** | cells on the right, 1st direction | `R20`: y = 2.0 |
| **cL** | cells on the left, 2nd direction | `CL10`: cL = 1.0 |
| **cR** | cells on the right, 2nd direction | `CR25`: cR = 2.5 |
| **DL** | distance from the left string to the center, in cells | 3.0 for all the joints except the `PLA` ones |
| **DR** | distance from the right string to the center, in cells | 3.0 for all the joints except the `PLA` ones |

- **Cells** are counted from the center. `C15` alone means the same number on both sides: cL = cR = 1.5.
- **`PLA` joints:** their name gives the distances of the strings, not the cells. `PLA_CL20_CR40` has DL = 2.0 and DR = 4.0. The cells of the three `PLA` joints are those of `L15_R20_C15`: x = 1.5, y = 2.0, cL = cR = 1.5.
- **Sides:** on the positive side, the left string pulls and the joint bends to the left. On the negative side, the right string pulls.

The results in short:

- **Main result:** the 13 measured joints follow the same curve on both sides. Only its stiffness changes, and one formula gives this stiffness.
- **One model is enough:** separate models for the three kinds of joints are not better (section 4).
- **Accuracy:** for a given force, the predicted angle is about 1.2° away from the measured one (RMS). For a joint that was not used to make the model, it is 1.3°, or 1.5° if the formulas are also chosen without this joint (section 8). The models fitted on each joint are at 0.7°.
- **Main limits:** the effect of the C cells is well covered, but only three combinations of L and R were measured, all with `L15`. The end of the curve, above 32°, rests on five joints only (section 9).

## 1. The model

The joint is soft at the start of the pull and becomes stiffer while it bends: the force grows like the angle to the power 3/2. Above an angle called the **knee**, the curve becomes a straight line that is about 5 times steeper.

| | Formula | Constants |
|---|---|---|
| Lever arm of the string that pulls (cells) | left string: **A = DL + (cR − cL) / 3**<br>right string: **A = DR − (cR − cL) / 3** | – |
| Stiffness (N/deg<sup>3/2</sup>) | **k = a · (x + y) · (cL² + cR²) · [1 + 0.1 · (cL + cR)] / A** | a = 0.0178 |
| Angle of the knee (deg) | **θk** = constant | θk = 31.9 |
| Stiffness above the knee (N/deg) | **k2 = e · k** | e = 43.8 |

The force at the knee is Fk = k · θk<sup>3/2</sup> = 180.2 · k. The string force F and the angle θ, counted from the position of the joint just before the pull, are then linked by:

| | Up to the knee | Above the knee |
|---|---|---|
| Angle reached with a force F | **θ = (F / k)<sup>2/3</sup>** | **θ = θk + (F − Fk) / k2** |
| Force needed for an angle θ | **F = k · θ<sup>3/2</sup>** | **F = Fk + k2 · (θ − θk)** |

What the formula of k means:

- **Lever arm A.** This is the distance between the string that pulls and the point around which the joint turns. With the same cells on both sides, this point is the center. Otherwise, it moves towards the side with more cells, by one third of the difference. A string with a longer lever arm needs less force.
- **C cells.** The stiffness grows with the square of the number of cells of each side. The factor 1 + 0.1 · (cL + cR) is a small correction.
- **L and R cells.** The stiffness is proportional to their total.

For a symmetric joint with DL = DR = 3.0, A is 3.0 for both strings, so both sides have the same curve.

**Groups:** none. The C cells do not need any (6.9). For the L and R cells, there might be groups, but more combinations would have to be measured to know it. This is not analyzed for now.

**Where the model can be used:** around the geometries that were measured.

- `L15` with `R20` to `R30`
- 0.5 to 2.5 cells on each side of the 2nd direction
- strings at 1.5 to 4.5 cells from the center
- angles up to about 30°, and less for the stiffest joints: `C20` was measured up to 24° and `C25` up to 17°

## 2. How to use it

**Example, `L15_R20_CL10_CR20` pulled with 8 N:** x = 1.5, y = 2.0, cL = 1.0, cR = 2.0 and DL = DR = 3.0. The two strings have different lever arms, so each side has its own curve.

| | Left string (positive side) | Right string (negative side) |
|---|---|---|
| Lever arm | A = 3.0 + (2.0 − 1.0) / 3 = 3.333 | A = 3.0 − (2.0 − 1.0) / 3 = 2.667 |
| Stiffness | k = 0.0178 · 3.5 · (1² + 2²) · 1.3 / 3.333 = 0.1215 | k = 0.0178 · 3.5 · (1² + 2²) · 1.3 / 2.667 = 0.1519 |
| Force at the knee | Fk = 180.2 · 0.1215 = 21.9 N | Fk = 180.2 · 0.1519 = 27.4 N |
| Angle for 8 N (below Fk) | θ = (8 / 0.1215)<sup>2/3</sup> = 16.3° | θ = (8 / 0.1519)<sup>2/3</sup> = 14.1° |
| Model fitted on this joint | 16.1° | 13.5° |

**Above the knee, `L15_R20_C10` pulled with 12 N:**

- k = 0.0178 · 3.5 · (1² + 1²) · 1.2 / 3.0 = 0.04984 N/deg<sup>3/2</sup>
- Fk = 180.2 · 0.04984 = 8.98 N, so 12 N is above the knee
- k2 = 43.8 · 0.04984 = 2.183 N/deg
- θ = 31.9 + (12 − 8.98) / 2.183 = 33.3°. The model fitted on this joint gives 31.9°.

In Python:

```python
KNEE = 31.9                                               # angle of the knee (deg)

def stiffness(x, y, cl, cr, dl=3.0, dr=3.0, string="left"):       # cells, distances of the strings, string that pulls
    shift = (cr - cl) / 3                                 # point around which the joint turns, to the right of the center
    lever_arm = dl + shift if string == "left" else dr - shift
    return 0.0178 * (x + y) * (cl ** 2 + cr ** 2) * (1 + 0.1 * (cl + cr)) / lever_arm

def angle_from_force(force, k):
    knee_force = k * KNEE ** 1.5
    return (force / k) ** (2 / 3) if force <= knee_force else KNEE + (force - knee_force) / (43.8 * k)

def force_from_angle(angle, k):
    return k * min(angle, KNEE) ** 1.5 + 43.8 * k * max(angle - KNEE, 0)

k = stiffness(1.5, 2.0, 1.0, 2.0, string="left")          # L15_R20_CL10_CR20, positive side
print(angle_from_force(8, k))                             # angle for 8 N: 16.3 deg
k = stiffness(1.5, 2.0, 1.5, 1.5, 2.0, 4.0, "right")      # PLA_CL20_CR40, negative side
print(force_from_angle(20, k))                            # force for 20 deg: 8.1 N
```

## 3. Comparison with the fitted models

The fitted models are the ones of [mathematical_models.md](mathematical_models.md), section 5.

![All the joints](2Dof_2ndDof_general_model/overview_general_model.png)

- **Side:** a symmetric joint has one model for both sides. The other joints have one per side.
- **k:** the formula first, then the best value for this side, which is the k that gives the smallest error with the same θk and e.
- **Forces:** the general model first, then the model fitted on the joint.
- **Errors:** difference between the angle of the model and the measured angle, for the same force (RMS). The last column is the largest one, with its sign.
- **Without this joint:** the general model is made again with the 12 other joints, then it predicts this one. This is the error to expect for a new joint.

| Joint | Side | k (N/deg<sup>3/2</sup>) | Force at 10° (N) | Force at 20° (N) | Error, fitted model | Error, general model | Error, without this joint | Largest error of the general model |
|---|---|---|---|---|---|---|---|---|
| [L15_R20_C05](2Dof_2ndDof_general_model/2Dof_L15_R20_C05_2ndDof_general_model.png) | both | 0.0114 / 0.0117 | 0.36 / 0.50 | 1.0 / 1.0 | 1.7° | 1.8° | 2.4° | −3.8° at 3.7 N |
| [L15_R20_C10](2Dof_2ndDof_general_model/2Dof_L15_R20_C10_2ndDof_general_model.png) | both | 0.0498 / 0.0512 | 1.6 / 1.6 | 4.5 / 4.6 | 1.2° | 1.0° | 1.2° | +3.3° at 8.7 N |
| [L15_R20_C15](2Dof_2ndDof_general_model/2Dof_L15_R20_C15_2ndDof_general_model.png) | both | 0.121 / 0.101 | 3.8 / 3.3 | 10.9 / 9.4 | 0.5° | 2.1° | 2.3° | −4.0° at 15.2 N |
| [L15_R20_C20](2Dof_2ndDof_general_model/2Dof_L15_R20_C20_2ndDof_general_model.png) | both | 0.233 / 0.242 | 7.4 / 8.5 | 20.8 / 21.2 | 0.4° | 0.7° | 0.7° | +1.2° at 15.2 N |
| [L15_R20_C25](2Dof_2ndDof_general_model/2Dof_L15_R20_C25_2ndDof_general_model.png) | both | 0.389 / 0.449 | 12.3 / 15.0 | 34.8 / not measured | 0.3° | 1.0° | 1.1° | +1.8° at 24.4 N |
| [L15_R20_CL10_CR15](2Dof_2ndDof_general_model/2Dof_L15_R20_CL10_CR15_2ndDof_general_model.png) | positive | 0.0799 / 0.0823 | 2.5 / 2.8 | 7.1 / 6.9 | 0.3° | 0.5° | 0.6° | +1.9° at 12.4 N |
| [L15_R20_CL10_CR15](2Dof_2ndDof_general_model/2Dof_L15_R20_CL10_CR15_2ndDof_general_model.png) | negative | 0.0893 / 0.0968 | 2.8 / 2.8 | 8.0 / 8.9 | 0.4° | 0.9° | 1.0° | +1.8° at 13.1 N |
| [L15_R20_CL10_CR20](2Dof_2ndDof_general_model/2Dof_L15_R20_CL10_CR20_2ndDof_general_model.png) | positive | 0.121 / 0.121 | 3.8 / 3.8 | 10.9 / 10.7 | 0.4° | 0.7° | 0.7° | −1.6° at 0.5 N |
| [L15_R20_CL10_CR20](2Dof_2ndDof_general_model/2Dof_L15_R20_CL10_CR20_2ndDof_general_model.png) | negative | 0.152 / 0.153 | 4.8 / 4.7 | 13.6 / 14.1 | 0.4° | 0.4° | 0.4° | +0.8° at 14.4 N |
| [L15_R20_CL10_CR25](2Dof_2ndDof_general_model/2Dof_L15_R20_CL10_CR25_2ndDof_general_model.png) | positive | 0.174 / 0.171 | 5.5 / 5.7 | 15.6 / 15.6 | 0.2° | 0.5° | 0.5° | −1.1° at 0.4 N |
| [L15_R20_CL10_CR25](2Dof_2ndDof_general_model/2Dof_L15_R20_CL10_CR25_2ndDof_general_model.png) | negative | 0.244 / 0.229 | 7.7 / 7.6 | 21.8 / not measured | 0.3° | 0.7° | 0.7° | −1.1° at 1.2 N |
| [L15_R25_C15](2Dof_2ndDof_general_model/2Dof_L15_R25_C15_2ndDof_general_model.png) | both | 0.139 / 0.143 | 4.4 / 4.9 | 12.4 / 12.7 | 0.4° | 0.5° | 0.6° | +1.1° at 5.9 N |
| [L15_R30_C15](2Dof_2ndDof_general_model/2Dof_L15_R30_C15_2ndDof_general_model.png) | both | 0.156 / 0.169 | 4.9 / 6.2 | 14.0 / 14.3 | 0.5° | 1.2° | 1.2° | +1.9° at 8.1 N |
| [PLA_CL15_CR45](2Dof_2ndDof_general_model/2Dof_PLA_CL15_CR45_2ndDof_general_model.png) | positive | 0.243 / 0.269 | 7.7 / 9.0 | 21.7 / 23.4 | 0.3° | 1.2° | 1.1° | +2.0° at 32.2 N |
| [PLA_CL15_CR45](2Dof_2ndDof_general_model/2Dof_PLA_CL15_CR45_2ndDof_general_model.png) | negative | 0.0810 / 0.0700 | 2.6 / 2.1 | 7.2 / 6.4 | 0.3° | 1.6° | 1.7° | −3.0° at 9.5 N |
| [PLA_CL20_CR40](2Dof_2ndDof_general_model/2Dof_PLA_CL20_CR40_2ndDof_general_model.png) | positive | 0.182 / 0.182 | 5.8 / 6.2 | 16.3 / 16.2 | 0.3° | 0.6° | 0.6° | +1.2° at 28.7 N |
| [PLA_CL20_CR40](2Dof_2ndDof_general_model/2Dof_PLA_CL20_CR40_2ndDof_general_model.png) | negative | 0.0911 / 0.0862 | 2.9 / 2.4 | 8.1 / 8.1 | 0.5° | 1.0° | 1.1° | −2.2° at 23.9 N |
| [PLA_CL25_CR35](2Dof_2ndDof_general_model/2Dof_PLA_CL25_CR35_2ndDof_general_model.png) | positive | 0.146 / 0.128 | 4.6 / 3.3 | 13.0 / 11.3 | 0.5° | 1.8° | 1.8° | −2.4° at 1.0 N |
| [PLA_CL25_CR35](2Dof_2ndDof_general_model/2Dof_PLA_CL25_CR35_2ndDof_general_model.png) | negative | 0.104 / 0.112 | 3.3 / 4.9 | 9.3 / 9.8 | 0.8° | 1.3° | 1.3° | +2.2° at 6.8 N |
| **All joints** (RMS) |  |  |  |  | **0.7°** | **1.2°** | **1.3°** |  |

- **k** is within 16 % of the best value on all the lines except `L15_R20_C15` (20 % too high).
- **At 20°,** the force is within 16 % of the fitted model.
- **At 10°,** it is less precise, from −33 to +38 %. The two extremes are the two sides of `PLA_CL25_CR35`. This corresponds to about 2° of angle.
- **The largest errors** are about 4°. They are at the end of the curve of `L15_R20_C15` and above the knee of `L15_R20_C05`.
- **Up to the knee,** the error is 1.3° (at most 4.3°), against 3.1° above it (at most 10.0°), for joints not used to make the model.
- **In force:** for a given angle, from 10° on, the predicted force is typically 8 % away from the measured one, and less than 21 % in 9 cases out of 10 (same joints).

Same comparison with several joints per figure: [symmetric C cells](2Dof_2ndDof_general_model/Symmetric_center_comparison_2nd_Dof_general_model.png), [asymmetric C cells](2Dof_2ndDof_general_model/Asymmetric_center_comparison_2nd_Dof_general_model.png), [center not in the middle](2Dof_2ndDof_general_model/Center_offset_comparison_2nd_Dof_general_model.png), [R20, R25 and R30](2Dof_2ndDof_general_model/1st_Dof_configs_comparison_for_2nd_Dof_general_model.png).

## 4. One model or separate models

The symmetric, the asymmetric and the `PLA` joints could also have separate models. Three solutions were compared:

| Solution | Constants | 13 joints | Joint not used | Symmetric, not used | Asymmetric, not used | `PLA`, not used |
|---|---|---|---|---|---|---|
| **One model for all the joints (chosen)** | **3** | **1.19°** | **1.32°** | **1.51°** | **0.67°** | **1.33°** |
| Same formulas, but own constants for each kind of joint | 9 | 1.16° | 1.34° | 1.56° | 0.74° | 1.28° |
| Own formula and own constants for each kind of joint | 14 | 1.14° | 1.92° | 2.28° | 1.28° | 1.48° |

"13 joints" is the error on the joints used for the fit, "not used" the error on each joint predicted from the others. The own formulas of the last line are simple power laws: k = a · (x + y)<sup>b</sup> · c<sup>n</sup> for the symmetric joints (c = cL = cR), k = a · (p<sup>n</sup> + w · q<sup>n</sup>) for the asymmetric ones (p cells on the side of the string that pulls, q on the other side), and k = a / D<sup>g</sup> for the `PLA` ones.

The single model was chosen for four reasons:

- **Separate models are not more precise.** They gain less than 0.1° on the measured joints. They are not better on a joint that was not used, and even worse with their own formulas.
- **The three kinds of joints follow the same law.** When each kind has its own constants, a is nearly the same: 0.0179 for the symmetric joints, 0.0177 for the asymmetric ones and 0.0173 for the `PLA` ones.
- **The symmetric joints are enough to predict the others.** With the constants fitted on the 7 symmetric joints only, the asymmetric and the `PLA` joints are predicted with an error of 1.1° (section 5).
- **Separate models would rest on very few joints:** three asymmetric ones and three `PLA` ones. For example, the asymmetric joints were never bent above 27°, so they cannot give the end of their own curve.

## 5. Joints that were never measured

These tests show how the model does on joints it was not made with. The formulas stay the same, only the three constants are fitted again:

| Test | RMS error |
|---|---|
| Each joint, predicted from the 12 others | 1.3° (0.6 to 2.4°) |
| The 3 asymmetric joints, predicted from the 10 others | 0.7° (0.6 to 0.8°) |
| The 3 `PLA` joints, predicted from the 10 others | 1.4° (0.9 to 1.6°) |
| The 3 asymmetric and the 3 `PLA` joints, predicted from the 7 symmetric ones | 1.1° (0.6 to 1.6°) |
| `C20` and `C25`, predicted from the 11 others | 0.9° (0.7 to 1.1°) |
| `R25` and `R30`, predicted from the 11 others | 1.0° (0.6 to 1.3°) |

All these joints were already used to choose the formulas, so these errors are a little optimistic. Section 8 gives the error when the formulas are also chosen without the joint.

**Predictions for four new joints,** all inside the range of section 1. The last one has the cells of `C10` with the strings of `PLA_CL20_CR40`.

| Joint | Side | cL | cR | DL | DR | k (N/deg<sup>3/2</sup>) | Force at 10° | Force at 20° | Force at the knee | k2 (N/deg) |
|---|---|---|---|---|---|---|---|---|---|---|
| `L15_R20_CL15_CR25` | positive | 1.5 | 2.5 | 3.0 | 3.0 | 0.222 | 7.0 N | 19.9 N | 40.1 N | 9.74 |
| `L15_R20_CL15_CR25` | negative | 1.5 | 2.5 | 3.0 | 3.0 | 0.278 | 8.8 N | 24.9 N | 50.1 N | 12.2 |
| `L15_R25_C10` | both | 1.0 | 1.0 | 3.0 | 3.0 | 0.0570 | 1.8 N | 5.1 N | 10.3 N | 2.49 |
| `L15_R25_C20` | both | 2.0 | 2.0 | 3.0 | 3.0 | 0.266 | 8.4 N | 23.8 N | 47.9 N | 11.6 |
| `L15_R20_C10` | positive | 1.0 | 1.0 | 2.0 | 4.0 | 0.0748 | 2.4 N | 6.7 N | 13.5 N | 3.27 |
| `L15_R20_C10` | negative | 1.0 | 1.0 | 2.0 | 4.0 | 0.0374 | 1.2 N | 3.3 N | 6.7 N | 1.64 |

![New joints](2Dof_2ndDof_general_model/new_joints_general_model.png)

The forces up to 20° can be used like the ones of section 3. The knee and k2 are less certain (section 9).

**Three joints to print and measure to check the model.** Each of them tests something that the measurements cannot show today:

| Joint | What it tests | k of the model | k of the springs (6.4) | k of other formulas that also fit the 13 joints (6.7) |
|---|---|---|---|---|
| `L10_R20_C15` | Does the stiffness depend on the total x + y? | 0.104 | 0.110 | 0.080 with the product x · y |
| `L15_R30_C10` | Do the effects of both directions multiply? | 0.064 | 0.078 | 0.073 with the product x · y |
| `L15_R20_C20` with strings at 2.0 and 4.0 cells | Does the lever arm act in the same way with other cells? | 0.349 (left)<br>0.174 (right) | 0.359 (left)<br>0.179 (right) | – |

The first two are also proposed for the [1st Dof](general_model_2Dof_1stDof.md#4-joints-that-were-never-measured), so the same prints can be used for both directions. A second print of `L15_R20_C15` would also be useful: this joint is softer than the model, and only a second print can show if this comes from the print or from the model.

## 6. How the formulas were found

The tables of this section and the values of the springs come from `general_model_2Dof_2ndDof_study.py`.

### 6.1 Method

The model was made from scratch: no formula was taken from the 1Dof joints or from the 1st Dof. Only the method is the same.

1. **Find the shape of the curve.** One shape must suit both sides of the 13 joints, with only its stiffness k that changes (6.2).
2. **Find the formula of k.** The effects of the geometry are added one after the other: C cells, distance of the string, side, L and R cells (6.3).
3. **Check the result with the mechanics.** The joint is seen as springs between its two rigid parts (6.4).
4. **Compare with other formulas.** Each table of 6.5 to 6.9 changes one part of the model and keeps the rest. All the constants are fitted again every time.

The tables give the error of the angle (RMS) in two cases:

- **13 joints:** the model is fitted on the 13 joints and compared with the same joints.
- **Joint not used:** the model is fitted on 12 joints and predicts the 13th. This is repeated for each joint.

The second error decided, because the goal is to predict joints that were never measured. When the difference was below 0.1°, the simplest formula was kept.

### 6.2 Shape of the curve

In this table, k is always the formula of section 1, and only the shape changes. The shape is the same for all the joints.

| Shape of the curve | Constants of the shape | 13 joints | Joint not used | Largest error |
|---|---|---|---|---|
| straight line: F = k · θ | 0 | 5.65° | 6.71° | 73.0° |
| start angle, then a straight line | 1 | 3.67° | 4.74° | 46.9° |
| F = k · (θ + b · θ²) | 1 | 1.70° | 1.89° | 16.7° |
| power n: F = k · θ<sup>n</sup>, n = 1.76 | 1 | 1.82° | 2.23° | 18.3° |
| power 3/2: F = k · θ<sup>3/2</sup> | 0 | 2.21° | 2.40° | 29.8° |
| start angle, then 2 straight lines | 3 | 1.33° | 1.74° | 4.7° |
| soft zone, then 2 straight lines | 4 | 1.22° | 1.58° | 4.4° |
| power n (n = 1.46) up to a knee, then a straight line | 3 | 1.18° | 1.40° | 3.9° |
| **power 3/2 up to a knee, then a straight line (chosen)** | **2** | **1.19°** | **1.32°** | **4.0°** |

- **One curved part is better than straight lines.** The straight lines need twice as many constants to describe the same points, and they predict the joints that were not used less well.
- **The power 3/2 comes from the measurements.** With its own power up to 25°, each side gives between 1.21 and 1.81, and 1.50 on average (without `L15_R20_C05`). A free power for all the joints gives 1.46. The value was rounded to 3/2. The springs of 6.4 do not explain it.
- **`L15_R20_C05` is different.** Its power is only 1.1 to 1.2, so its curve is nearly straight up to 25°. The model describes the start of this joint less well: at 10°, it gives 0.36 N instead of 0.43 to 0.49 N.
- **The knee is needed** for the joints that were bent above 32°. Without it, the largest error is 30°.

### 6.3 Stiffness, step by step

With this shape, one number per side is nearly enough to describe a joint. When each side has its own k, θk and e, the error is 0.6°. When only k changes from one side to another, it is 0.8°. The question becomes: how does k depend on the geometry?

| Step | Formula of k | 13 joints | Joint not used | Symmetric, not used | Asymmetric, not used | `PLA`, not used |
|---|---|---|---|---|---|---|
| 1 | a (same curve for all the joints) | 6.44° | 7.35° | 8.94° | 4.06° | 5.59° |
| 2 | a · (cL² + cR²) | 2.81° | 3.08° | 2.50° | 1.14° | 5.01° |
| 3 | a · (cL² + cR²) / D | 1.75° | 1.87° | 2.25° | 1.16° | 1.43° |
| 4 | a · (cL² + cR²) / A | 1.68° | 1.81° | 2.25° | 0.56° | 1.41° |
| 5 | a · (cL² + cR²) · [1 + 0.1 · (cL + cR)] / A | 1.52° | 1.65° | 1.98° | 0.66° | 1.48° |
| 6 | **a · (x + y) · (cL² + cR²) · [1 + 0.1 · (cL + cR)] / A** | **1.19°** | **1.32°** | **1.51°** | **0.67°** | **1.33°** |

- **Step 1.** One curve cannot describe all the joints: the best k goes from 0.0117 for `C05` to 0.449 for `C25`, which is 38 times more.
- **Step 2.** The C cells explain most of the differences (6.5).
- **Step 3.** D is the distance of the string that pulls (DL or DR). It only matters for the `PLA` joints, whose error drops from 5.0 to 1.4° (6.6).
- **Step 4.** The lever arm A replaces D. This separates the two sides of the asymmetric joints, whose error drops from 1.2 to 0.6° (6.6).
- **Step 5.** A small correction for the thinnest and the thickest joints (6.5).
- **Step 6.** The effect of `R25` and `R30` (6.7).

The figure shows the three effects. The lines are the final formulas and the points are the best k of each side, divided by the two other effects. At the bottom right, the force of each side is divided by its k, and the 26 measured curves fall on nearly the same line.

![Formulas](2Dof_2ndDof_general_model/formulas_general_model.png)

### 6.4 The joint seen as springs

![Joint seen as springs](2Dof_2ndDof_general_model/principle_general_model.png)

The two rigid parts are cut at 45°: the fixed part in the 2nd direction, the moving part in the 1st direction. (The views are drawn through the middle of the joint.) At the position r in the 1st direction and s in the 2nd direction (in cells from the center), the flexible zone between them has the height

$$
h(r, s) = z(r) + \max(0.5, \ |s|), \qquad z(r) = \max(0.5, \ |r|)
$$

where z(r) is the height of the moving part above the center of the joint. The zone is replaced by vertical springs. The rigid parts do not deform, and a spring that is twice as high is twice as soft. Its stiffness is E / h when it is compressed or stretched, and g · E / h when its two ends slide sideways (shear).

When the string pulls, the moving part turns by an angle θ around a point at s = s0, with s counted towards the string that pulls. The upper end of the spring at (r, s) then moves by θ · (s − s0) vertically and by θ · (z(r) − z0) sideways. The vertical forces of the compressed and of the stretched springs balance each other, which gives s0. The sideways forces give z0 in the same way. The moment of the string is balanced by the moment of all the springs:

$$
F \cdot (D-s_0) = E \cdot \theta \iint \frac{(s-s_0)^2 + g \cdot (z(r)-z_0)^2}{h(r, s)} \ dr \ ds
$$

This equation explains each part of the formula of k:

- **Lever arm.** D − s0 is the distance between the string and the turning point. For `CL10_CR15`, `CL10_CR20` and `CL10_CR25`, the springs give a turning point at 0.18, 0.35 and 0.50 cell from the center, on the side with more cells. One third of the difference cR − cL gives 0.17, 0.33 and 0.50.
- **Squares of the C cells.** The outer springs are deformed more and also have a longer lever arm, so they count like s². They are higher too, so they are softer. From `C05` to `C25`, the result grows like (cL² + cR²) · [1 + 0.095 · (cL + cR)].
- **L and R cells.** More cells in the 1st direction mean more springs side by side. From `R20` to `R30`, the stiffness of the springs grows like x + y to the power 1.27.
- **Shear.** The moving part is cut at 45° in the 1st direction, so its surface is higher on the outside than in the middle. When the joint turns, these heights slide sideways by different distances. Without this effect, the springs describe the joints less well (table of 6.5).

**What the springs do not explain:** the shape of the curve. They give a force proportional to the angle, not to its power 3/2. They were therefore only used to compare the stiffness of the joints with each other.

The table compares the three values of k (N/deg<sup>3/2</sup>). The springs have one value of E and g = 0.5 for all the joints.

| Joint | Side | Lever arm (cells) | k of the springs | k of the formula | Best k |
|---|---|---|---|---|---|
| `L15_R20_C05` | both | 3.00 | 0.0118 | 0.0114 | 0.0117 |
| `L15_R20_C10` | both | 3.00 | 0.0507 | 0.0498 | 0.0512 |
| `L15_R20_C15` | both | 3.00 | 0.125 | 0.121 | 0.101 |
| `L15_R20_C20` | both | 3.00 | 0.239 | 0.233 | 0.242 |
| `L15_R20_C25` | both | 3.00 | 0.395 | 0.389 | 0.449 |
| `L15_R20_CL10_CR15` | positive | 3.17 | 0.0780 | 0.0799 | 0.0823 |
| `L15_R20_CL10_CR15` | negative | 2.83 | 0.0881 | 0.0893 | 0.0968 |
| `L15_R20_CL10_CR20` | positive | 3.33 | 0.111 | 0.121 | 0.121 |
| `L15_R20_CL10_CR20` | negative | 2.67 | 0.141 | 0.152 | 0.153 |
| `L15_R20_CL10_CR25` | positive | 3.50 | 0.151 | 0.174 | 0.171 |
| `L15_R20_CL10_CR25` | negative | 2.50 | 0.211 | 0.244 | 0.229 |
| `L15_R25_C15` | both | 3.00 | 0.146 | 0.139 | 0.143 |
| `L15_R30_C15` | both | 3.00 | 0.172 | 0.156 | 0.169 |
| `PLA_CL15_CR45` | positive | 1.50 | 0.250 | 0.243 | 0.269 |
| `PLA_CL15_CR45` | negative | 4.50 | 0.0833 | 0.0810 | 0.0700 |
| `PLA_CL20_CR40` | positive | 2.00 | 0.188 | 0.182 | 0.182 |
| `PLA_CL20_CR40` | negative | 4.00 | 0.0937 | 0.0911 | 0.0862 |
| `PLA_CL25_CR35` | positive | 2.50 | 0.150 | 0.146 | 0.128 |
| `PLA_CL25_CR35` | negative | 3.50 | 0.107 | 0.104 | 0.112 |

With these two constants, the springs are within 12 % of the best k on 16 of the 19 lines. The exceptions are `L15_R20_C15` (24 % too high), the negative side of `PLA_CL15_CR45` (19 %) and the positive side of `PLA_CL25_CR35` (17 %). The equation was not kept as the model, because it is not more precise than the short formula and is less simple to use.

### 6.5 Effect of the C cells

| Effect of the C cells in k | Idea | 13 joints | Joint not used |
|---|---|---|---|
| 1 | no effect | 6.21° | 7.25° |
| cL + cR | proportional to the total | 4.25° | 4.64° |
| cL³ + cR³ | cubes | 2.77° | 4.00° |
| springs with compression only | 6.4, without shear | 1.95° | 2.52° |
| (cL + cR)<sup>n</sup> | free power of the total (n = 2.19) | 1.29° | 1.55° |
| (cL + cR)² | square of the total | 1.45° | 1.54° |
| cL<sup>n</sup> + cR<sup>n</sup> | free power of each side (n = 2.16) | 1.23° | 1.48° |
| cL² + cR² | square of each side | 1.36° | 1.45° |
| springs with compression and shear | 6.4 (g = 0.50) | 1.27° | 1.39° |
| (cL² + cR²) · [1 + g · (cL + cR)] | free correction (g = 0.100) | 1.19° | 1.36° |
| **(cL² + cR²) · [1 + 0.1 · (cL + cR)]** | **chosen** | **1.19°** | **1.32°** |

- **The power 2** is found by the free fits (2.16 and 2.19) and by the springs.
- **The correction** 1 + 0.1 · (cL + cR) comes from the springs, which give 0.095. The free fit gives the same value (0.100). It is a small effect: the factor goes from 1.1 for `C05` to 1.5 for `C25`. Without it, `C25` is predicted too soft.
- **Each side counts separately.** `L15_R20_C15` and `L15_R20_CL10_CR20` both have 3 cells in total, but the asymmetric one is stiffer. Its k · A is 0.41, against 0.30 for `L15_R20_C15` and 0.36 on average for the `PLA` joints, which have the same cells as `L15_R20_C15`. The sum of the squares gives 11 % more for the asymmetric one, the total gives no difference.

### 6.6 Effect of the string and of the side

D is the distance of the string that pulls, p the number of C cells on its side, and q the number on the other side. The lever arm of section 1 is then A = D − (p − q) / 3.

| Effect in k | Idea | 13 joints | Joint not used | Asymmetric, not used | `PLA`, not used |
|---|---|---|---|---|---|
| 1 | no effect of the string | 2.51° | 2.71° | 1.19° | 4.90° |
| 1 / D<sup>g</sup> | free power of the distance (g = 1.12) | 1.27° | 1.58° | 1.24° | 1.55° |
| 1 / D | distance of the string only | 1.29° | 1.39° | 1.24° | 1.34° |
| 1 / [D − (p − q) / 2] | turning point in the middle of the cells | 1.21° | 1.38° | 0.83° | 1.33° |
| 1 / D, with p² + w · q² | cells of the other side count less (w = 0.67) | 1.19° | 1.36° | 0.64° | 1.34° |
| 1 / [D − u · (p − q)] | free turning point (u = 0.34) | 1.19° | 1.32° | 0.69° | 1.33° |
| **1 / [D − (p − q) / 3]** | **chosen** | **1.19°** | **1.32°** | **0.67°** | **1.33°** |

- **The distance of the string is seen on the `PLA` joints.** They have the same cells and only the strings change. The k of the left string is 3.8 times the k of the right string for `PLA_CL15_CR45`, 2.1 times for `PLA_CL20_CR40` and 1.1 times for `PLA_CL25_CR35`. The formula gives 3.0, 2.0 and 1.4.
- **The difference between the two sides is seen on the asymmetric joints.** The right string is on the side with more cells, and it needs more force: its k is 1.18, 1.26 and 1.34 times the k of the left string for `CL10_CR15`, `CL10_CR20` and `CL10_CR25`. The formula gives 1.12, 1.25 and 1.40.
- **One third** is close to the free fit (0.34) and to the springs (6.4). The formula with w does as well, but it has one more constant, and the videos show that the turning point really moves.

**In the videos,** the moving part was followed during the largest pull of each side. This gives the point around which it turns (yellow points):

![Turning point](2Dof_2ndDof_general_model/turning_point_general_model.png)

- **Asymmetric joints:** the middle between the points of the two sides is at 0.07, 0.18 and 0.46 cell to the right of the center for `CL10_CR15`, `CL10_CR20` and `CL10_CR25`. The ten other joints are at −0.08 cell on average, although the formula gives 0. Compared with them, the point moves by 0.15, 0.26 and 0.54 cell. The formula gives 0.17, 0.33 and 0.50.
- **`PLA` joints:** they turn around the center of their cells, not around the middle of the two strings. This is why the distances DL and DR matter.
- **The two sides do not have the same point,** because the string also presses the two parts together. This moves the point away from the string that pulls, by 0.24 cell on average (the springs give 0.27), but it does not change the relation between F and θ.

### 6.7 Effect of the L and R cells

Only three joints show this effect. With `C15`, the best k is 0.101 for `R20`, 0.143 for `R25` and 0.169 for `R30`. More R cells therefore make the 2nd Dof stiffer too.

| Effect of the L and R cells in k | Idea | 13 joints | Joint not used |
|---|---|---|---|
| 1 | no effect | 1.52° | 1.65° |
| offset d · (x + y) | added to the effect of the C cells | 1.52° | 1.86° |
| offset d · (x + y)<sup>n</sup> | same with a free power (n = 16) | 1.21° | 2.87° |
| (x + y)² | square of the total | 1.24° | 1.45° |
| x · y | product of both sides | 1.18° | 1.39° |
| y | right side only | 1.18° | 1.39° |
| (x + y)<sup>n</sup> | free power of the total (n = 1.34) | 1.16° | 1.38° |
| **x + y** | **proportional to the total (chosen)** | **1.19°** | **1.32°** |

- **They act as a factor, not as an offset.** An offset would be the same for all the C cells. If it is large enough for `R30_C15`, it is much too large for `C05`, which needs very little force. The fit therefore puts it to zero, or needs a power of 16, for which there is no reason in the geometry.
- **How strong the effect is remains uncertain.** From `R20` to `R30`, the best k grows by 67 % compared with `L15_R20_C15`, but by 42 % compared with the `PLA` joints, which have the same cells. The springs give 38 % and the chosen formula 29 %. The effect could therefore be a little stronger than in the model: for `R30`, the formula gives a k that is 8 % too low.
- **Left and right count the same.** L was never changed, so this is not measured. It is an assumption based on the symmetry: with L and R exchanged, the joint is the mirror image of the same joint, so its 2nd Dof should not change. The formula with y only fits as well, but it does not respect this symmetry.
- **`R25` and `R30` were only measured with `C15`.** That the effects of both directions multiply for the other C values is an assumption.

### 6.8 Knee and end of the curve

Only 31 of the 700 measured points are above the knee. They come from both sides of `L15_R20_C05`, the negative side of `L15_R20_C10` and the negative side of the three `PLA` joints.

| Formula | Idea | 13 joints | Joint not used |
|---|---|---|---|
| no knee | the power 3/2 continues | 2.21° | 2.40° |
| θk = b · (p + 0.5) / p | the outer cells close (springs) | 1.47° | 1.93° |
| θk = b + d · p | depends on the cells on the side of the string | 1.19° | 1.43° |
| θk = b + d · A | depends on the lever arm | 1.18° | 1.33° |
| k2 = b | same k2 for all the joints (2.0 N/deg) | 1.24° | 1.47° |
| k2 = b / A | depends on the lever arm only | 1.24° | 1.51° |
| **θk constant, k2 = e · k** | **chosen** | **1.19°** | **1.32°** |

- **Same knee for all the joints.** The other formulas do not improve the prediction, so the simplest one was kept.
- **k2 is about 5 times the slope of the curve just below the knee.** This is an average behaviour: the few joints that reach this part do not all bend in the same way.

### 6.9 Groups

**For the C cells,** a group of joints got its own value of one constant:

| Groups | Own constant | 13 joints | Joint not used |
|---|---|---|---|
| **No groups (chosen)** | – | **1.19°** | **1.32°** |
| `C05` / the others | a | 1.19° | – |
| `C05` and `C10` / the others | a | 1.18° | 1.32° |
| `C05` and `C10` / the others | e | 1.18° | 1.28° |
| `C20` and `C25` / the others | a | 1.16° | 1.40° |

The gain is always below 0.1°, so one model is enough for all the C values that were measured. For `C05` alone, the error on a joint that was not used does not exist, because its own constant cannot be found without it.

**For the L and R cells,** there might be groups, but only `L15` with `R20`, `R25` and `R30` were measured. More data with other combinations would be needed for a precise statement. This is not analyzed for now, and the model does not take it into account.

## 7. How the values were found

**Measurements.** Only the pulls with the 1st direction at rest are used. For each side of each joint, the force needed to reach 1, 2, 3… degrees during the outbound movement is averaged over its pulls: 6 per side, 10 for `PLA_CL15_CR45` and `PLA_CL20_CR40`, and 8 for `PLA_CL25_CR35`. This gives 14 to 42 points per side, and 700 points in total for the 26 sides. The force is first corrected for its delay of 0.25 s, as in [mathematical_models.md](mathematical_models.md#differences-with-the-first-solution).

**Correction of 7 pulls.** The force and the video were matched at the wrong moment in 7 pulls of the positive side: positions 13, 15, 17 and 19 of `PLA_CL20_CR40`, and 11, 13 and 15 of `PLA_CL25_CR35`. For these pulls, the usual offset between the two recordings was used instead ([details](mathematical_models.md#correction-of-7-pulls)). Without this correction, the error is 1.35° on the 13 joints and 1.48° on a joint that was not used, instead of 1.19° and 1.32°.

**Fit.** The three constants (a, θk and e) are fitted together on the 26 sides. They are the values that minimize

$$
S = \sum_{j=1}^{26} \frac{1}{n_j} \sum_{i=1}^{n_j} \left[ \theta_{\mathrm{model}}(F_{ij}, \ \mathrm{geometry}_j) - \theta_{ij} \right]^2
$$

where F<sub>ij</sub> is the force needed to reach the angle θ<sub>ij</sub> on the side j, and n<sub>j</sub> is the number of points of this side.

- **The error is an angle,** because the model is used to predict an angle.
- **Every side has the same weight,** because its sum is divided by its number of points.
- **The minimum is found with the Levenberg-Marquardt method,** the usual one for a least squares fit of a non-linear model. It starts from a = 0.018, e = 35 and six values of the knee (26 to 36°), and the best result is kept. With 60 random starts, 55 lead to the same error. The 5 others stop at a worse one (2.2°).

**Origin of each value:**

| Value | Origin | Fitted without one joint |
|---|---|---|
| a = 0.0178 | fitted | 0.0177 to 0.0181 |
| θk = 31.9° | fitted | 29.7 to 33.0° |
| e = 43.8 | fitted | 22 to 51 |
| power 3/2 of the angle | rounded. A free fit gives 1.46, the sides alone 1.50 on average | – |
| power 2 of cL and cR | rounded. A free fit gives 2.16, the springs also give the squares | – |
| 0.1 in front of cL + cR | rounded. The springs give 0.095, a free fit 0.100 | – |
| 1/3 in the lever arm | rounded. A free fit gives 0.34, the springs 0.33 to 0.36 | – |
| power 1 of x + y | chosen as the simplest. A free fit gives 1.34, the springs 1.27 | – |
| DL = DR = 3.0 cells | geometry of the joints, not fitted | – |

The last column repeats the fit 13 times, each time without one joint. The value a changes by less than 2 % and the knee by 2.2° at most. The value e is much less certain, because few joints were measured above the knee. The fitted values are rounded to 3 digits, and the errors of section 3 are calculated with the rounded values.

## 8. How the model was checked

- **Joints not used for the fit.** The error is 1.3° (section 3), and 0.7 to 1.4° when a whole kind of joint is predicted from the others (section 5).
- **Formulas chosen without the joint.** The same 13 joints were used to choose the formulas, so 1.3° could be too optimistic. The choice was therefore repeated without each joint: 220 combinations of formulas were compared on the 12 other joints, and the best one predicted the missing joint. The error becomes 1.5°. The increase comes mostly from the two extreme joints, `L15_R20_C05` (3.1° instead of 2.4°) and `L15_R20_C25` (2.3° instead of 1.1°).
- **Springs.** With two constants, they give the best k within 12 % on 16 of the 19 lines (6.4).
- **Videos.** The turning point moves towards the side with more cells, as in the formula of the lever arm (6.6).

The model was not compared with the slow limit tests: there are few of them for the 2Dof joints, and they are not always reliable.

The second check was done once and is not in the scripts. The same goes for the errors in force and on each side of the knee (section 3), the ratios between joints or sides given in the text of 6.5 to 6.7, the pressing effect of the string in the springs (6.6), the fit without the correction of the 7 pulls (section 7), and the results about the pulls and the delay (section 9).

## 9. Limits

- **Few combinations of L and R.** The model is fitted on the values that we have: `L15` with `R20`, `R25` and `R30`, the last two only with `C15`. With more combinations, the coefficients could change, and even the form of the formula. The formulas that describe the 13 joints equally well do not agree for another L: for `L10_R20_C15`, they give a k between 0.08 and 0.12. The model should not be used there before a new measurement.
- **Asymmetric joints.** The thin side was always `CL10`, on the left, and the difference between the two sides was at most 1.5 cells.
- **Center not in the middle.** The other distances of the strings were only measured with the cells of `L15_R20_C15`. That the lever arm acts in the same way with other cells is given by the springs and is not measured.
- **Above the knee.** This part rests on six sides, and the error is larger there (3.1°, at most 10.0°, for joints not used). For the stiff joints, the knee was never reached: for `C20` and `C25`, the model puts it at 42 and 70 N, while the largest measured forces are 27 and 29 N. This part of the model is an average behaviour and should only be used as an order of magnitude.
- **Joints that are described less well:**
    - **`L15_R20_C15`** is softer than the model, by up to 4° at the end. The `PLA` joints have the same cells and follow the formula on average, so the difference could come from this print. This is not verified.
    - **`PLA_CL25_CR35`** needs nearly the same force on both sides, although the strings are at 2.5 and 3.5 cells. No explanation was found.
    - **`L15_R20_C05`** has a nearly straight curve up to 25° (6.2), and it is the joint with the largest error when it is not used (2.4°).
- **During the first 5°,** the force is small and changes from one pull to another (by 24 % at 3° and 22 % at 5°, against 11 % at 10° and 4 % at 20°, standard deviation).
- **The angle is counted from the position just before the pull.** Between the pulls of a test, the joints do not come back exactly to the same position: it moves between −3.0 and +2.6° compared with the first one. For the same angle, the second half of the pulls also needs less force than the first half (16 % less at 10°, 11 % less at 20°). The model describes the mean of the pulls.
- **The delay of the force** of 0.25 s is an estimate. With 0 s and 0.4 s instead, the error on the 13 joints is 1.3° in both cases, and k changes by −11 and +7 %. The power of the angle depends on it: a free fit gives 1.62 with 0 s and 1.37 with 0.4 s.
- **Synchronization of the pulls.** Four other pulls have an offset that is 0.2 to 0.4 s longer than usual: positions 10 and 12 of `L15_R20_C05`, 11 of `L15_R20_C10` and 12 of `L15_R20_C15`. They were not corrected. With this correction, a would change by less than 1 %. Only the end of the curve would become steeper (e = 56 instead of 44), and `L15_R20_C05` would be predicted less well when it is not used (3.7° instead of 2.4°).
- **Same conditions as the tests:** same cells, material and print settings, and only the bending movement (outbound) at about 5 deg/s.
- **Only the 2nd direction is pulled.** Three joints were also tested while the 1st direction was pulled. For small angles, the model does not generalize well to this case: with a strong pull of the 1st direction, the joints need about twice the predicted force at 5°. Above about 15°, the model is as good as without this pull. The details are in the [non linear comparison](non%20linear%20comparison/non_linear_comparison.md).

## 10. Scripts

Both scripts are in this folder. Run them from the root of the repository, for example with `python analysis/mathematical_models/general_model_2Dof_2ndDof.py`. They do not update this file.

- **`general_model_2Dof_2ndDof.py`** makes the model: the fit, the tests of sections 3 and 5, the figures of sections 3, 5 and 6.3, and `general_model_2Dof_2ndDof.csv`. To predict other joints, add them to `NEW_JOINTS` at the top of the script, with the distances of their strings. Their values are written in the CSV, and their curves in the figure of section 5. A new measured joint is used automatically once its folder is in `analysis/2Dof_2ndDof_raw/` and its fitted model is made with `fit_models.py`.
- **`general_model_2Dof_2ndDof_study.py`** prints the comparisons of sections 4, 6 and 7, and draws the two other figures of section 6 (springs and videos). To try another formula, add a line to `TABLES`. It takes about 1 minute and needs the videos of `joint_tests/2Dof_2ndDof/`.
