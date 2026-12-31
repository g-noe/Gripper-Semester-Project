# General model of the 2Dof joints, 1st Dof

This model predicts the angle vs force curve of a 2Dof joint bent in its 1st direction, from its geometry only. It therefore also works for a joint that was never measured. The inputs are the numbers of cells, starting from the center:

| Input | Cells | In the name of the joint |
|---|---|---|
| **x** | 1st direction, left | `L15`: x = 1.5 |
| **y** | 1st direction, right | `R20`: y = 2.0 |
| **cL** | 2nd direction, left | `CL10`: cL = 1.0 |
| **cR** | 2nd direction, right | `CR25`: cR = 2.5 |

`C15` alone means the same number on both sides: cL = cR = 1.5.

The model is the [general model of the 1Dof joints](general_model_1Dof.md) adapted to these joints: similar formulas, a correction for the cells of the 2nd direction, and constants fitted on the 2Dof joints only. Only the formulas were taken over. The results of the two kinds of joints are not compared, because their geometry is different.

- **Main result:** the 10 measured joints follow the same curve. Only its stiffness changes from one joint to another, and one formula gives this stiffness.
- **Accuracy:** for a given force, the predicted angle is about 1.2° away from the measured one (RMS). For a joint that was not used to make the model, it is 1.3°, or 1.7° if the formulas are also chosen without this joint (section 7). The models fitted on each joint are at 0.4°.
- **Main limit:** only three combinations of L and R were measured, all with `L15`. The effect of the C cells is well covered, the effect of the L and R cells much less. The coefficients could change with more combinations (section 8).

## 1. The model

The curve has three parts. The joint first turns by a few degrees almost without force (**start angle**). It then bends with a constant stiffness up to the **knee**, and becomes stiffer above it.

| | Formula | Constants |
|---|---|---|
| Start angle (deg) | **θ0** = constant | θ0 = 2.84 |
| Stiffness up to the knee (N/deg) | **k1(x, y, cL, cR) = a · (x + y)³ · (1 + cL + cR)** | a = 0.00401 |
| Angle of the knee (deg) | **θk** = constant | θk = 24.5 |
| Stiffness above the knee (N/deg) | **k2 = m · k1** | m = 3.46 |

The factor (1 + cL + cR) is the correction for the cells of the 2nd direction. The force at the knee is Fk = k1 · (θk − θ0). The string force F and the angle θ, counted from the position of the joint just before the pull, are then linked by:

| | Up to the knee | Above the knee |
|---|---|---|
| Angle reached with a force F | **θ = θ0 + F / k1** | **θ = θk + (F − Fk) / k2** |
| Force needed for an angle θ | **F = k1 · (θ − θ0)** | **F = Fk + k2 · (θ − θk)** |

Below the start angle, the model gives no force. In the measurements, 2° need 0.2 to 1.0 N.

**Groups:** none. The C cells do not need any (5.9). For the L and R cells, there might be groups, but more combinations would have to be measured to know it. This is not analyzed for now.

**Where the model can be used:** for `L15`, `R20` to `R30`, 0.5 to 2.5 cells on each side of the 2nd direction, and angles up to about 30°. This is the range of the measured joints.

## 2. How to use it

**Example, `L15_R20_CL10_CR20`:** x = 1.5, y = 2.0, cL = 1.0 and cR = 2.0.

- k1 = 0.00401 · 3.5³ · (1 + 1.0 + 2.0) = 0.6877 N/deg
- Fk = 0.6877 · (24.5 − 2.84) = 14.90 N
- k2 = 3.46 · 0.6877 = 2.379 N/deg
- Angle for 8 N (below Fk): 2.84 + 8 / 0.6877 = 14.5°. The model fitted on this joint gives 15.6°.
- Angle for 20 N (above Fk): 24.5 + (20 − 14.90) / 2.379 = 26.6°. The model fitted on this joint gives 27.7°.

In Python:

```python
START, KNEE = 2.84, 24.5                           # start angle and angle of the knee (deg)

def stiffness(x, y, cl, cr):                       # cells: 1st direction left, right, 2nd direction left, right
    k1 = 0.00401 * (x + y) ** 3 * (1 + cl + cr)    # up to the knee (N/deg)
    return k1, 3.46 * k1                           # up to the knee, above the knee

def angle_from_force(force, x, y, cl, cr):
    k1, k2 = stiffness(x, y, cl, cr)
    knee_force = k1 * (KNEE - START)
    return START + force / k1 if force <= knee_force else KNEE + (force - knee_force) / k2

def force_from_angle(angle, x, y, cl, cr):
    k1, k2 = stiffness(x, y, cl, cr)
    if angle <= KNEE:
        return k1 * max(angle - START, 0)
    return k1 * (KNEE - START) + k2 * (angle - KNEE)

print(angle_from_force(8, 1.5, 2.0, 1.0, 2.0))     # L15_R20_CL10_CR20: 14.5 deg
print(force_from_angle(20, 1.5, 2.5, 1.0, 1.0))    # L15_R25_C10, never measured: 13.2 N
```

## 3. Comparison with the fitted models

The fitted models are the ones of [mathematical_models.md](mathematical_models.md), section 4.

![All the joints](2Dof_1stDof_general_model/overview_general_model.png)

- **k1:** the formula first, then the best value for this joint, which is the k1 that gives the smallest error with the same θ0, θk and m. (The k1 of the fitted models cannot be used here, because these models start with a soft zone instead of a start angle.)
- **Forces:** the general model first, then the model fitted on the joint.
- **Errors:** difference between the angle of the model and the measured angle, for the same force (RMS). The last column is the largest one, with its sign.
- **Without this joint:** the general model is made again with the 9 other joints, then it predicts this one. This is the error to expect for a new joint.

| Joint | k1 (N/deg) | Force at 10° (N) | Force at 20° (N) | Error, fitted model | Error, general model | Error, without this joint | Largest error of the general model |
|---|---|---|---|---|---|---|---|
| [L15_R20_C05](2Dof_1stDof_general_model/2Dof_L15_R20_C05_1stDof_general_model.png) | 0.344 / 0.363 | 2.5 / 2.4 | 5.9 / 6.2 | 0.3° | 1.2° | 1.3° | +2.9° at 12.7 N |
| [L15_R20_C10](2Dof_1stDof_general_model/2Dof_L15_R20_C10_1stDof_general_model.png) | 0.516 / 0.567 | 3.7 / 3.4 | 8.9 / 9.9 | 0.4° | 1.3° | 1.4° | +2.7° at 11.5 N |
| [L15_R20_C15](2Dof_1stDof_general_model/2Dof_L15_R20_C15_1stDof_general_model.png) | 0.688 / 0.631 | 4.9 / 3.7 | 11.8 / 11.3 | 0.5° | 1.2° | 1.3° | +2.0° at 0.1 N |
| [L15_R20_C20](2Dof_1stDof_general_model/2Dof_L15_R20_C20_1stDof_general_model.png) | 0.860 / 0.965 | 6.2 / 6.4 | 14.8 / 16.9 | 0.4° | 1.4° | 1.6° | +2.8° at 17.2 N |
| [L15_R20_C25](2Dof_1stDof_general_model/2Dof_L15_R20_C25_1stDof_general_model.png) | 1.03 / 1.02 | 7.4 / 7.0 | 17.7 / 18.1 | 0.4° | 0.7° | 0.7° | +1.9° at 0.1 N |
| [L15_R20_CL10_CR15](2Dof_1stDof_general_model/2Dof_L15_R20_CL10_CR15_1stDof_general_model.png) | 0.602 / 0.607 | 4.3 / 3.4 | 10.3 / 10.6 | 0.5° | 1.0° | 1.5° | +2.2° at 37.4 N |
| [L15_R20_CL10_CR20](2Dof_1stDof_general_model/2Dof_L15_R20_CL10_CR20_1stDof_general_model.png) | 0.688 / 0.646 | 4.9 / 3.5 | 11.8 / 11.6 | 0.5° | 1.2° | 1.3° | −2.0° at 4.9 N |
| [L15_R20_CL10_CR25](2Dof_1stDof_general_model/2Dof_L15_R20_CL10_CR25_1stDof_general_model.png) | 0.774 / 0.692 | 5.5 / 3.8 | 13.3 / 12.6 | 0.6° | 1.5° | 1.6° | −2.2° at 6.2 N |
| [L15_R25_C15](2Dof_1stDof_general_model/2Dof_L15_R25_C15_1stDof_general_model.png) | 1.03 / 0.958 | 7.4 / 6.7 | 17.6 / 16.9 | 0.3° | 0.9° | 1.0° | +2.0° at 0.2 N |
| [L15_R30_C15](2Dof_1stDof_general_model/2Dof_L15_R30_C15_1stDof_general_model.png) | 1.46 / 1.56 | 10.5 / 11.8 | 25.1 / 25.8 | 0.2° | 1.1° | 1.2° | +2.1° at 0.4 N |
| **All joints** (RMS) |  |  |  | **0.4°** | **1.2°** | **1.3°** |  |

- **k1** is within 12 % of the best value for the 10 joints.
- **At 20°,** the force is within 13 % of the fitted model. **At 10°,** it is 28 to 46 % too high for `L15_R20_C15` and for the three asymmetric joints, which are softer at the start than the others. This corresponds to about 2° of angle.
- **The largest errors** are below 3°. The largest one is at the end of the curve of `L15_R20_C05`.
- **Up to the knee,** the error is 1.3° (at most 3.2°), against 1.6° above it (at most 4.9°), for joints not used to make the model.
- **In force:** for a given angle, from 10° on, the predicted force is typically 9 % away from the measured one, and less than 22 % in 9 cases out of 10 (same joints).

Same comparison with several joints per figure: [symmetric C cells](2Dof_1stDof_general_model/Symmetric_center_comparison_1st_Dof_general_model.png), [asymmetric C cells](2Dof_1stDof_general_model/Asymmetric_center_comparison_1st_Dof_general_model.png), [R20, R25 and R30](2Dof_1stDof_general_model/1st_Dof_configs_comparison_general_model.png).

## 4. Joints that were never measured

These tests show how the model does on joints it was not made with. The formulas stay the same, only the four constants are fitted again:

| Test | RMS error |
|---|---|
| Each joint, predicted from the 9 others | 1.3° (0.7 to 1.6°) |
| The 3 asymmetric joints, predicted from the 7 symmetric ones | 1.7° (1.4 to 1.9°) |
| `C20` and `C25`, predicted from the 8 joints with fewer C cells | 1.2° (0.7 to 1.6°) |
| `R25` and `R30`, predicted from the 8 joints with `R20` | 1.1° (1.0 to 1.2°) |

The last test is easier than it looks, because `R25` and `R30` were already used to choose the power 3 of the formula (5.6).

**Predictions for four new joints,** all inside the range of section 1:

| Joint | x | y | cL | cR | k1 (N/deg) | Force at 10° | Force at 20° | Force at the knee | k2 (N/deg) |
|---|---|---|---|---|---|---|---|---|---|
| `L15_R20_CL15_CR25` | 1.5 | 2.0 | 1.5 | 2.5 | 0.860 | 6.2 N | 14.8 N | 18.6 N | 2.97 |
| `L15_R25_C10` | 1.5 | 2.5 | 1.0 | 1.0 | 0.770 | 5.5 N | 13.2 N | 16.7 N | 2.66 |
| `L15_R25_C20` | 1.5 | 2.5 | 2.0 | 2.0 | 1.28 | 9.2 N | 22.0 N | 27.8 N | 4.44 |
| `L15_R30_C10` | 1.5 | 3.0 | 1.0 | 1.0 | 1.10 | 7.8 N | 18.8 N | 23.7 N | 3.79 |

![New joints](2Dof_1stDof_general_model/new_joints_general_model.png)

- **Up to the knee,** these predictions can be used like the ones of section 3.
- **Above the knee (dashed),** they are less certain: this part was only measured over a few degrees.

**Two joints to print and measure to check the model.** Each of them tests something that the measurements cannot show today:

| Joint | What it tests | k1 of the model | k1 of the springs (5.4) | k1 of other formulas that also fit the 10 joints |
|---|---|---|---|---|
| `L15_R30_C10` | Do the effects of both directions multiply? | 1.10 N/deg | 1.04 N/deg | 1.39 N/deg if the C cells add an offset instead (5.5) |
| `L10_R20_C15` | Do the L cells count as much as the R cells? | 0.43 N/deg | 0.53 N/deg | 0.68 N/deg if only the R cells count (5.6) |

## 5. How the formulas were found

The tables of this section and the values of the springs come from `general_model_2Dof_1stDof_study.py`.

### 5.1 Method

1. **Start from the 1Dof model.** Its formulas are kept, and their constants are fitted again on the 10 joints.
2. **Add or change one thing at a time,** as long as the prediction of the joints improves (5.2).
3. **Check the result with the mechanics.** The joint is seen as springs between its two rigid parts, with the geometry of the 2Dof joints (5.4).
4. **Compare with other formulas.** Each table of 5.5 to 5.9 changes one part of the model and keeps the rest. All the constants are fitted again every time.

The tables give the error of the angle (RMS) in two cases:

- **10 joints:** the model is fitted on the 10 joints and compared with the same joints.
- **Joint not used:** the model is fitted on 9 joints and predicts the 10th. This is repeated for each joint.

The second error decided, because the goal is to predict joints that were never measured. When the difference was below 0.1°, the simplest formula was kept.

### 5.2 From the 1Dof model to this one

| Step | Change | 10 joints | Joint not used | Largest error |
|---|---|---|---|---|
| 1 | Formulas of the 1Dof model: k1 = a · [(x + y)² − 0.5], θk = b · y / (y + 0.5 · x), k2 = m · k1 | 2.94° | 3.32° | 7.6° |
| 2 | k1 is multiplied by (1 + cL + cR) | 2.07° | 2.41° | 9.7° |
| 3 | A start angle is added | 1.54° | 1.76° | 5.2° |
| 4 | (x + y)³ replaces (x + y)² − 0.5 | 1.17° | 1.30° | 2.9° |
| 5 | The knee becomes a constant | **1.17°** | **1.31°** | **2.9°** |

- **Step 1.** Without the C cells, the model gives the same curve for the 8 joints with `L15_R20`. In reality, their force at 20° goes from 6 N (`C05`) to 18 N (`C25`).
- **Step 2.** The C cells are added as a factor on the stiffness (5.5).
- **Step 3.** The first degrees need very little force (5.7).
- **Step 4.** The stiffness grows faster with x + y than in the 1Dof formula, which the geometry explains (5.4 and 5.6).
- **Step 5.** After step 4, the formula of the knee gives nearly the same angle for all the measured joints: 24.6° for `R20`, 26.0° for `R25` and 27.0° for `R30`. A constant does as well (5.8).

### 5.3 One curve for all the joints

When each joint has its own θ0, k1, θk and m, the error is 0.7° (RMS). When only k1 changes from one joint to another, and θ0, θk and m are the same for all, it is 0.9°. One number per joint is therefore nearly enough to describe it: its stiffness k1. The question becomes: how does k1 depend on the cells?

The figure shows it. The lines are the final formulas and the points are the best k1 of each joint. On the right, the force of each joint is divided by its k1, and the 10 measured curves fall on nearly the same line.

![Formulas](2Dof_1stDof_general_model/formulas_general_model.png)

### 5.4 The joint seen as springs

![Joint seen as springs](2Dof_1stDof_general_model/principle_general_model.png)

The two rigid parts are cut at 45°: the moving part in the 1st direction, the fixed part in the 2nd direction. (The views are drawn through the middle of the joint.) At the position r in the 1st direction and s in the 2nd direction (in cells from the center, positive on the right), the flexible zone between them has the height

$$
h(r, s) = \max(0.5, \ |r|) + \max(0.5, \ |s|)
$$

It is 1 cell high in the middle, and y + 0.5 cells at the end of the right cells. The zone is replaced by vertical springs, with the same assumptions as for the 1Dof joints: the rigid parts do not deform, a spring twice as high is twice as soft (stiffness E / h, where E depends only on the cells), and its change of height is proportional to the angle.

When the string pulls, the moving part turns by an angle θ around a point at r = r0. The small zone of size dr · ds at the position (r, s) then gives the force

$$
dF = E \cdot \frac{\theta \, (r-r_0)}{h(r, s)} \ dr \ ds
$$

The compressed and the stretched springs balance each other, which gives r0. The string passes at a distance D of about 3.5 cells from the center. Its moment is balanced by the moment of the springs:

$$
F \cdot (D-r_0) = E \cdot \theta \int_{-c_L}^{c_R} \int_{-x}^{y} \frac{(r-r_0)^2}{h(r, s)} \ dr \ ds
$$

The string also presses the two parts together. Because of this, the joint turns around a point 0.2 to 0.4 cell further to the left than r0, but the relation between F and θ stays the same.

The stiffness k1 = F / θ of any joint can be calculated with this equation, up to the constant E. With one value of E for the 10 joints:

| Joint | k1 of the springs (N/deg) | k1 of the formula (N/deg) | Best k1 of the joint (N/deg) |
|---|---|---|---|
| `L15_R20_C05` | 0.281 | 0.344 | 0.363 |
| `L15_R20_C10` | 0.528 | 0.516 | 0.567 |
| `L15_R20_C15` | 0.725 | 0.688 | 0.631 |
| `L15_R20_C20` | 0.890 | 0.860 | 0.965 |
| `L15_R20_C25` | 1.03 | 1.03 | 1.02 |
| `L15_R20_CL10_CR15` | 0.627 | 0.602 | 0.607 |
| `L15_R20_CL10_CR20` | 0.709 | 0.688 | 0.646 |
| `L15_R20_CL10_CR25` | 0.779 | 0.774 | 0.692 |
| `L15_R25_C15` | 1.05 | 1.03 | 0.958 |
| `L15_R30_C15` | 1.45 | 1.46 | 1.56 |

With this single constant, the springs are within 15 % of the best k1 for 9 joints. The exception is `L15_R20_C05` (about 22 % too low). The geometry therefore explains most of the differences between the joints. The equation also explains the form of the formula:

- **The C cells act as a factor.** Each slice of cells in the 2nd direction resists the bending in the same way, so more slices multiply the stiffness. In the springs, the effects of both directions multiply within 3 %.
- **This factor grows less than cL + cR.** The outer slices are higher, so they are softer. From `C10` to `C25`, the springs follow 1 + 0.80 · (cL + cR).
- **The power of x + y is close to 3.** From `R20` to `R30`, the stiffness of the springs grows like (x + y) to the power 2.76, for two reasons:
    - **The moment of the springs** alone gives a power 2.4. This depends on the shape of the flexible zone: the power would be 3 with the same height everywhere, and it is about 2 with the shape of the 1Dof joints, whose height grows faster with r.
    - **The lever arm of the string** gives the rest. With more cells on the right only, r0 moves to the right (0.16 cell for `R20`, 0.45 cell for `R30`). The lever arm D − r0 becomes shorter, so more force is needed.

The exact equation was not kept as the model: it predicts the angles less well than the short formula (table of 5.5) and is less simple to use.

### 5.5 Effect of the C cells

From `C05` to `C25`, the best k1 goes from 0.36 to 1.02 N/deg. The total cL + cR is enough to describe this: `L15_R20_C15` and `L15_R20_CL10_CR20` both have 3 cells, and from 12° to 28° they need the same force within 4 %. (Below 12°, the asymmetric one is softer.)

**Where to put the correction.** The C cells can act on the stiffness, on the knee, or as an offset:

| The C cells act on | Formula | 10 joints | Joint not used |
|---|---|---|---|
| nothing | k1 = a · (x + y)³ | 2.57° | 2.90° |
| the angle of the knee | θk = b + d · (cL + cR) | 1.76° | 2.45° |
| the start angle (offset of the angle) | θ0 = e + d · (cL + cR) | 1.88° | 2.11° |
| the stiffness, as an offset | k1 = a · (x + y)³ + d · (cL + cR) | 1.90° | 2.60° |
| the stiffness, as an offset, free power | k1 = a · (x + y)<sup>n</sup> + d · (cL + cR), n = 6.7 | 1.11° | 1.33° |
| **the stiffness, as a factor** | **k1 = a · (x + y)³ · (1 + cL + cR)** | **1.17°** | **1.31°** |

The offset only works with a power of 6.7, for which there is no reason in the geometry, while the springs give a factor. The factor was therefore chosen. But the measurements alone cannot decide between the two, because `R25` and `R30` were only measured with `C15`.

**Which factor:**

| Factor on a · (x + y)³ | Idea | 10 joints | Joint not used |
|---|---|---|---|
| cL + cR | proportional to the total | 2.01° | 2.26° |
| 1 + d · max(cL, cR) | larger side only | 1.68° | 2.10° |
| 1 + d · cL · cR | product of both sides | 1.23° | 1.73° |
| 1 + d · min(cL, cR) | smaller side only | 1.36° | 1.69° |
| exact equation of the springs (replaces the whole formula) | see 5.4 | 1.50° | 1.63° |
| (cL + cR)<sup>p</sup> | free power (p = 0.62) | 1.21° | 1.47° |
| 1 + d · (cL + cR) | free constant (d = 0.80) | 1.15° | 1.35° |
| 1 + d · cL + e · cR | each side separately (d = 1.14, e = 0.55) | 1.08° | 1.28° |
| 1 + d · √(cL · cR) | mean of both sides (d = 1.68) | 1.09° | 1.26° |
| **1 + cL + cR** | **chosen** | **1.17°** | **1.31°** |

- The three factors just above the chosen one are within 0.1° of it, but they need one or two more constants. The simplest one was kept.
- When d is left free, the fit gives 0.80, like the springs. Replacing it by 1 changes the error by less than 0.05°.
- **Left and right** are supposed to count the same. This cannot be checked, because the thin side is on the left (`CL10`) in the three asymmetric joints.

### 5.6 Effect of the L and R cells

Only three joints show this effect: with `C15`, the best k1 is 0.631 N/deg for `R20`, 0.958 for `R25` and 1.56 for `R30`.

| Formula for k1 / (1 + cL + cR) | Idea | 10 joints | Joint not used |
|---|---|---|---|
| a | no effect | 2.83° | 3.25° |
| a · (x + y) | proportional to the total | 2.18° | 2.47° |
| a · x · y | product of both sides | 1.78° | 2.04° |
| a · (x + y)² | square of the total | 1.54° | 1.75° |
| a · [(x + y)² − 0.5] | formula of the 1Dof model | 1.50° | 1.71° |
| a · (x³ + y³) | sum of both sides | 1.34° | 1.54° |
| a · (x + y)<sup>n</sup> | free power of the total (n = 3.11) | 1.17° | 1.51° |
| a · y² | right side only | 1.19° | 1.36° |
| **a · (x + y)³** | **chosen** | **1.17°** | **1.31°** |

- **The power 3** is close to the free fit (3.11) and to the springs (2.76).
- **The total x + y** was taken from the 1Dof model, where the left and the right cells count the same. It cannot be checked here, because all the joints have `L15`: a · y², which ignores the left cells, does as well.

### 5.7 Start of the curve

In the fitted models, the first zone is soft and ends between 2 and 9°. Several ways to describe it were compared:

| Start of the curve | Constants | 10 joints | Joint not used |
|---|---|---|---|
| nothing special, the curve starts at 0 with the stiffness k1 | 0 | 1.79° | 2.14° |
| start angle that depends on the stiffness, d / k1 | 1 | 1.49° | 1.88° |
| start angle that depends on the C cells, e + d · (cL + cR) | 2 | 1.16° | 1.35° |
| soft zone up to 5.5°, with the stiffness 0.29 · k1 | 2 | 1.06° | 1.23° |
| **same start angle for all the joints (chosen)** | **1** | **1.17°** | **1.31°** |

The soft zone is a little closer to the measurements, but by less than 0.1° and with one more constant.

**Where it comes from.** In the videos, the string first presses the two parts together: the center of the joint goes down by 0.07 cell during the first 4°, and by only 0.13 cell in total at 24° (mean of the joints). Half of this movement therefore happens during the start of the curve, where the force is still small. A part of the start angle can also come from the delay of the force (section 8). The measurements cannot separate these two effects.

### 5.8 Knee and end of the curve

**In the videos,** the right cells close while the joint bends. At the knee, the outer ones are strongly flattened, and the joint becomes stiffer.

![Right cells at the knee](2Dof_1stDof_general_model/knee_videos_general_model.png)

**In the measurements,** the last zone of the fitted models starts between 21 and 28° (25.5° on average), without a clear link with the C cells.

**The springs explain why the knee is nearly the same.** The outer right cells in the middle of the joint are y + 0.5 cells high, and lose about θ · y. If they close when they have lost a part ε of their height, the knee is at

$$
\theta_k = \varepsilon \cdot \frac{y+0.5}{y}
$$

This does not depend on the C cells, and changes by only 7 % between `R20` and `R30`. With θk = 24.5° (0.428 rad), ε is 34 to 37 %.

| Formula for θk | Idea | 10 joints | Joint not used |
|---|---|---|---|
| b · (y + 0.5) / y | springs | 1.18° | 1.32° |
| b · y / (y + 0.5 · x) | formula of the 1Dof model | 1.17° | 1.30° |
| b + d · y | depends on the right cells | 1.16° | 1.34° |
| b + d · (cL + cR) | depends on the C cells | 1.14° | 1.29° |
| **b** | **same knee for all the joints (chosen)** | **1.17°** | **1.31°** |

All of them give the same error within 0.05°, so the simplest one was kept.

**Above the knee,** the rule of the 1Dof model was kept: the joint becomes m times stiffer.

| Formula for k2 | 10 joints | Joint not used |
|---|---|---|
| [d + e · (cL + cR)] · k1 | 1.15° | 1.27° |
| [1 + d / (cL + cR)] · k1 | 1.13° | 1.22° |
| same k2 for all the joints (2.2 N/deg) | 1.13° | 1.22° |
| **m · k1 (chosen)** | **1.17°** | **1.31°** |

The differences are again below 0.1°. The same k2 for all the joints would be as simple, but it cannot be right for the stiffest ones: with `R30` and `C25`, k1 is already 2.2 N/deg, so nothing would change at the knee.

### 5.9 Groups

**For the C cells,** the joints were separated in two groups, and one constant (a, θ0, θk or m) got its own value in each group. The table gives the best of the four cases:

| Groups | Own constant | 10 joints | Joint not used |
|---|---|---|---|
| **No groups (chosen)** | – | **1.17°** | **1.31°** |
| `C05` and `C10` / the others | θk | 1.10° | 1.26° |
| `C05`, `C10` and `CL10_CR15` / the others | θk | 1.12° | 1.25° |
| `C20` and `C25` / the others | m | 1.17° | 1.34° |
| Symmetric / asymmetric joints | θ0 | 1.08° | 1.25° |

The gain is always below 0.1°, so one model is enough for all the C values that were measured.

**For the L and R cells,** there might be groups, but only `L15` with `R20`, `R25` and `R30` were measured. More data with other combinations would be needed for a precise statement. This is not analyzed for now, and the model does not take it into account.

## 6. How the values were found

**Measurements.** For each joint, the force needed to reach 1, 2, 3… degrees during the outbound movement is averaged over its 10 pulls (one per position of the motor). This gives 23 to 34 points per joint, and 290 points in total. The force is first corrected for its delay of 0.25 s, as in [mathematical_models.md](mathematical_models.md#differences-with-the-first-solution).

**Fit.** The four constants (a, θ0, θk and m) are fitted together on the 10 joints. They are the values that minimize

$$
S = \sum_{j=1}^{10} \frac{1}{n_j} \sum_{i=1}^{n_j} \left[ \theta_{\mathrm{model}}(F_{ij}, \ \mathrm{cells}_j) - \theta_{ij} \right]^2
$$

where F<sub>ij</sub> is the force needed to reach the angle θ<sub>ij</sub> of the joint j, and n<sub>j</sub> is its number of points.

- **The error is an angle,** because the model is used to predict an angle.
- **Every joint has the same weight,** because its sum is divided by its number of points.
- **The minimum is found with the Levenberg-Marquardt method,** the usual one for a least squares fit of a non-linear model. It starts from a = 0.004, θ0 = 3°, m = 3.5 and ten values of the knee (20 to 29°), and the best result is kept. With 60 random starts, all of them lead to the same error.

**Origin of each value:**

| Value | Origin | Fitted without one joint |
|---|---|---|
| a = 0.00401 N/deg | fitted | 0.00396 to 0.00408 |
| θ0 = 2.84° | fitted | 2.73 to 3.02° |
| θk = 24.5° | fitted | 23.8 to 25.4° |
| m = 3.46 | fitted | 2.7 to 3.9 |
| power 3 of x + y | rounded. A free fit gives 3.11, the springs 2.76 | – |
| 1 in front of cL + cR | rounded. A free fit gives 0.80, the springs also 0.80 | – |

The last column repeats the fit 10 times, each time without one joint. The values a, θ0 and θk change by 6 % at most. The value m is less certain (about 20 %), because the joints were only measured over a few degrees above the knee. The fitted values are rounded to 3 digits, and the errors of section 3 are calculated with the rounded values.

## 7. How the model was checked

- **Joints not used for the fit.** The error is 1.3° (section 3), and 1.1 to 1.7° when a whole kind of joint is predicted from the others (section 4).
- **Formulas chosen without the joint.** The same 10 joints were used to choose the formulas, so 1.3° could be too optimistic. The choice was therefore repeated without each joint: 288 combinations of formulas were compared on the 9 other joints, and the best one predicted the missing joint. The error becomes 1.7°. This increase comes mostly from `L15_R30_C15` (3.4°) and `L15_R20_C05` (2.5°), the two extreme joints. For the 8 others, the error is 1.2°.
- **Springs.** With one constant only, they give the stiffness of 9 joints out of 10 within 15 % (5.4).
- **Videos.** The moving part was followed on the 2 largest pulls of each joint. In the 1st direction, the point around which it turns is close to the center of the joint: 0.16 cell to the left on average, and 0.42 at most. The springs, pressed together by the string (5.4), give less than 0.1 cell.

The model was not compared with the slow limit tests: there are few of them for the 2Dof joints, and they are not always reliable.

The second and the fourth checks were done once and are not in the scripts. The same goes for the errors in force and on each side of the knee (section 3), the movement of the center (5.7), and the results about the pulls and the delay (section 8).

## 8. Limits

- **Few combinations of L and R.** The model is fitted on the values that we have: `L15` with `R20`, `R25` and `R30`. With more combinations, the coefficients could change, and even the form of the formula.
    - **L was never changed.** For another L, the formulas that describe the 10 joints equally well do not agree any more: for `L10_R20_C15`, they give a k1 of 0.43 to 0.68 N/deg. The springs give 0.53 N/deg: in them, the left cells change k1 less than the right cells (power 2.1 of x + y instead of 2.8), because of the lever arm of the string (5.4). The model should not be used there before a new measurement.
    - **The power 3 rests on one joint,** `L15_R30_C15`. Without it, the square of the 1Dof model would be chosen, and this joint would be predicted with an error of 3.4°.
    - **The C cells were only changed with `R20`.** That both effects multiply comes from the springs (5.4) and is not measured.
- **Above the knee,** the joints were measured over less than 10°, and `L15_R30_C15` only up to its knee. This part of the model is an average behaviour.
- **During the first 5°,** the force is small and changes from one pull to another (by 24 % at 3° and 16 % at 5°, against 8 % at 10° and 5 % at 20°, standard deviation). The start angle is a simplification of this part.
- **The angle is counted from the position just before the pull.** The pulls of a test go from the smallest to the largest, and the joints do not come back completely in between: from the first to the last pull, this position moves by 1.5 to 4.2° in the direction of the bending. For the same angle, the second half of the pulls also needs less force than the first half (11 % less at 10°, 6 % less at 20°). The model describes the mean of the pulls.
- **The delay of the force** of 0.25 s is an estimate. With 0 s and 0.4 s instead, the error on the 10 joints is 1.3° and 1.1°, the start angle 3.7° and 2.4°, and k1 changes by 4 %. The start angle does not disappear, so it is not only an effect of the delay.
- **Same conditions as the tests:** same cells, material, print settings and string position, only the bending movement (outbound) at about 5 deg/s, and only the 1st direction, while the 2nd one is not pulled.

## 9. Scripts

Both scripts are in this folder. Run them from the root of the repository, for example with `python analysis/mathematical_models/general_model_2Dof_1stDof.py`. They do not update this file.

- **`general_model_2Dof_1stDof.py`** makes the model: the fit, the tests of sections 3 and 4, the figures of sections 3, 4 and 5.3, and `general_model_2Dof_1stDof.csv`. To predict other joints, add them to `NEW_JOINTS` at the top of the script. Their values are written in the CSV, and their curves in the figure of section 4. A new measured joint is used automatically once its folder is in `analysis/2Dof_1stDof_raw/` and its fitted model is made with `fit_models.py`.
- **`general_model_2Dof_1stDof_study.py`** prints the comparisons of sections 5 and 6, and draws the two other figures of section 5 (springs and videos). To try another formula, add a line to `TABLES`. It takes about 1 minute and needs the videos of `joint_tests/2Dof_1stDof/`.
