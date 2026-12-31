# General model of the 1Dof joints

This model predicts the angle vs force curve of a 1Dof joint from its geometry only, so it also works for a joint that was never measured. The inputs are:

- **x**: number of cells on the left, starting from the center (`L10`: x = 1.0)
- **y**: number of cells on the right, starting from the center (`R15`: y = 1.5)

The 12 measured joints follow the same formulas. They form **2 groups**, which differ by one constant.

- **Accuracy:** for a given force, the predicted angle is about 2° away from the measured one (RMS). For a joint that was not used to make the model, it is 2.1°, or 2.7° if the formulas are also chosen without this joint (section 7). The models fitted on each joint are at 0.6°.
- **Weak point:** the high forces, above the "knee" of the curve. In the worst case, the error reaches 10°.
- **Where it comes from:** sections 5 and 6 explain how the formulas and the values were found.

## 1. The model

The curve has two straight zones. The **knee** is the angle where the joint becomes stiffer.

| | Formula | Constants |
|---|---|---|
| Stiffness below the knee (N/deg) | **k1(x, y) = a · [(x + y)² − 0.5]** | a = 0.0631 |
| Angle of the knee (deg) | **θk(x, y) = b · y / (y + 0.5 · x)** | b = 57.6 |
| Stiffness above the knee (N/deg) | **k2(x, y) = m · k1(x, y)** | m = 4.71 (group 1)<br>m = 2.35 (group 2) |

The force at the knee is Fk = k1 · θk. The string force F and the angle θ, counted from the position of the joint just before the pull, are then linked by:

| | Up to the knee | Above the knee |
|---|---|---|
| Angle reached with a force F | **θ = F / k1** | **θ = θk + (F − Fk) / k2** |
| Force needed for an angle θ | **F = k1 · θ** | **F = Fk + k2 · (θ − θk)** |

**The two groups and their boundaries:**

| Group | Boundaries | Measured joints |
|---|---|---|
| 1, small joints | y < 1 and x + y < 2<br>(`R05` with `L05` or `L10`) | `L05_R05`, `L10_R05` |
| 2, all the others | y ≥ 1 or x + y ≥ 2 | the 10 other joints |

**Where the model can be used:** at least half a cell on each side, and angles up to about 50°. The measured joints go up to x = 1.5 and y = 2.0. Section 4 is about larger joints.

## 2. How to use it

**Example, `L10_R15`:** x = 1.0 and y = 1.5. As y ≥ 1, it is in group 2.

- k1 = 0.0631 · (2.5² − 0.5) = 0.3628 N/deg
- θk = 57.6 · 1.5 / (1.5 + 0.5 · 1.0) = 43.2°, so Fk = 0.3628 · 43.2 = 15.67 N
- k2 = 2.35 · 0.3628 = 0.8526 N/deg
- Angle for 10 N (below the knee): 10 / 0.3628 = 27.6°. The model fitted on this joint gives 25.0°.
- Angle for 25 N (above the knee): 43.2 + (25 − 15.67) / 0.8526 = 54.1°. The model fitted on this joint gives 50.7°.

In Python:

```python
def joint_shape(x, y):                             # x, y = number of cells on the left, on the right
    k1 = 0.0631 * ((x + y) ** 2 - 0.5)             # stiffness below the knee (N/deg)
    knee = 57.6 * y / (y + 0.5 * x)                # angle of the knee (deg)
    m = 4.71 if y < 1 and x + y < 2 else 2.35      # group 1, group 2
    return k1, knee, m * k1

def angle_from_force(force, x, y):
    k1, knee, k2 = joint_shape(x, y)
    return force / k1 if force <= k1 * knee else knee + (force - k1 * knee) / k2

def force_from_angle(angle, x, y):
    k1, knee, k2 = joint_shape(x, y)
    return k1 * angle if angle <= knee else k1 * knee + k2 * (angle - knee)

print(angle_from_force(10, 1.0, 1.5))              # L10_R15: 27.6 deg
print(force_from_angle(20, 2.0, 1.0))              # L20_R10, never measured: 10.7 N
```

## 3. Comparison with the fitted models

The fitted models are the ones of [mathematical_models.md](mathematical_models.md), section 3.

![All the 1Dof joints](1Dof_general_model/overview_general_model.png)

- **Values:** in each cell, the general model first, then the model fitted on the joint. For the fitted models with 3 zones, k1 and k2 are the mean stiffness below and above the knee.
- **Errors:** difference between the angle of the model and the measured angle, for the same force (RMS). The last column is the largest one, with its sign.
- **Without this joint:** the general model is made again with the 11 other joints, then it predicts this one. This is the error to expect for a new joint.

| Joint | Group | k1 (N/deg) | Knee | k2 (N/deg) | Error, fitted model | Error, general model | Error, without this joint | Largest error of the general model |
|---|---|---|---|---|---|---|---|---|
| [L05_R05](1Dof_general_model/1Dof_L05_R05_general_model.png) | 1 | 0.0316 / 0.0308 | 38.4° / 37.5° | 0.149 / 0.146 | 0.5° | 0.8° | 0.9° | −1.7° at 0.7 N |
| [L05_R10](1Dof_general_model/1Dof_L05_R10_general_model.png) | 2 | 0.110 / 0.112 | 46.1° / 50.2° | 0.259 / 0.244 | 0.9° | 1.4° | 1.4° | −3.2° at 7.1 N |
| [L05_R15](1Dof_general_model/1Dof_L05_R15_general_model.png) | 2 | 0.221 / 0.212 | 49.4° / 51.3° | 0.519 / 0.405 | 0.5° | 1.7° | 1.9° | −4.0° at 12.8 N |
| [L05_R20](1Dof_general_model/1Dof_L05_R20_general_model.png) | 2 | 0.363 / 0.346 | 51.2° / 55.8° | 0.853 / 1.49 | 0.6° | 1.7° | 2.0° | −3.8° at 18.2 N |
| [L10_R05](1Dof_general_model/1Dof_L10_R05_general_model.png) | 1 | 0.110 / 0.104 | 28.8° / 20.8° | 0.520 / 0.422 | 0.4° | 1.8° | 2.1° | +5.1° at 3.3 N |
| [L10_R10](1Dof_general_model/1Dof_L10_R10_general_model.png) | 2 | 0.221 / 0.234 | 38.4° / 40.3° | 0.519 / 0.668 | 0.3° | 1.7° | 1.9° | +5.1° at 19.7 N |
| [L10_R15](1Dof_general_model/1Dof_L10_R15_general_model.png) | 2 | 0.363 / 0.400 | 43.2° / 47.6° | 0.853 / 1.92 | 0.7° | 3.0° | 3.3° | +10.2° at 34.4 N |
| [L10_R20](1Dof_general_model/1Dof_L10_R20_general_model.png) | 2 | 0.536 / 0.573 | 46.1° / 44.3° | 1.26 / 1.54 | 0.5° | 3.2° | 3.6° | +4.3° at 10.9 N |
| [L15_R05](1Dof_general_model/1Dof_L15_R05_general_model.png) | 2 | 0.221 / 0.182 | 23.0° / 16.8° | 0.519 / 0.492 | 0.3° | 1.3° | 1.7° | −2.7° at 2.7 N |
| [L15_R10](1Dof_general_model/1Dof_L15_R10_general_model.png) | 2 | 0.363 / 0.360 | 32.9° / 37.7° | 0.853 / 0.822 | 0.5° | 1.9° | 2.1° | −4.1° at 25.6 N |
| [L15_R15](1Dof_general_model/1Dof_L15_R15_general_model.png) | 2 | 0.536 / 0.543 | 38.4° / 46.5° | 1.26 / 2.36 | 0.8° | 1.3° | 1.4° | −3.7° at 28.0 N |
| [L15_R20](1Dof_general_model/1Dof_L15_R20_general_model.png) | 2 | 0.741 / 0.702 | 41.9° / 45.5° | 1.74 / 3.32 | 0.9° | 1.7° | 1.9° | −3.3° at 24.3 N |
| **All joints** (RMS) |  |  |  |  | **0.6°** | **1.9°** | **2.1°** |  |

- **k1** is within 10 % of the fitted value for 11 joints. For `L15_R05` it is 22 % too high.
- **The knee** is within 5° for 9 joints, and 6 to 8° away for `L10_R05`, `L15_R05` and `L15_R15`.
- **k2** is the least accurate: it is about half of the fitted value for the joints that end very stiff, such as `L10_R15` and `L15_R20`. The knee of the model often comes a few degrees too early, which compensates a part of it.
- **Up to the knee, the predictions are better:** 1.8° of error (at most 5°), against 2.7° above it (at most 11°), for joints not used to make the model.
- **In force:** for a given angle, from 10° on, the predicted force is typically 7 % away from the measured one, and less than 16 % in 9 cases out of 10 (same joints).

Same comparison with several joints per figure: [L05](1Dof_general_model/L05_joints_comparison_general_model.png), [L10](1Dof_general_model/L10_joints_comparison_general_model.png), [L15](1Dof_general_model/L15_joints_comparison_general_model.png), [R05](1Dof_general_model/R05_joints_comparison_general_model.png), [R10](1Dof_general_model/R10_joints_comparison_general_model.png), [R15](1Dof_general_model/R15_joints_comparison_general_model.png), [R20](1Dof_general_model/R20_joints_comparison_general_model.png).

## 4. Joints that were never measured

In steps of half a cell, all the sizes inside the measured range are already measured. A new joint is therefore larger, with `L20` or `R25` for example, and always in group 2. These tests show how the model does on joints it was not made with:

| Test | RMS error |
|---|---|
| Each joint, predicted from the 11 others | 2.1° (0.9 to 3.6°) |
| The 3 joints with x + y ≥ 3, predicted from the 9 smaller ones | 2.3° (1.4 to 3.5°) |
| The 6 joints with x + y ≥ 2.5, predicted from the 6 smaller ones | 2.4° (1.4 to 3.6°) |

**Predictions for four new joints:**

| Joint | x | y | k1 (N/deg) | Knee | Force at the knee | k2 (N/deg) |
|---|---|---|---|---|---|---|
| `L20_R05` | 2.0 | 0.5 | 0.363 | 19.2° | 7.0 N | 0.853 |
| `L20_R10` | 2.0 | 1.0 | 0.536 | 28.8° | 15.4 N | 1.26 |
| `L10_R25` | 1.0 | 2.5 | 0.741 | 48.0° | 35.6 N | 1.74 |
| `L20_R20` | 2.0 | 2.0 | 0.978 | 38.4° | 37.6 N | 2.30 |

![New joints](1Dof_general_model/new_joints_general_model.png)

- **Up to the knee,** these predictions can be used like the ones of section 3.
- **Above the knee (dashed),** the real force is probably higher. The largest measured joints are already about twice as stiff as the model there (k2 of `L15_R15` and `L15_R20`).
- **To check the model,** `L20_R10` is a good joint to print and measure. It tests both formulas outside the measured range, with moderate forces (about 30 N at 40°).

## 5. How the formulas were found

The tables of this section come from `general_model_1Dof_study.py`.

### 5.1 Method

1. **Describe each curve with three numbers.** Two straight zones are enough: when each joint has its own k1, θk and k2, the error is 0.8° on average (RMS). With up to 3 zones, the fitted models are at 0.6°. The question becomes: how do k1, θk and k2 depend on x and y?
2. **Find the form of the formulas with the mechanics.** The joint is seen as a row of springs between its two rigid parts (5.2). This gives the formulas of k1 (5.3) and θk (5.4).
3. **Compare them with other formulas.** Each table below changes one part of the model and keeps the rest. All the constants are fitted again every time.

The tables give the error of the angle (RMS) in two cases:

- **12 joints:** the model is fitted on the 12 joints and compared with the same joints.
- **Joint not used:** the model is fitted on 11 joints and predicts the 12th. This is repeated for each joint.

The second error decided, because the goal is to predict joints that were never measured. A formula with many constants can follow the 12 joints well and still predict a new joint badly. When the difference was below 0.1°, the simplest formula was kept.

In the figure, the lines are the final formulas and the points are the values read on the model fitted on each joint.

![Formulas](1Dof_general_model/formulas_general_model.png)

### 5.2 The joint seen as springs

![Joint seen as springs](1Dof_general_model/principle_general_model.png)

The rigid parts are cut at 45°. At the position r (in cells from the center, positive on the right), the flexible zone between them has the height

$$
g(r) = \max(1, \ 2 |r|)
$$

It is 1 cell high in the middle, 2 cells at r = 1 and 3 cells at r = 1.5. This zone is replaced by a row of vertical springs, with three assumptions:

- The rigid parts do not deform.
- All the springs are made of the same cells, so a spring twice as high is twice as soft. Its stiffness is E / g(r), where E depends only on the cells (material, size, print).
- The change of height of a spring is proportional to the angle. This is exact for small angles and an approximation at large angles.

When the string pulls, the moving part turns by an angle θ around a point c. The cells on the right of c are compressed and the cells on the left are stretched, as in the videos. The spring at r changes its height by θ · (r − c), with θ in radians. The springs between r and r + dr then give the force

$$
dF = E \cdot \frac{\theta (r-c)}{g(r)} \ dr
$$

**Position of c.** The compressed and the stretched springs balance each other:

$$
\int_{-x}^{y} \frac{r-c}{g(r)} \ dr = 0 \quad \Rightarrow \quad c = \frac{y-x}{2+\ln(4xy)}
$$

With as many cells on the left as on the right, the joint turns around its center. Otherwise, c moves towards the side that has more cells.

**Force for an angle θ.** The string passes at a distance D from the center (about 4 cells). Its moment around c is balanced by the moment of the springs:

$$
F \cdot (D-c) = E \cdot \theta \int_{-x}^{y} \frac{(r-c)^2}{g(r)} \ dr
$$

The integral has an exact value:

$$
\int_{-x}^{y} \frac{(r-c)^2}{g(r)} \ dr = \frac{1}{8} \left[ (x+y)^2 - \frac{1}{3} + (y-x)^2 \cdot \frac{\ln(4xy)-2}{\ln(4xy)+2} \right]
$$

These equations are valid with at least half a cell on each side. The string also presses the two parts together. This moves c by less than 0.2 cell and does not change the relation between F and θ.

### 5.3 Stiffness below the knee: k1

**In the measurements,** the joints with the same total number of cells have nearly the same k1, whatever the side of the cells:

| Total x + y | k1 of the fitted models (N/deg) | Formula (N/deg) |
|---|---|---|
| 1.0 | 0.0308 (`L05_R05`) | 0.0316 |
| 1.5 | 0.112 (`L05_R10`), 0.104 (`L10_R05`) | 0.110 |
| 2.0 | 0.212 (`L05_R15`), 0.234 (`L10_R10`), 0.182 (`L15_R05`) | 0.221 |
| 2.5 | 0.346 (`L05_R20`), 0.400 (`L10_R15`), 0.360 (`L15_R10`) | 0.363 |
| 3.0 | 0.573 (`L10_R20`), 0.543 (`L15_R15`) | 0.536 |
| 3.5 | 0.702 (`L15_R20`) | 0.741 |

**The springs give the same result.** In the last equation of 5.2, the term in (y − x)² is small: without it, the result changes by less than 9 % for the measured joints. D − c is also nearly the same for all the joints (± 10 %). What remains is

$$
k_1 = \frac{F}{\theta} = a \cdot \left[ (x+y)^2 - \frac{1}{3} \right]
$$

The constant a contains everything that is common to the joints: E, the distance of the string and the conversion of the angle to degrees.

The stiffness grows faster than the number of cells, because a cell far from the center is deformed more and also acts with a longer lever arm. This is why half a cell changes a small joint a lot (k1 is 3.5 times higher from `L05_R05` to `L05_R10`) and a large joint much less (1.4 times from `L15_R15` to `L15_R20`).

**The 1/3 was replaced by 0.5.** With 1/3, the model is 31 % too stiff for the smallest joint, `L05_R05`. When this constant is left free, the fit gives 0.52, which was rounded to 0.5. It only matters for small joints: (x + y)² is 1 for `L05_R05` and 12.25 for `L15_R20`.

**Formulas compared:**

| Formula for k1 | Idea | 12 joints | Joint not used |
|---|---|---|---|
| a · (x + y) | proportional to the total | 8.56° | 17.46° |
| a · x · y | product of both sides | 4.85° | 8.34° |
| a · x<sup>p</sup> · y<sup>q</sup> | product, free powers | 3.35° | 6.74° |
| a · x<sup>p</sup> + d · y<sup>q</sup> | sum of both sides, free powers | 4.03° | 6.36° |
| a · (x + y)² | square of the total | 3.69° | 5.63° |
| a · (x + y)<sup>n</sup> | free power of the total (n = 2.44) | 2.46° | 3.50° |
| a · [(x + y)² − 1/3] | springs, short formula | 2.41° | 2.86° |
| exact equation of the springs | with D = 4 cells | 2.27° | 2.86° |
| exact equation of the springs | with the same D − c for all the joints | 2.26° | 2.75° |
| a · [(x + w · y)² − 0.5] | free weight on the right cells (w = 0.97) | 1.90° | 2.20° |
| a · [(x + y)² − d] | free constant (d = 0.52) | 1.91° | 2.20° |
| **a · [(x + y)² − 0.5]** | **chosen** | **1.92°** | **2.14°** |

- The formulas that treat x and y separately predict new joints badly.
- The left and the right cells count the same: with a free weight on the right cells, the fit gives 0.97.
- The exact equation of the springs does not predict better than the short formula.

### 5.4 Angle of the knee: θk

**In the videos,** the right cells close while the joint bends. At the knee, they are almost closed, and the joint becomes stiffer. With `R05`, there is only half a cell on the right, which folds between the rigid parts (last column).

![Right cells at the knee](1Dof_general_model/knee_videos_general_model.png)

**In the measurements,** the knee goes from 17° (`L15_R05`) to 56° (`L05_R20`). It comes later with more cells on the right, and earlier with more cells on the left.

**The springs explain it.** The outer right cells are at r = y. Their height is 2y, and it decreases by θ · (y − c). At the knee, they have lost this part of their height:

$$
\varepsilon = \frac{\theta_k \cdot (y-c)}{2y}
$$

If the cells close for the same ε in all the joints, the knee is at

$$
\theta_k = \frac{2 \varepsilon \cdot y}{y-c}
$$

With more cells on the left, c moves to the left. The right cells are then shortened more for the same angle, and the knee comes earlier.

**Simplification.** The formula of c contains a logarithm. For the measured joints, it gives 0.22 to 0.37 times (y − x), so c was replaced by (y − x) / 3. Then y − c = 2/3 · (y + 0.5 · x), and

$$
\theta_k = 3 \varepsilon \cdot \frac{y}{y+0.5x} = b \cdot \frac{y}{y+0.5x}
$$

The value 0.5 comes from this calculation and not from a fit. Only b is fitted: b = 57.6°, or 1.005 rad, which means ε = 1.005 / 3 = 0.34. The knee comes when the outer right cells have lost about one third of their height.

**Formulas compared:**

| Formula for θk | Idea | 12 joints | Joint not used |
|---|---|---|---|
| b | same knee for all the joints (42°) | 3.38° | 4.12° |
| b + d · y | right side only | 2.55° | 3.39° |
| b + d · x / y | ratio of both sides | 2.04° | 2.78° |
| b + d · x + e · y | each side separately | 2.10° | 2.67° |
| b + d · (y − x) | difference of both sides | 2.10° | 2.57° |
| b · y / (x + y) | share of the right side | 2.03° | 2.31° |
| b · y / (y + w · x) | free weight on the left cells (w = 0.56) | 1.91° | 2.23° |
| b · y / (y − c) | springs, exact c | 1.85° | 2.09° |
| **b · y / (y + 0.5 · x)** | **chosen** (springs, c = (y − x) / 3) | **1.92°** | **2.14°** |

**Check on the videos, without using the forces.** The moving part was followed on the 2 largest pulls of each joint. Its movement gives the point c (mean between 10° and the knee, positive on the right), and then ε at the knee of the fitted model:

| Joint | c in the videos (cells) | (y − x) / 3 | Knee of the fitted model | ε at this knee |
|---|---|---|---|---|
| `L05_R05` | +0.06 | 0.00 | 37.5° | 29 % |
| `L05_R10` | +0.32 | +0.17 | 50.2° | 30 % |
| `L05_R15` | +0.50 | +0.33 | 51.3° | 30 % |
| `L05_R20` | +0.55 | +0.50 | 55.8° | 35 % |
| `L10_R05` | −0.21 | −0.17 | 20.8° | 26 % |
| `L10_R10` | +0.07 | 0.00 | 40.3° | 33 % |
| `L10_R15` | +0.12 | +0.17 | 47.6° | 38 % |
| `L10_R20` | +0.22 | +0.33 | 44.3° | 34 % |
| `L15_R05` | −0.37 | −0.33 | 16.8° | 26 % |
| `L15_R10` | −0.06 | −0.17 | 37.7° | 35 % |
| `L15_R15` | 0.00 | 0.00 | 46.5° | 41 % |
| `L15_R20` | +0.04 | +0.17 | 45.5° | 39 % |

- **c** follows 0.35 · (y − x) + 0.02 on average (correlation 0.93), which is close to the (y − x) / 3 of the formula. For a single joint, the difference is at most 0.17 cell.
- **ε** is 33 % on average and stays between 26 and 41 %, while the knee goes from 17° to 56°. The cells do close for a similar shortening in all the joints.
- **Compared with the drawn shape of the joint,** the shortening is larger, because the moving part is already turned by 7 to 12° when these pulls start (section 8). Counted from the drawn shape, ε is 41 % on average, between 35 and 47 %.

### 5.5 Stiffness above the knee: k2

Above the knee, the closed cells no longer behave like the springs of 5.2, and the mechanics gives no simple formula. The simplest rule was kept: the joint becomes m times stiffer, with the same m for all the joints of a group.

$$
k_2 = m \cdot k_1
$$

**Rules compared for m** (group 2, the constant of group 1 is kept):

| Rule for m | 12 joints | Joint not used | Largest error |
|---|---|---|---|
| 1 + d · y | 2.02° | 2.73° | 7.3° |
| d + e · y | 1.90° | 2.56° | 7.8° |
| 1 + d · x · y | 2.05° | 2.40° | 8.2° |
| 1 + d · (x + y)² | 2.03° | 2.28° | 7.0° |
| d · (x + y)<sup>r</sup> | 1.92° | 2.25° | 10.1° |
| d · (x + y) | 1.99° | 2.23° | 6.6° |
| **constant (chosen)** | **1.92°** | **2.14°** | **10.2°** |

None of them predicts a new joint better than a constant. The rule d · (x + y) is close, with a smaller largest error, but the constant is simpler.

### 5.6 The two groups

The formulas of k1 and θk, with their constants a and b, are the same for the 12 joints. Only m needs groups. With k1 and θk from the formulas, the m that suits each joint best is 4.8 for `L05_R05` and 4.7 for `L10_R05`, but only 1.4 to 3.8 for the other joints. (`L10_R20` gives no realistic value, because its k1 is already higher than the formula.)

On the third graph of 5.1, four larger joints also have a high k2 / k1 (`L05_R20`, `L10_R15`, `L15_R15` and `L15_R20`), but only over the last 3 to 7° of their curve. In group 1, the stiff part covers 20 to 33°.

**Groups compared:**

| Groups | 12 joints | Joint not used | Largest error |
|---|---|---|---|
| No groups | 2.76° | 3.46° | 11.8° |
| Group 1 = `L05_R05` alone | 2.62° | 4.11° (11 joints) | 10.4° |
| Group 1 = the four `L05` joints | 2.64° | 4.64° | 10.6° |
| Group 1 = the six joints with x + y < 2.5 | 2.68° | 3.54° | 12.1° |
| Group 1 = the three `R05` joints | 2.65° | 3.47° | 12.2° |
| Group 1 = the three joints with x + y < 2 (`L05_R05`, `L05_R10`, `L10_R05`) | 1.99° | 2.30° | 10.0° |
| **Group 1 = `L05_R05` and `L10_R05` (chosen)** | **1.92°** | **2.14°** | **10.2°** |
| 3 groups, the third with y ≥ 1.5 and x + y ≥ 2.5 | 1.87° | 2.21° | 5.7° |
| 3 groups, the third with x + y ≥ 3 | 1.91° | 2.18° | 10.1° |
| 3 groups, the third = the other `L05` joints | 1.86° | 2.10° | 9.9° |

- **The small joints** are very soft at first, then become 4.7 times stiffer. The other joints become 2.35 times stiffer.
- **`L10_R05`** has to be with `L05_R05`: when `L05_R05` is alone in its group, the error of `L10_R05` rises to 10°. (In this case, `L05_R05` itself cannot be predicted from the others, which leaves 11 joints.)
- **`L05_R10`** has as few cells as `L10_R05`, but it already behaves like the larger joints.
- **A third group** changes the error by less than 0.1°. In the best case, it reduces the largest error from 10° to 6°, but it does not predict new joints better. The simpler solution was kept.

**The springs lead to the same groups.** The equations of 5.2 can also be solved for the whole curve, with springs that become rigid once they are compressed by 39 %. This complete model has two constants only (E and the 39 %) and no groups, and it follows the 12 curves within 2.8° (RMS). The two joints it describes worst are `L05_R05` and `L10_R05` (4.9° and 5.0°, against 1.5 to 2.7° for the others). With so few cells, these two joints probably do not behave like a row of springs any more. The complete model was not kept, because it is less precise and gives no simple formula.

## 6. How the values were found

**Measurements.** For each joint, the force needed to reach 1, 2, 3… degrees during the outbound movement is averaged over its 18 or 19 pulls (one per position of the motor). This gives 48 to 60 points per joint, and 659 points in total. The force is first corrected for its delay of 0.25 s, as in [mathematical_models.md](mathematical_models.md#differences-with-the-first-solution).

**Fit.** The four constants (a, b, and the m of each group) are fitted together on the 12 joints. They are the values that minimize

$$
S = \sum_{j=1}^{12} \frac{1}{n_j} \sum_{i=1}^{n_j} \left[ \theta_{\mathrm{model}}(F_{ij}, x_j, y_j) - \theta_{ij} \right]^2
$$

where F<sub>ij</sub> is the force needed to reach the angle θ<sub>ij</sub> of the joint j, and n<sub>j</sub> is its number of points.

- **The error is an angle,** because the model is used to predict an angle. With an error in force, the stiff joints would decide almost everything: the largest force is 48 N for `L15_R20` and 4 N for `L05_R05`.
- **Every joint has the same weight,** because its sum is divided by its number of points.
- **The minimum is found with the Levenberg-Marquardt method,** the usual one for a least squares fit of a non-linear model. It starts from a = 0.06, b = 60 and m = 3. With 60 random starts, 55 lead to the same values, and the 5 others stop at a much larger error (8.3° instead of 1.9°).

**Origin of each value:**

| Value | Origin | Fitted without one joint |
|---|---|---|
| a = 0.0631 N/deg | fitted | 0.0620 to 0.0638 |
| b = 57.6° | fitted | 57.2 to 59.0° |
| m = 4.71 (group 1) | fitted, rests on 2 joints | 4.60 to 5.07 |
| m = 2.35 (group 2) | fitted, rests on 10 joints | 2.30 to 2.50 |
| 0.5 in the formula of k1 | 1/3 in the springs. A free fit gives 0.52, rounded to 0.5 | – |
| 0.5 in the formula of θk | from the springs, with c = (y − x) / 3. A free fit gives 0.56 | – |

The last column repeats the fit 12 times, each time without one joint. The values change by 8 % at most, so none of them depends on a single joint. The fitted values are rounded to 3 digits, and the errors of section 3 are calculated with the rounded values.

## 7. How the model was checked

- **Joints not used for the fit.** The error is 2.1° (section 3), and 2.3 to 2.4° when large joints are predicted from smaller ones (section 4).
- **Formulas chosen without the joint.** The same 12 joints were used to choose the formulas, so 2.1° could be too optimistic. The choice was therefore repeated without each joint: 120 combinations of formulas and groups were compared on the 11 other joints, and the best one predicted the missing joint. The formula of θk and the groups came out the same 12 times out of 12, the formula of k1 and the constant m 11 times. The error becomes 2.7°. This increase comes mostly from `L05_R05` (5.4° instead of 0.9°), because the value 0.5 in k1 rests on this joint. For the 11 others, the error is 2.3°.
- **Videos.** The point c and the shortening of the right cells confirm the formula of the knee without using the forces (5.4).
- **Complete spring model.** It follows the 12 curves within 2.8° with two constants only, and it points to the same groups (5.6).

The last three checks were done once and are not in the scripts. The same goes for the errors in force and on each side of the knee (section 3), and for the results about the slow limit tests, the start position and the delay (section 8).

## 8. Limits

- **Above the knee,** the geometry does not explain well how stiff the joints become (third graph of 5.1). This part is an average behaviour.
- **`L10_R10`, `L10_R15` and `L10_R20` are 6 to 10 % stiffer than the formula.** In the slow limit tests (about 1 deg/s), they also stand out: compared with the formula, they are about 11 % stiffer than the three other joints tested. It therefore comes from the joints and not from one test session. It could be the print, or the whole cell on the left (`L05` and `L15` end with half a cell). A joint with `L20` would help to know.
- **Group 1 rests on two joints only.** All the new joints are in group 2, which rests on ten.
- **The angle is counted from the position just before the pull.** The pulls of a test go from the smallest to the largest, and the joints do not come back completely in between: from the first to the last pull, this position moves by 4 to 8° in the direction of the bending. The force needed for a given angle stays the same within about 4 %, so the model is not affected. But counted from the position before the first pull, the angle is larger by this amount.
- **Same conditions as the tests:** same cells, material, print settings and string position, and only the bending movement (outbound) at about 5 deg/s.
- **Only for the 1Dof joints.** The 2Dof joints have another geometry and are a separate analysis.
- **The delay of the force** has little influence. With a correction of 0 to 0.5 s instead of 0.25 s, the error stays between 1.9 and 2.1°, b and m stay the same, and a changes by about 2 % per 0.1 s.

## 9. Scripts

Both scripts are in this folder. Run them from the root of the repository, for example with `python analysis/mathematical_models/general_model_1Dof.py`. They do not update this file.

- **`general_model_1Dof.py`** makes the model: the fit, the test without each joint, the figures of sections 3, 4 and 5.1, and `general_model_1Dof.csv`. To predict other joints, add them to `NEW_JOINTS` at the top of the script. Their values are written in the CSV, and their curves in the figure of section 4. The groups can be changed there too (`GROUPS`).
- **`general_model_1Dof_study.py`** prints the comparisons of sections 5 and 6, and draws the two other figures of section 5 (springs and videos). To try another formula, add a line to the lists at the top of the script. It takes about 1 minute and needs the videos of `joint_tests/`.
