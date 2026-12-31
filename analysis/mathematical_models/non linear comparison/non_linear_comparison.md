# Non linear comparison: the 2nd Dof while the 1st direction is pulled

The general models of the 2Dof joints were made with only one direction pulled at a time. Three joints, `L15_R20_C10`, `L15_R20_C15` and `L15_R20_C20`, were also bent in their 2nd direction while the string of the 1st direction was pulling. These tests are used here to answer two questions, without changing the models:

1. Does the [general model of the 2nd Dof](../general_model_2Dof_2ndDof.md) still work when the 1st direction is pulled?
2. Can the out-of-plane angle of the joint be predicted from the force only, with the [general model of the 1st Dof](../general_model_2Dof_1stDof.md)?

The results in short:

- **The model of the 2nd Dof generalizes only partly.** It still works when the 1st direction is pulled a little (out-of-plane angle up to about 4°), and for 2nd Dof angles above about 15°. For smaller angles and a stronger pull, it does not generalize well: at 5°, the joints need about twice the force of the model, so the model predicts too much bending, by up to 5.6°.
- **The curve changes its shape.** The soft start of the joint disappears. The force becomes proportional to the angle, instead of growing like the angle to the power 3/2.
- **The two directions are not independent.** The bending in the 2nd direction also depends on the force of the 1st one. The two general models can therefore not simply be used side by side for a joint that is bent in both directions. This is a limit of this work (section 6).
- **The out-of-plane angle can be estimated from the force.** Compared with the videos, the model is 1.8° too high on average, and up to 4.7° for the strongest pull. The videos themselves are only precise to about 1.5°.

## 1. The tests

The string of the 1st direction pulls first and stays pulled. Then a string of the 2nd direction pulls. The test has five positions of the 1st Dof, with 6 pulls of the 2nd Dof on each side. In position 1, the 1st direction is not pulled. These pulls are among those used to make the model of the 2nd Dof. The pulls of positions 2 to 5 were never used for a model.

| 1st Dof position | Turn of the motor of the 1st direction | Force of the 1st direction at the end of its pull (N) | Out-of-plane angle |
|---|---|---|---|
| 1 | 0° | 0 | 0° |
| 2 | 45° | 1.2 / 0.5 / 1.3 | 3.6 / 3.0 / 3.0° |
| 3 | 90° | 3.4 / 2.3 / 4.8 | 7.7 / 5.9 / 7.8° |
| 4 | 135° | 6.2 / 5.0 / 9.7 | 12.1 / 9.8 / 12.1° |
| 5 | 180° | 9.6 / 8.3 / 15.0 | 16.8 / 14.4 / 15.6° |

The three values are those of `C10`, `C15` and `C20`. The out-of-plane angles are measured in the videos (section 4).

The measurements are processed as for the models. The force is corrected for its delay of 0.25 s, only the outbound movement is used, and the force needed to reach 1, 2, 3… degrees is averaged over the pulls. The error is the predicted angle minus the measured angle, for the same force. The angle of the 2nd Dof is counted from the start of each video, before both pulls. Section 5 shows the effect of these choices.

## 2. Does the model of the 2nd Dof still work?

![2nd Dof with the 1st direction pulled](2nd_Dof_general_model.png)

The model has one curve per joint, whatever the position of the 1st Dof. The table gives its error (RMS of the 6 sides: 3 joints with 2 sides each). It also gives the measured force divided by the force of the model, as the mean of the 6 sides with the smallest and the largest value.

| 1st Dof position | 1 | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|
| Error, all angles | 1.4° | 1.4° | 1.7° | 2.0° | 2.5° |
| Error up to 10° | 0.7° | 0.9° | 2.0° | 2.4° | 3.1° |
| Error above 10° | 1.6° | 1.5° | 1.6° | 1.7° | 2.0° |
| Force / model at 5° | 0.9 (0.6 to 1.1) | 1.1 (0.7 to 1.4) | 1.7 (1.2 to 2.1) | 1.9 (1.4 to 2.5) | 2.1 (1.7 to 3.1) |
| Force / model at 10° | 1.0 (0.8 to 1.1) | 1.0 (0.8 to 1.2) | 1.3 (1.0 to 1.4) | 1.3 (1.1 to 1.5) | 1.4 (1.2 to 1.7) |
| Force / model at 15° | 1.0 (0.9 to 1.1) | 1.0 (0.9 to 1.1) | 1.1 (1.0 to 1.2) | 1.1 (1.0 to 1.3) | 1.2 (1.0 to 1.3) |
| Force / model at 20° | 1.0 (0.8 to 1.0) | 1.0 (0.8 to 1.1) | 1.0 (0.9 to 1.1) | 1.0 (0.9 to 1.2) | 1.0 (0.9 to 1.1) |

- **Position 2: the model still works.** The error is nearly the same as without the 1st direction.
- **Positions 3 to 5, small angles: it does not.** Up to 10°, the error is 3 to 4 times larger than in position 1. The joints need more force than the model, so for a given force the predicted angle is too large. The worst case is the positive side of `C10` in position 5: it needs 3.1 times the force of the model at 5°, and the error reaches 5.6° at 3°.
- **Positions 3 to 5, larger angles: yes, above about 15°.** The curves of the five positions come together. Above 15°, the error is 1.5 to 1.8°, which is not more than in position 1 (1.8°). Between 10 and 15°, it is still 1.6 to 2.3°, against 0.7° in position 1. At 20°, the force differs from position 1 by 5 % on average, and by 21 % at most. The model was already too stiff for `C15` without the 1st direction, and this does not change.

Force needed to reach 5° and 20° (N):

| Joint | Side | 5°: model | position 1 | position 3 | position 5 | 20°: model | position 1 | position 3 | position 5 |
|---|---|---|---|---|---|---|---|---|---|
| `C10` | positive | 0.56 | 0.41 | 1.15 | 1.72 | 4.5 | 4.3 | 4.9 | 4.9 |
| `C10` | negative | 0.56 | 0.61 | 1.07 | 0.99 | 4.5 | 4.5 | 4.5 | 4.5 |
| `C15` | positive | 1.36 | 0.82 | 1.95 | 2.50 | 10.9 | 9.2 | 9.9 | 9.5 |
| `C15` | negative | 1.36 | 0.98 | 1.62 | 2.26 | 10.9 | 9.6 | 9.7 | 9.8 |
| `C20` | positive | 2.60 | 2.44 | 4.31 | 5.65 | 20.8 | 21.5 | 22.2 | 22.0 |
| `C20` | negative | 2.60 | 2.86 | 4.86 | 5.36 | 20.8 | 20.4 | 21.3 | 21.5 |

**The shape of the curve changes.** A curve F = c · θ<sup>n</sup> was fitted on each measured curve, up to 25°. The model has n = 1.5. On the right of the next figure, n falls from about 1.5 to 1.0 when the out-of-plane angle grows, in nearly the same way for the three joints.

![Error and shape of the curve](2nd_Dof_errors.png)

With n = 1, the force is proportional to the angle, as for the springs of the [2nd Dof document](../general_model_2Dof_2ndDof.md#64-the-joint-seen-as-springs). In position 5, the straight line F = K · θ gives the angle with an error of 0.2 to 1.0° up to 25° (RMS), against 1.6 to 2.7° for the best curve with the power 3/2. The slope K is 0.242 N/deg for `C10`, 0.485 for `C15` and 1.09 for `C20`. Divided by the best k of the joint without the 1st direction, it gives nearly the same number for the three joints (4.5 to 4.8). The effect of the C cells is therefore the same as before, and only the shape of the curve changes.

**Possible reason, not verified:** the string of the 1st direction presses the two parts of the joint together. The joint could then already be past its soft start when the 2nd Dof begins to move. This does not explain why the curves come together at larger angles.

**The string of the 1st direction also moves the 2nd Dof a little.** Before the 2nd pull, the joint moves sideways by 0.2 to 1.5° on average, towards the negative side. This explains why the two sides of `C10` need different forces in position 5: 1.7 and 1.0 N at 5°. Counted from the position just before the 2nd pull, they need 1.5 and 1.6 N.

**Two checks of the measurements:**

- **The angle is still right on a tilted part.** In 24 pulls of positions 3 and 5, the angle of the tracking was compared with the inclination of the outline of the part in the image, from 1 to 12°. The difference is 0.2° on average (standard deviation up to 0.5°).
- **The additional force is not an offset of the load cell.** Just before its pull, the string of the 2nd direction has a force of 0 N, within 0.02 N.

## 3. Out-of-plane angle from the force

The general model of the 1st Dof gives the angle θ1 for the force F1 of the string of the 1st direction. The knee of this model (24.5°) is never reached here, so only its first part is needed:

**θ1 = 2.84 + F1 / k1**, with k1 = 0.00401 · (x + y)³ · (1 + cL + cR)

This gives k1 = 0.516 N/deg for `C10`, 0.688 for `C15` and 0.860 for `C20`. For example, `C15` pulled with 8.3 N: θ1 = 2.84 + 8.3 / 0.688 = 14.9°. F1 is the largest force at the end of the pull of the 1st direction, just before the 2nd pull. The prediction is compared with two other values:

- **Tests of the 1st direction:** angle of the same joint in its own tests of the 1st direction, with the camera on the side, for the same force at the end of a pull.
- **Videos:** angle measured in the videos of the tests used here (section 4). This is the mean of the 13 pulls of the position: 6 on each side, and one where only the 1st direction is pulled.

| Joint | 1st Dof position | Force F1 (N) | General model | Tests of the 1st direction | Videos | Model − videos |
|---|---|---|---|---|---|---|
| `C10` | 2 | 1.2 | **5.2°** | 4.4° | 3.6° | +1.6° |
| `C10` | 3 | 3.4 | **9.5°** | 8.8° | 7.7° | +1.8° |
| `C10` | 4 | 6.2 | **14.8°** | 13.6° | 12.1° | +2.7° |
| `C10` | 5 | 9.6 | **21.5°** | 18.5° | 16.8° | +4.7° |
| `C15` | 2 | 0.5 | **3.6°** | 3.1° | 3.0° | +0.6° |
| `C15` | 3 | 2.3 | **6.2°** | 6.1° | 5.9° | +0.3° |
| `C15` | 4 | 5.0 | **10.2°** | 11.3° | 9.8° | +0.4° |
| `C15` | 5 | 8.3 | **14.9°** | 14.9° | 14.4° | +0.5° |
| `C20` | 2 | 1.3 | **4.3°** | 3.5° | 3.0° | +1.4° |
| `C20` | 3 | 4.8 | **8.5°** | 8.0° | 7.8° | +0.6° |
| `C20` | 4 | 9.7 | **14.1°** | 12.5° | 12.1° | +2.0° |
| `C20` | 5 | 15.0 | **20.2°** | 16.8° | 15.6° | +4.7° |

![Out-of-plane angle](out_of_plane_angle.png)

- **Positions 2 to 4:** the model is 1.3° too high on average, and 2.7° at most.
- **Position 5:** it is 4.7° too high for `C10` and `C20`, and 0.5° for `C15`.
- **Where the difference comes from.** The model describes a joint that moves. During the pull, it is right on average (RMS error 1.7°). At the end of the pull, the joint nearly stops while the force still rises: in position 5, the last degree takes 1.6 to 2.8 N, against 0.5 to 0.9 N per degree in the model. The last force therefore gives an angle that is too large.
- **The tests of the 1st direction are closer to the videos:** they are 0.8° higher on average, with an RMS difference of 1.0°. This is within the precision of the videos. The force and the out-of-plane angle are therefore linked in the same way in both kinds of tests. The largest errors come from the general model, which is up to 3.5° above the tests of the 1st direction.
- **The force must be read at the end of the pull, not later.** When the string is held for 15 s, its force falls by 23 to 29 %, but the joint does not move (0.1° at most in the videos). While the 2nd Dof is pulled, the force of the 1st direction changes too. During the largest pulls of `C20`, it falls from 13.7 to 10.8 N in position 5, but rises from 1.1 to 1.8 N in position 2. In these two phases, the force alone does not give the out-of-plane angle.

## 4. Out-of-plane angle in the videos

The camera is in front of the joint and the part bends towards it, so this angle cannot be read directly in the image. The tracking script gives an estimate (`tilt_estimate_deg`), but it cannot be used: it gives 19 to 26° at the end of the pull in all the positions from 2 to 5, and 4 to 15° for a joint at rest. The angle was therefore measured again with the outline of the moving part:

1. **Side videos.** The tests of the 1st direction of the same joint were filmed from the side. The outline of the part is followed in these videos, which gives the position of the part for each angle.
2. **Front videos.** For each angle, the outline that the camera should see is calculated with the shape of the part, its position and the perspective. The angle whose outline is the closest to the image is kept.

![Outlines found in the videos](out_of_plane_videos.png)

| Check | Result |
|---|---|
| Side videos: outline against the recorded angle | 0.4° of difference at most (mean of a pull) |
| Front videos: distance between the outline and the image | 0.5 pixel (median) |
| Front videos: the 13 pulls of a position | standard deviation of 0.1 to 0.5° |
| Other camera settings: focal length ± 8 %, scale ± 2 %, inclination of the part at rest ± 1° | the angle changes by up to 1.5° |
| Tests of the 1st direction, same force | the videos are 0.8° lower on average, 1.6° at most |
| Tests of the 1st direction, same step of the motor | the angle grows by 7 to 20 % less in the videos |

These angles are precise to about 1.5°, and they are probably a little too small. They show in which range the joint is, but they are not a reference for correcting a model.

## 5. Choices and their effect

| Choice | Error up to 10° in positions 1 / 2 / 3 / 4 / 5 | Power n in positions 1 / 2 / 3 / 4 / 5 |
|---|---|---|
| **Choices of this comparison** | **0.7 / 0.9 / 2.0 / 2.4 / 3.1°** | **1.47 / 1.39 / 1.17 / 1.12 / 0.99** |
| Angle counted from the position just before the 2nd pull | 0.7 / 1.0 / 2.2 / 2.6 / 3.3° | 1.47 / 1.36 / 1.15 / 1.10 / 0.98 |
| Angles of the files for the 29 pulls below | 0.7 / 0.9 / 2.0 / 2.4 / 3.1° | 1.47 / 1.39 / 1.17 / 1.12 / 0.99 |
| Delay of 0 s, with k 11 % lower | 1.4 / 1.1 / 1.3 / 1.7 / 2.4° | 1.70 / 1.58 / 1.31 / 1.25 / 1.12 |
| Delay of 0.4 s, with k 7 % higher | 0.7 / 1.2 / 2.4 / 2.8 / 3.5° | 1.36 / 1.29 / 1.11 / 1.05 / 0.94 |

- **The conclusion is the same each time:** the error at small angles is the largest in position 5, and the power falls by 0.4 to 0.6. How large the effect is depends on the delay, which is an estimate. (The changes of k for the other delays are those of the [2nd Dof document](../general_model_2Dof_2ndDof.md#9-limits), section 9.)
- **29 pulls.** For 29 of the 192 pulls, the time offset between the video and the force was not found (28 pulls) or was wrong (1 pull). In all of them, the 2nd Dof moves very little or not at all. Their angle was read again with the usual offset of the test. This is only done for this comparison: the files of the analysis are not modified.
- **`C20`** has the same correction of its zero as in the models (+1.17°).

## 6. Limits and future improvements

**Limits:**

- **The general model of the 2nd Dof is not valid for small angles when the 1st direction is pulled strongly.** For `C10` and `C20`, the change happens between 4 and 8° of out-of-plane angle, where no position was measured. `C15` still follows the model at 6° (position 3).
- **Three joints only,** all with `L15_R20` and with the same number of cells on both sides of the 2nd direction. The asymmetric joints, the `PLA` ones and other L and R cells were never measured with both directions pulled.
- **One order only.** The 1st direction was always pulled first.
- **The out-of-plane angle is only known just before the 2nd pull.** It was not measured while the 2nd Dof bends, so it could change during this movement.
- **The part does not come back completely between two pulls.** In position 5, it is still bent out of the plane by 1.2 to 1.6° at the start of the pulls, compared with the first pull. The angles do not include it, because they are counted from the position just before the pull, as in the models.
- **The reason for the new shape of the curve is not known.**

**Future improvements:**

- **One model for both directions.** A possible start is F = c · θ<sup>n</sup>, where n goes from 1.5 to 1.0 when the out-of-plane angle goes from 0 to about 15°. The three joints follow nearly the same trend, but they are not enough to find a reliable formula.
- **More tests with both directions pulled:** at least one asymmetric joint, one `PLA` joint and one joint with other L and R cells. Positions between 4 and 8° would show where the change begins, and pulling the 2nd direction first would show if the order matters.
- **A second camera on the side,** to measure the out-of-plane angle directly, also while the 2nd Dof bends.
- **The end of the pull in the model of the 1st Dof.** The force when the joint stops, and its decrease during the hold, could be described separately.

## 7. Files

Both scripts are in this folder. Run them from the root of the repository, for example with `python "analysis/mathematical_models/non linear comparison/non_linear_comparison.py"`. They do not update this file.

- **`non_linear_comparison.py`** compares the tests with the two general models (about 10 s). It makes the three figures of sections 2 and 3, `non_linear_comparison.csv` (question 1: one row per joint, side and position of the 1st Dof) and `out_of_plane_angle.csv` (question 2: one row per joint and position).
- **`out_of_plane_videos.py`** measures the out-of-plane angle in the videos (about 1 minute). It makes the figure of section 4 and `out_of_plane_videos.csv`, which the other script reads. It needs the videos of `joint_tests/`.

These checks were done once and are not in the scripts: the errors above and below 15°, the slopes and the errors in position 5, the sideways movement and the two checks of section 2, the behaviour during the pull and the hold in section 3, the checks of section 4 except the distance to the outline, the other choices of section 5, and the angle at rest in section 6.
