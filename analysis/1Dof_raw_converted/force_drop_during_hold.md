# Force drop during the hold, 1 Dof joints

In each test, the motor pulls the tendon, stops for 15 s (the hold), then comes back. During the hold the joint does not move, but the force in the tendon falls. This document gives this drop in % for the 12 joints (224 pulls) and looks at what it depends on.

## 1. Results in short

- **The drop is not always the same.** It is 23 % on average, and between 19 and 29 % for 9 pulls out of 10.
- **The main effect is how the joint is pulled.** The drop is about 30 % after the shortest pulls (1 s) and 21 to 23 % after the long ones. The same joint, pulled to the same angle with the same force, loses 26 % after a fast pull and 18 % after a slow one.
- **The force itself has no clear effect.** Pulls with about 20 times more force lose about the same share.
- **The joint geometry has a small effect.** Joints with more cells lose a little less: 24 % for `L05_R05` and 21 % for `L15_R20`.
- **Most of the drop probably comes from two things: the joint itself and the string that pulls it.** Both relax while they are held under load. The share of each is not known.

In practice, after 15 s, the force left is about **77 % of the largest force** (71 to 81 % for 9 pulls out of 10).

![Force drop](force_drop_during_hold.png)

## 2. How the drop is calculated

$$
\text{drop} = 100 \cdot \frac{F_{start} - F_{end}}{F_{start}}
$$

- **F_start** is the largest force of the pull, reached when the motor stops or just before (up to 0.9 s). **F_end** is the last force measured before the motor starts the return. These are the two forces written on the plots of this folder. For example, `L10_R15` in position 13 goes from 17.1 N to 13.2 N, a drop of 22.8 %.
- The forces come from `force_test.csv` in `analysis/1Dof_raw/`, converted to the force in the tendon as in the plots. The conversion is the same factor for all the forces, so it does not change the drop in %.
- The angle stays constant during the hold: it changes by less than 0.1° in 95 % of the pulls.
- **One pull is not used:** `L15_R20` in position 1. The joint bends by only 0.5° and its force rises again during the hold.
- **Other start point:** with the first force measured after the motor has stopped, the average is 21.4 % instead of 23.4 %. The conclusions are the same.

The script `force_drop_during_hold.py` in this folder calculates all the numbers of this document and draws the figure.

The force falls fast at first, then slowly: on average 10 of the 23 points are lost in the first second, and only 2 in the last 5 s.

## 3. What the drop depends on

### Size and duration of the pull

The motor speed is always the same, so a larger pull also takes longer.

| Position | Duration of the pull | Largest force | Force built in the last second | Average drop |
|---|---|---|---|---|
| 1 | 1.1 s | 0.08 to 1.2 N | 99 % | **30.1 %** |
| 2 and 3 | 1.8 to 2.7 s | 0.19 to 6.1 N | 64 % | **26.8 %** |
| 4 to 6 | 3.1 to 4.7 s | 0.40 to 13.4 N | 31 % | **23.2 %** |
| 7 to 10 | 5.3 to 7.5 s | 0.69 to 21.0 N | 21 % | **21.4 %** |
| 11 to 19 | 8.0 to 13.3 s | 1.2 to 51.1 N | 19 % | **22.8 %** |

To separate the duration from the angle and the force, five tests of the joint `L10_R20` at different motor speeds were used (`joint_tests/General_tests/`, one pull each):

| Motor speed setting | Duration of the pull | Angle | Largest force | Drop |
|---|---|---|---|---|
| 5 | 18.6 s | 39° | 23.0 N | **17.8 %** |
| 10 | 9.5 s | 41° | 24.9 N | **23.6 %** |
| 15 | 6.4 s | 40° | 24.7 N | **24.1 %** |
| 20 | 5.1 s | 39° | 24.5 N | **24.3 %** |
| 25 | 4.2 s | 40° | 24.9 N | **26.3 %** |

The angle and the force are almost the same, but the drop changes by 8.5 points. So the duration of the pull matters on its own. The effect also has the same size as in the 12 joints from position 1 to 10: the drop decreases by about 12 points when the pull takes 10 times longer.

### Force

- **Same position, different forces:** in position 5, the largest force goes from 0.48 to 10.9 N depending on the joint, but the drop only goes from 21 to 24 %.
- **Same force, different positions:** the 10 pulls with 1 to 1.5 N lose 28 to 31 % when they last less than 2 s, and 21 to 23 % when they last 7 to 9 s.

### Joint geometry

Average of positions 2 to 18, which are available for all the joints:

| | 0.5 cells on the right | 1.0 cell | 1.5 cells | 2.0 cells |
|---|---|---|---|---|
| **0.5 cells on the left** | 24.2 % | 24.6 % | 23.6 % | 22.8 % |
| **1.0 cells on the left** | 24.7 % | 22.4 % | 21.9 % | 23.0 % |
| **1.5 cells on the left** | 22.9 % | 23.0 % | 21.9 % | 20.8 % |

The drop decreases by about 1.4 points for each cell added, on the left or on the right. This is small compared with the effect of the pull, and it is mostly visible in the large pulls. Part of it comes from the shape of the pull (see section 4); without this part, about 1.1 points per cell remain. Joints with more cells also need more force, so these tests cannot tell if the cells or the force cause this small difference.

## 4. Probable explanation

This behavior is called stress relaxation: a stretched or bent plastic needs less and less force to keep the same shape. The part of the force that was just built falls the fastest.

- **Short pull:** in position 1, all the force is about 1 s old or less when the hold starts, so the drop is large.
- **Long pull:** most of the force was built earlier and has already started to fall during the pull, so less is left to lose.
- **Positions 11 to 19:** the drop does not decrease any more, because the force rises faster again at the end of the large pulls. The share of the force built in the last second stays at about 20 %.

The drop follows this share better than the duration of the pull: the correlation is 0.72 with the share and −0.51 with the duration (on a log scale). This is also true when the drop is counted from 1 s after the stop, so without the largest force (0.82 and −0.69).

**What relaxes: most probably the joint and the string.** During the hold, the joint stays bent and the string stays stretched, so both can relax. Two observations support this:

- **The joint:** its angle stays constant while the force falls. If only the string relaxed, the joint would come back a little when the force falls. So the joint itself needs less force to stay at the same angle.
- **The string:** with a rigid part instead of a joint (`Rigid_part_test`, one pull to 23.6 N), the force still fell by 26 % in 10 s. There is no flexible joint in this test, so most of this drop should come from the string. The joints lose about the same when the force is built as fast (27 % in positions 2 and 3).

The string is present in all the tests, whatever the joint. This could explain why the geometry has so little effect.

## 5. Limits

- **Pulls always in the same order**, from the smallest to the largest. The angle, the duration and the number of earlier pulls increase together. Only the duration was tested alone, on one joint.
- **Scatter of 1.5 to 3 points between similar pulls.** The force is measured only 4.5 times per second and falls fast at first, so the real maximum can be missed. In the large pulls, the force also rises in small jumps.
- **Only one test with a rigid part**, with a hold of 10 s instead of 15 s. More of these tests, with different forces and durations, would help to separate the share of the string from the share of the joint. The other parts of the test bench were not tested alone: their effect is assumed to be small.
- **Only valid for a hold of 15 s.** The force is still falling slowly at the end, so a longer hold would give a larger drop.

## 6. Drop of each pull (%)

| Position | L05 R05 | L05 R10 | L05 R15 | L05 R20 | L10 R05 | L10 R10 | L10 R15 | L10 R20 | L15 R05 | L15 R10 | L15 R15 | L15 R20 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 28.3 | 30.5 | 30.0 | 27.6 | 37.6 | 32.5 | 29.0 | 30.2 | 29.6 | 27.2 | 28.9 | 8.2* |
| 2 | 26.3 | 27.7 | 27.9 | 26.0 | 31.8 | 31.3 | 25.4 | 29.5 | 27.9 | 26.2 | 26.0 | 26.6 |
| 3 | 24.4 | 26.9 | 27.0 | 24.9 | 28.2 | 27.0 | 24.2 | 28.4 | 25.8 | 25.1 | 24.6 | 24.9 |
| 4 | 24.0 | 25.4 | 26.5 | 29.5 | 25.1 | 24.6 | 22.1 | 26.2 | 22.9 | 24.2 | 22.9 | 22.8 |
| 5 | 23.6 | 22.8 | 23.6 | 22.0 | 24.0 | 22.8 | 21.0 | 24.4 | 23.1 | 23.7 | 21.4 | 21.3 |
| 6 | 23.5 | 22.8 | 22.3 | 21.4 | 23.4 | 20.8 | 21.6 | 22.7 | 22.4 | 21.9 | 20.9 | 20.1 |
| 7 | 22.0 | 20.8 | 23.2 | 20.2 | 20.9 | 21.1 | 19.8 | 22.2 | 23.0 | 21.2 | 20.9 | 20.3 |
| 8 | 20.9 | 23.3 | 24.1 | 21.2 | 23.7 | 20.9 | 20.0 | 22.4 | 23.9 | 22.1 | 19.5 | 20.5 |
| 9 | 19.7 | 22.4 | 21.2 | 24.0 | 23.1 | 19.7 | 19.2 | 20.1 | 22.3 | 21.1 | 21.7 | 21.5 |
| 10 | 22.6 | 21.4 | 20.7 | 18.4 | 24.2 | 20.0 | 21.0 | 22.5 | 22.2 | 20.9 | 20.2 | 18.1 |
| 11 | 20.7 | 27.7 | 23.1 | 22.6 | 22.5 | 19.3 | 24.0 | 23.9 | 23.9 | 19.9 | 18.5 | 20.2 |
| 12 | 21.8 | 27.9 | 20.4 | 27.2 | 24.5 | 20.4 | 18.8 | 21.8 | 21.9 | 21.3 | 25.3 | 23.4 |
| 13 | 29.3 | 22.1 | 20.7 | 19.5 | 26.6 | 21.5 | 22.8 | 18.5 | 20.8 | 25.4 | 23.8 | 19.4 |
| 14 | 23.5 | 28.9 | 25.9 | 18.4 | 23.0 | 19.2 | 24.8 | 19.4 | 22.9 | 26.1 | 18.7 | 17.4 |
| 15 | 28.9 | 27.2 | 24.2 | 26.6 | 21.9 | 22.8 | 20.8 | 23.0 | 20.7 | 20.8 | 18.7 | 18.2 |
| 16 | 28.5 | 21.1 | 20.0 | 18.5 | 23.0 | 23.6 | 21.0 | 25.2 | 21.7 | 21.3 | 21.7 | 19.6 |
| 17 | 23.0 | 24.3 | 26.0 | 19.2 | 26.2 | 23.9 | 22.4 | 19.2 | 20.2 | 26.6 | 24.6 | 19.5 |
| 18 | 28.4 | 26.2 | 25.1 | 27.6 | 27.9 | 22.4 | 22.7 | 21.1 | 23.8 | 23.3 | 22.1 | 19.8 |
| 19 | 23.2 | 25.7 | 21.9 | – | 25.2 | 22.3 | 23.0 | – | 28.3 | 21.0 | – | – |

\* Not used, see section 2. A dash means that the position was not tested.
