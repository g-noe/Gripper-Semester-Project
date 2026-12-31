"""
Study behind the general model of the 1st Dof of the 2Dof joints: how its formulas and its constants were chosen.

    python analysis/mathematical_models/general_model_2Dof_1stDof_study.py        (needs numpy, pandas, matplotlib, opencv)

The general model has four parts: the stiffness k1, the start angle, the angle of the knee and k2 / k1. Every line of the
tables replaces one part or more by another formula. The other parts stay those of the general model, and all the constants
are fitted again. Errors (RMS, deg):
    10 joints    on the joints used for the fit
    not used     on each joint, predicted from the other ones
To try another formula, add a line to TABLES.

The tables are only printed. Two figures are written in the folder 2Dof_1stDof_general_model: the scheme of a joint seen as
springs, and frames of the videos (in joint_tests) at the knee.
The results are described in general_model_2Dof_1stDof.md, sections 5 and 6, which this script does not change.
"""
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache

import cv2
import numpy as np
import pandas as pd

import general_model_2Dof_1stDof as gm         # same folder: the model, its fit and the measurements
from general_model_1Dof_study import draw_dimension, draw_spring
from general_model_2Dof_1stDof import fm, least_squares, plt, rms

VIDEOS = fm.ANALYSIS_DIR.parent / "joint_tests" / "2Dof_1stDof"
VIDEO_JOINTS = {"2Dof_L15_R20_C05_1stDof": 359, "2Dof_L15_R20_C15_1stDof": 359, "2Dof_L15_R20_C25_1stDof": 363,
                "2Dof_L15_R30_C15_1stDof": 404}         # with the column of the center of the joint in the videos
STRING_LEVER = 3.5                              # distance between the string and the center (cells), read on the videos
RANDOM_STARTS = 60                              # number of random first values, to check that the fit has only one solution
JOINTS_TO_PRINT = [(1.5, 3.0, 1.0, 1.0), (1.0, 2.0, 1.5, 1.5)]          # joints that would test the formula best (x, y, cl, cr)


# --------------------------- Joint seen as springs ---------------------------
@lru_cache(maxsize=None)
def spring_values(x, y, cl, cr):
    """Springs between the two rigid parts, without their constant E: force and moment per angle, r0, and the point around which
    the joint turns (cells)."""
    step = 0.01
    r, s = np.arange(-x + step / 2, y, step), np.arange(-cl + step / 2, cr, step)         # 1st and 2nd directions (cells)
    height = np.maximum(0.5, abs(r))[:, None] + np.maximum(0.5, abs(s))
    stiffness = np.sum(1 / height, axis=1) * step ** 2
    center = stiffness @ r / stiffness.sum()                     # r0: the compressed and the stretched springs balance each other
    moment = stiffness @ (r - center) ** 2
    force = moment / (STRING_LEVER - center)
    return force, moment, center, center - force / stiffness.sum()          # the string also presses the two parts together


def springs(*cells):
    """Force per angle: k1 without its constant."""
    return spring_values(*cells)[0]


# ----------------------------- Solutions to compare -----------------------------
# A formula gets the cells of the joint (x, y in the 1st direction, l, r in the 2nd one), then its constants. The start angle,
# the knee and the ratio also get k1. It is followed by the first values of its constants.
# "soft" = stiffness below the start angle / k1. In the general model, the start angle is reached without force.
GENERAL = {"k1": (lambda x, y, l, r, a: a * (x + y) ** 3 * (1 + l + r), [0.004]),
           "start": (lambda x, y, l, r, k1, start: start, [3]),
           "knee": (lambda x, y, l, r, k1, knee: knee, [25]),
           "ratio": (lambda x, y, l, r, k1, m: m, [3.5]),
           "soft": (lambda x, y, l, r, k1: 0, [])}

NO_START = {"start": (lambda x, y, l, r, k1: 0, [])}
KNEE_1DOF = {"knee": (lambda x, y, l, r, k1, b: b * y / (y + 0.5 * x), [34])}
K1_NO_C = {"k1": (lambda x, y, l, r, a: a * (x + y) ** 3, [0.015])}

GROUPS = {"cl+cr <= 2": lambda l, r: l + r <= 2, "cl+cr < 3": lambda l, r: l + r < 3,
          "cl+cr >= 4": lambda l, r: l + r >= 4, "asymmetric": lambda l, r: l != r}


def own_constant(part, belongs):
    """General model where a group of joints has its own constant in one part."""
    formula, first = GENERAL[part]

    def with_group(x, y, l, r, *values):
        *before, others, group = values
        return formula(x, y, l, r, *before, group if belongs(l, r) else others)
    return {part: (with_group, first * 2)}


TABLES = {
    "From the 1Dof model to this one": {
        "1Dof formulas": {"k1": (lambda x, y, l, r, a: a * ((x + y) ** 2 - 0.5), [0.035]), **NO_START, **KNEE_1DOF},
        "+ C cells": {"k1": (lambda x, y, l, r, a: a * ((x + y) ** 2 - 0.5) * (1 + l + r), [0.01]), **NO_START, **KNEE_1DOF},
        "+ start angle": {"k1": (lambda x, y, l, r, a: a * ((x + y) ** 2 - 0.5) * (1 + l + r), [0.015]), **KNEE_1DOF},
        "+ (x+y)^3 instead of (x+y)^2 - 0.5": KNEE_1DOF,
        "+ constant knee                    general model": {}},

    "Effect of the C cells": {
        "k1 = a (x+y)^3 (1 + cl + cr)       general model": {},
        "no effect:  k1 = a (x+y)^3": K1_NO_C,
        "on the knee only:   knee = b + d (cl+cr)": {**K1_NO_C, "knee": (lambda x, y, l, r, k1, b, d: b + d * (l + r), [20, 1])},
        "on the start only:  start = s + d (cl+cr)": {**K1_NO_C, "start": (lambda x, y, l, r, k1, s, d: s + d * (l + r), [6, -1])},
        "offset on k1:  a (x+y)^3 + d (cl+cr)": {"k1": (lambda x, y, l, r, a, d: a * (x + y) ** 3 + d * (l + r), [0.008, 0.12])},
        "offset on k1:  a (x+y)^n + d (cl+cr)": {
            "k1": (lambda x, y, l, r, a, n, d: a * ((x + y) / 3.5) ** n + d * (l + r), [0.3, 4, 0.12])},
        "a (x+y)^3 (cl + cr)": {"k1": (lambda x, y, l, r, a: a * (x + y) ** 3 * (l + r), [0.005])},
        "a (x+y)^3 (1 + d (cl+cr))": {"k1": (lambda x, y, l, r, a, d: a * (x + y) ** 3 * (1 + d * (l + r)), [0.005, 0.8])},
        "a (x+y)^3 (cl + cr)^p": {"k1": (lambda x, y, l, r, a, p: a * (x + y) ** 3 * (l + r) ** p, [0.008, 0.6])},
        "a (x+y)^3 (1 + d cl + e cr)": {
            "k1": (lambda x, y, l, r, a, d, e: a * (x + y) ** 3 * (1 + d * l + e * r), [0.005, 1, 0.6])},
        "a (x+y)^3 (1 + d sqrt(cl cr))": {"k1": (lambda x, y, l, r, a, d: a * (x + y) ** 3 * (1 + d * (l * r) ** 0.5), [0.005, 1.7])},
        "a (x+y)^3 (1 + d cl cr)": {"k1": (lambda x, y, l, r, a, d: a * (x + y) ** 3 * (1 + d * l * r), [0.009, 0.3])},
        "a (x+y)^3 (1 + d min(cl, cr))": {"k1": (lambda x, y, l, r, a, d: a * (x + y) ** 3 * (1 + d * min(l, r)), [0.005, 1.3])},
        "a (x+y)^3 (1 + d max(cl, cr))": {"k1": (lambda x, y, l, r, a, d: a * (x + y) ** 3 * (1 + d * max(l, r)), [0.006, 0.9])},
        "a springs(x, y, cl, cr)": {"k1": (lambda x, y, l, r, a: a * springs(x, y, l, r), [0.45])}},

    "Effect of the L and R cells: k1 / (1 + cl + cr)": {
        "a (x+y)^3                          general model": {},
        "a [(x+y)^2 - 0.5]                  1Dof model": {
            "k1": (lambda x, y, l, r, a: a * ((x + y) ** 2 - 0.5) * (1 + l + r), [0.015])},
        "a": {"k1": (lambda x, y, l, r, a: a * (1 + l + r), [0.18])},
        "a (x+y)": {"k1": (lambda x, y, l, r, a: a * (x + y) * (1 + l + r), [0.05])},
        "a (x+y)^2": {"k1": (lambda x, y, l, r, a: a * (x + y) ** 2 * (1 + l + r), [0.015])},
        "a (x+y)^n": {"k1": (lambda x, y, l, r, a, n: a * ((x + y) / 3.5) ** n * (1 + l + r), [0.17, 3])},
        "a x y": {"k1": (lambda x, y, l, r, a: a * x * y * (1 + l + r), [0.06])},
        "a (x^3 + y^3)": {"k1": (lambda x, y, l, r, a: a * (x ** 3 + y ** 3) * (1 + l + r), [0.014])},
        "a y^2": {"k1": (lambda x, y, l, r, a: a * y ** 2 * (1 + l + r), [0.04])}},

    "Start of the curve": {
        "start angle                        general model": {},
        "no start angle": NO_START,
        "start angle = d / k1": {"start": (lambda x, y, l, r, k1, d: d / k1, [2])},
        "start angle = s + d (cl+cr)": {"start": (lambda x, y, l, r, k1, s, d: s + d * (l + r), [2.5, 0.1])},
        "soft zone up to the start angle": {"start": (lambda x, y, l, r, k1, start: start, [5.5]),
                                            "soft": (lambda x, y, l, r, k1, soft: soft, [0.3])}},

    "Angle of the knee": {
        "b                                  general model": {},
        "b y / (y + 0.5 x)                  1Dof model": KNEE_1DOF,
        "b (y + 0.5) / y                    springs": {"knee": (lambda x, y, l, r, k1, b: b * (y + 0.5) / y, [20])},
        "b + d y": {"knee": (lambda x, y, l, r, k1, b, d: b + d * y, [17, 3.5])},
        "b + d (cl+cr)": {"knee": (lambda x, y, l, r, k1, b, d: b + d * (l + r), [22, 1])}},

    "k2 / k1": {                                # R30 was measured up to its knee only: the effect of y cannot be studied
        "m                                  general model": {},
        "d + e (cl+cr)": {"ratio": (lambda x, y, l, r, k1, d, e: d + e * (l + r), [5, -0.5])},
        "1 + d / (cl+cr)": {"ratio": (lambda x, y, l, r, k1, d: 1 + d / (l + r), [6.5])},
        "d / k1                             same k2 for all": {"ratio": (lambda x, y, l, r, k1, d: d / k1, [2.2])}},

    "Groups on the C cells, with their own constant": {
        "no groups                          general model": {},
        **{f"{group}, own {part}": own_constant(part, belongs) for group, belongs in GROUPS.items()
           for part in ("k1", "start", "knee", "ratio")}}}


# -------------------------------- Comparison --------------------------------
load_joints = lru_cache(maxsize=None)(gm.load_joints)       # once per process


def model_error(joint, parts, constants):
    """Predicted angle - measured angle (deg). constants = those of each part, in the order of GENERAL."""
    values, first = {}, 0
    for part, (formula, start) in parts.items():
        known = (values["k1"],) if values else ()
        values[part] = formula(*joint["cells"], *known, *constants[first:first + len(start)])
        first += len(start)
        if part == "k1":
            values[part] = max(values[part], 1e-3)                                  # possible values only
    k1, start, soft = values["k1"], np.clip(values["start"], 0, 15), max(values["soft"], 0)
    knee, ratio = np.clip(values["knee"], start + 0.1, 60), max(values["ratio"], 0.1)
    force = joint["force"] - soft * k1 * start                                      # force above the start angle
    angle = gm.angle_from_force(force, start, k1, knee, ratio * k1)
    return np.where(force < 0, joint["force"] / max(soft * k1, 1e-9), angle) - joint["angle"]


def fit(parts, joints, starts):
    """Same fit as the general model: smallest error of angle, same weight for every joint. The best of several starts is kept."""
    def residuals(constants):
        return np.concatenate([model_error(j, parts, constants) / np.sqrt(len(j["angle"])) for j in joints])
    return min((least_squares(residuals, start) for start in starts), key=lambda constants: np.sum(residuals(constants) ** 2))


def around(constants, factors):
    return [np.array(constants) * factor for factor in factors]


def compare(task):
    """Line of one solution in its table."""
    title, name = task
    joints, parts = load_joints(), {**GENERAL, **TABLES[title][name]}
    first = np.concatenate([start for _, start in parts.values()])
    constants = fit(parts, joints, around(first, (0.8, 0.9, 1, 1.1, 1.2)))
    constants = fit(parts, joints, around(constants, (0.97, 1, 1.03)))
    errors = [model_error(j, parts, constants) for j in joints]
    not_used = [rms(model_error(joint, parts, fit(parts, [j for j in joints if j is not joint], around(constants, (0.95, 1, 1.05)))))
                for joint in joints]
    largest = max(np.abs(e).max() for e in errors)
    return (f"  {name:<50}{rms([rms(e) for e in errors]):8.2f}{rms(not_used):10.2f}{largest:12.1f}"
            f"     {' '.join(f'{c:.4g}' for c in constants)}")


def check_shape(joints, constants):
    """What the formulas could reach at best with this shape of curve: constants chosen for each joint, then only k1."""
    _, start, knee, m = constants
    parts = {**GENERAL, "k1": (lambda x, y, l, r, k1: k1, [1])}
    k1 = [gm.best_k1(j, constants) for j in joints]
    own = [rms(model_error(j, parts, fit(parts, [j], around([value, start, knee, m], (0.8, 0.9, 1, 1.1, 1.2)))))
           for j, value in zip(joints, k1)]
    print(f"Four constants chosen for each joint, error of all the joints: {rms(own):.2f} deg")

    number = {j["cells"]: i for i, j in enumerate(joints)}
    parts = {**GENERAL, "k1": (lambda x, y, l, r, *values: values[number[x, y, l, r]], k1)}
    found = fit(parts, joints, around([*k1, start, knee, m], (0.95, 1, 1.05)))
    errors = [rms(model_error(j, parts, found)) for j in joints]
    print(f"One k1 per joint, same start angle, knee and m: {rms(errors):.2f} deg, start, knee, m = {found[-3:].round(2)}")


def check_springs(joints, constants):
    """k1 of the springs, of the formula, and the k1 that suits each joint best (N/deg)."""
    best = np.array([gm.best_k1(j, constants) for j in joints])
    of_springs = np.array([springs(*j["cells"]) for j in joints])
    constant = np.exp(np.mean(np.log(best / of_springs)))                                 # the one that suits the joints best
    print("\nk1 (N/deg)                 springs   formula  best for the joint     r0 and point around which the springs turn (cells)")
    for joint, *values in zip(joints, constant * of_springs, [gm.shape(j["cells"], constants)[1] for j in joints], best):
        print(f"  {gm.name_of(*joint['cells']):<22}" + "".join(f"{value:10.3f}" for value in values)
              + "         " + "".join(f"{value:+8.2f}" for value in spring_values(*joint["cells"])[2:]))
    for cells in JOINTS_TO_PRINT:
        print(f"  {gm.name_of(*cells):<22}{constant * springs(*cells):10.3f}{gm.shape(cells, constants)[1]:10.3f}")

    print("Springs, power of x + y with C15     k1    moment alone")
    for cells, first, last in (("right cells, R20 to R30", (1.5, 2), (1.5, 3)), ("left cells, L10 to L20", (1, 2), (2, 2)),
                               ("both sides, L15_R15 to L20_R20", (1.5, 1.5), (2, 2))):
        growth = np.divide(spring_values(*last, 1.5, 1.5), spring_values(*first, 1.5, 1.5))[:2]
        print(f"  {cells:<32}" + "".join(f"{power:8.2f}" for power in np.log(growth) / np.log(sum(last) / sum(first))))
    centers = np.array([0.5, 1, 1.5, 2, 2.5])
    k1 = np.array([[springs(1.5, y, c, c) for c in centers] for y in (2, 2.5, 3)])
    slope, first = np.polyfit(2 * centers[1:], k1[0, 1:], 1)
    effects = k1 / k1[:, 2:3] / (k1[0] / k1[0, 2])                                        # 1 if both effects multiply exactly
    print(f"Springs, C cells: k1 grows like 1 + {slope / first:.2f} (cl + cr) from C10 to C25. "
          f"From C05 to C25, their effect is the same with R20, R25 and R30 within {100 * np.abs(effects - 1).max():.1f} %")


def check_constants(joints):
    """Do the constants depend on one joint, or on the first values given to the fit?"""
    without = np.array([gm.fit_general([j for j in joints if j is not joint]) for joint in joints])
    print("\nConstants a, start, knee, m:", gm.fit_general(joints).round(5))
    print("  fitted without one joint, smallest:", without.min(axis=0).round(5), " largest:", without.max(axis=0).round(5))

    random = np.random.default_rng(0)
    errors = []
    for start in random.uniform([0.002, 1, 15, 1.5], [0.008, 6, 30, 7], (RANDOM_STARTS, 4)):
        found = fit(GENERAL, joints, [start])
        errors.append(rms([rms(model_error(j, GENERAL, found)) for j in joints]))
    print(f"  {np.sum(np.array(errors) < min(errors) + 0.005)} of {RANDOM_STARTS} random starts reach the same error, "
          f"{min(errors):.2f} deg. The others stop at {sorted({round(float(e), 1) for e in errors if e > min(errors) + 0.005})}")


# ---------------------------------- Figures ----------------------------------
def draw_principle(x=1.5, y=2.0, cl=1.0, cr=2.0, angle_deg=22):
    """Scheme of a joint seen as springs between its two rigid parts: front view, side view, and front view when it is bent."""
    fig, axes = plt.subplots(1, 3, figsize=(17, 5.8), layout="constrained")
    angle = np.radians(angle_deg)
    rotation = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    front = (np.array([(-x, 0.5), (3.75, 0.5), (3.75, 2.9), (-x, 2.9)]),                              # fixed, moving part
             np.array([(-x, -3.75), (-x, -x), (-0.5, -0.5), (0.5, -0.5), (3.75, -3.75)]))
    side = (np.array([(-2.9, 2.9), (-0.5, 0.5), (0.5, 0.5), (2.9, 2.9)]),
            np.array([(-2.9, -0.5), (2.9, -0.5), (2.9, -3.75), (-2.9, -3.75)]))

    for ax, (fixed, moving), cells, turn in zip(axes, (front, side, front), ((-x, y), (-cl, cr), (-x, y)), (np.eye(2), np.eye(2), rotation)):
        for part in (fixed, moving @ turn.T):
            ax.fill(*part.T, facecolor="0.85", edgecolor="0.4", lw=1.2, zorder=2)
        for u in np.arange(cells[0], cells[1] + 0.1, 0.5):
            wedge = max(abs(u), 0.5)
            top, bottom = (0.5, -wedge) if ax is not axes[1] else (wedge, -0.5)
            color = "0.45" if ax is not axes[2] or u == 0 else "tab:blue" if u < 0 else "tab:red"
            draw_spring(ax, np.array([u, top]), turn @ [u, bottom], color)
        if ax is not axes[1]:
            string = np.array([(3.5, 0.5), turn @ [3.5, -3.5]])
            ax.plot(*string.T, color="tab:green", lw=2, zorder=4)
        ax.set_aspect("equal")
        ax.set_ylim(-4.1, 3.1)
        ax.axis("off")
    for ax, title in zip(axes, ("front view, at rest", "side view, at rest", "front view, when the string pulls")):
        ax.set_title(f"{gm.name_of(x, y, cl, cr)}, {title}", fontsize=12)

    ax = axes[0]
    ax.set_xlim(-2.5, 5.2)
    ax.plot([0, 0], [-2.6, 2.4], ":", color="0.3", lw=1.2, zorder=4)
    draw_dimension(ax, (-x, -2.4), (0, -2.4), "x", (-x / 2, -2.15))
    draw_dimension(ax, (0, -2.4), (y, -2.4), "y", (y / 2 - 0.2, -2.15))
    draw_dimension(ax, (0, 2.2), (3.5, 2.2), "D", (1.75, 2.42))
    draw_dimension(ax, (-0.25, -0.5), (-0.25, 0.5), "1 cell", (-0.62, 0.75))
    draw_dimension(ax, (y + 0.3, -y), (y + 0.3, 0.5), "y + 0.5", (y + 0.85, -0.6))
    ax.text(1.75, 1.35, "fixed part", fontsize=12, ha="center")
    ax.text(0.9, -3.2, "moving part", fontsize=12, ha="center")
    ax.text(3.62, -1.6, "string", fontsize=12, va="center")

    ax = axes[1]
    ax.set_xlim(-3.7, 4.0)
    ax.plot([0, 0], [-2.6, 2.4], ":", color="0.3", lw=1.2, zorder=4)
    draw_dimension(ax, (-cl, -1.9), (0, -1.9), "cL", (-cl / 2, -1.65))
    draw_dimension(ax, (0, -1.9), (cr, -1.9), "cR", (cr / 2, -1.65))
    draw_dimension(ax, (cr + 0.3, -0.5), (cr + 0.3, cr), "cR + 0.5", (cr + 0.95, 0.75))
    ax.text(0.75, 2.45, "fixed part", fontsize=12, ha="center")
    ax.text(0, -3.2, "moving part", fontsize=12, ha="center")

    ax = axes[2]                                                    # still with the string of the bent joint
    ax.set_xlim(-2.5, 5.2)
    middle = np.array([(0, 0), (0, -3.0)])
    for line in (middle, middle @ rotation.T):
        ax.plot(*line.T, ":", color="0.3", lw=1.2, zorder=4)
    turned = np.linspace(0, angle, 30)
    ax.plot(2.4 * np.sin(turned), -2.4 * np.cos(turned), color="black", lw=1.2, zorder=4)
    ax.text(2.65 * np.sin(angle / 2), -2.65 * np.cos(angle / 2), "θ", fontsize=13, ha="center", va="center")
    ax.annotate("", string[1] + 0.45 * (string[0] - string[1]), string[1], zorder=5,
                arrowprops={"arrowstyle": "-|>", "color": "tab:green", "lw": 4, "mutation_scale": 22, "shrinkA": 0, "shrinkB": 0})
    ax.text(*(string.mean(axis=0) + [0.2, 0]), "F", fontsize=13, va="center")
    ax.text(-0.8, 0.8, "stretched", fontsize=12, ha="center", va="center")
    ax.text(1.3, 0.8, "compressed", fontsize=12, ha="center", va="center")
    fig.savefig(gm.FIGURES / "principle_general_model.png", dpi=fm.FIGURE_DPI)
    plt.close(fig)


def draw_knee_videos(joints):
    """Frames of the videos at rest, half-way to the knee and at the knee of the model fitted on the joint (start of its last zone)."""
    fig, axes = plt.subplots(3, len(VIDEO_JOINTS), figsize=(3.2 * len(VIDEO_JOINTS), 10), layout="constrained")
    for column, (name, center) in zip(axes.T, VIDEO_JOINTS.items()):
        joint = next(j for j in joints if j["joint"] == name)
        table = pd.read_csv(VIDEOS / name / "joint_angles.csv").query("tracking_ok")
        position = table.loc[table["angle_deg"].idxmax(), "position_number"]
        outbound = table[table["position_number"] == position].loc[:table["angle_deg"].idxmax()]
        knee = joint["fitted_deg"][-2]
        for ax, angle, moment in zip(column, (0, knee / 2, knee), ("rest", "half-way", "knee")):
            row = outbound.loc[(outbound["angle_deg"] - angle).abs().idxmin()]
            video = cv2.VideoCapture(str(VIDEOS / name / f"video_{position}.mp4"))
            for _ in range(int(row["frame_index"]) + 1):
                video.grab()
            image = video.retrieve()[1][235:345, center - 80:center + 40][::-1, ::-1, ::-1]     # turned by 180 deg (right cells on the right), RGB
            ax.imshow(np.sqrt(image / 255), interpolation="bicubic")                            # square root: brighter dark parts
            ax.set_title(f"{gm.name_of(*joint['cells'])}, {moment}, {row['angle_deg']:.0f} deg", fontsize=11)
            ax.axis("off")
    fig.savefig(gm.FIGURES / "knee_videos_general_model.png", dpi=fm.FIGURE_DPI)
    plt.close(fig)


# ----------------------------------- Main -----------------------------------
def main():
    joints = load_joints()
    constants = gm.fit_general(joints)
    with ProcessPoolExecutor(max_workers=4) as pool:
        lines = {title: pool.map(compare, [(title, name) for name in table]) for title, table in TABLES.items()}
        check_shape(joints, constants)
        for title in TABLES:
            print(f"\n{title:<52}10 joints  not used  largest error  constants", *lines[title], sep="\n", flush=True)
    check_springs(joints, constants)
    check_constants(joints)
    draw_principle()
    draw_knee_videos(joints)


if __name__ == "__main__":
    main()
