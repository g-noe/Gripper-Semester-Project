"""
Study behind the general model of the 2nd Dof of the 2Dof joints: how its formulas and its constants were chosen.

    python analysis/mathematical_models/general_model_2Dof_2ndDof_study.py        (needs numpy, pandas, matplotlib, opencv)

The general model has three parts: the stiffness k, the angle of the knee and the stiffness k2 above it. Every line of the tables
replaces one of them by another formula, or the whole curve by another one. The other parts stay those of the general model, and
all the constants are fitted again. Errors (RMS, deg):
    13 joints    on the joints used for the fit
    not used     on each joint, predicted from the 12 others: all the joints, then the symmetric ones, the asymmetric ones and the
                 PLA joints
To try another formula, add a line to TABLES.

The tables are only printed. Two figures are written in the folder 2Dof_2ndDof_general_model: the scheme of a joint seen as
springs, and the point around which the joints turn, measured on the videos (in joint_tests).
The results are described in general_model_2Dof_2ndDof.md, sections 4, 6 and 7, which this script does not change.
"""
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import json
import sys

import cv2
import numpy as np
import pandas as pd

import general_model_2Dof_2ndDof as gm         # same folder: the model, its fit and the measurements
from general_model_1Dof_study import draw_dimension, draw_spring
from general_model_2Dof_2ndDof import Line2D, fm, least_squares, plt, rms

ROOT = fm.ANALYSIS_DIR.parent
sys.path.insert(0, str(ROOT))
from video_angle_sync2 import JointTracker, read_reference_image         # tracking of the moving part, as for the angles

VIDEOS = ROOT / "joint_tests" / "2Dof_2ndDof"
CENTER_PX = {"L15_R20_C05": 329.0, "L15_R20_C10": 349.5, "L15_R20_C15": 350.6, "L15_R20_C20": 346.8, "L15_R20_C25": 329.3,
             "L15_R20_CL10_CR15": 333.0, "L15_R20_CL10_CR20": 331.9, "L15_R20_CL10_CR25": 332.7, "L15_R25_C15": 330.8,
             "L15_R30_C15": 329.9, "PLA_CL15_CR45": 302.1, "PLA_CL20_CR40": 306.6, "PLA_CL25_CR35": 321.9}
CELL_PX = 21.0                                  # column of the center of each joint in the videos, and size of a cell (pixels)
VIDEO_JOINTS = ["L15_R20_C15", "L15_R20_CL10_CR25", "PLA_CL15_CR45"]     # joints drawn in the figure
RANDOM_STARTS = 60                              # number of random first values, to check that the fit has only one solution
JOINTS_TO_PRINT = [(1.0, 2.0, 1.5, 1.5, 3.0, 3.0), (1.5, 3.0, 1.0, 1.0, 3.0, 3.0), (1.5, 2.0, 2.0, 2.0, 2.0, 4.0)]
                                                # joints that would test the formula best (x, y, cl, cr, dl, dr)


# --------------------------- Joint seen as springs ---------------------------
@lru_cache(maxsize=None)
def spring_values(x, y, p, q):
    """Springs between the two rigid parts, without their constants. p, q = cells on the side of the string that pulls and on the
    other side. Moment per angle of the compression, of the shear, and s0: point where the springs are not compressed nor
    stretched (cells, towards the string)."""
    step = 0.02
    r, s = np.arange(-x + step / 2, y, step), np.arange(-q + step / 2, p, step)            # 1st and 2nd directions (cells)
    top, bottom = np.maximum(0.5, abs(r)), np.maximum(0.5, abs(s))                         # height above and below the center
    stiffness = step ** 2 / (top[:, None] + bottom)
    total = stiffness.sum()
    s0, z0 = stiffness.sum(axis=0) @ s / total, stiffness.sum(axis=1) @ top / total
    return stiffness.sum(axis=0) @ (s - s0) ** 2, stiffness.sum(axis=1) @ (top - z0) ** 2, s0


def springs(x, y, p, q, d, shear):
    """k without its constant. shear = stiffness in shear / stiffness in compression."""
    compression, sheared, s0 = np.array([spring_values(*cells) for cells in zip(x, y, p, q)]).T
    return (compression + shear * sheared) / (d - s0)


# ----------------------------- Solutions to compare -----------------------------
# A formula gets the geometry of each side (x, y in the 1st direction, p and q in the 2nd one, d), then its constants. p is the
# number of cells on the side of the string that pulls, q on the other side, d the distance between this string and the center.
# The knee and k2 also get k. Each formula is followed by the first values of its constants.
def lever(p, q, d):
    return d - (p - q) / 3


GENERAL = {"k": (lambda x, y, p, q, d, a: a * (x + y) * gm.c_cells(p, q) / lever(p, q, d), [0.018]),
           "knee": (lambda x, y, p, q, d, k, knee: knee, [31]),
           "k2": (lambda x, y, p, q, d, k, e: e * k, [40])}


def lines(ratio, start, knee, m):
    """Start angle reached without force, then two straight lines. ratio = force / k."""
    knee, m = max(knee, start + 0.1), max(m, 0.05)
    return np.where(ratio < knee - start, start + ratio, knee + (ratio - knee + start) / m)


def soft_lines(ratio, soft_end, soft, knee, m):
    """Soft line up to soft_end, then two straight lines."""
    soft = np.clip(soft, 0.01, 1)
    return np.where(ratio < soft * soft_end, ratio / soft, lines(ratio - soft * soft_end, soft_end, knee, m))


def power(ratio, n, knee=np.inf, m=1):
    """Power n up to the knee, then a straight line, m times stiffer than the curve just before the knee."""
    n, knee, m = max(n, 0.5), max(knee, 5), max(m, 0.05)
    first = 20 * (ratio / 20 ** 1.5) ** (1 / n)                       # the same force at 20 deg for every n
    if np.isinf(knee):
        return first
    knee_ratio = 20 ** 1.5 * (knee / 20) ** n
    return np.where(ratio < knee_ratio, first, knee + (ratio - knee_ratio) * knee / (m * n * knee_ratio))


def curve(function, first, a=0.018):
    """Another common curve: angle = function(force / k, constants). a = first value of the constant of k."""
    return {"k": (GENERAL["k"][0], [a]), "curve": (function, first)}


def with_c(formula, *first):
    """k with another effect of the C cells."""
    return {"k": (lambda x, y, p, q, d, a, *v: a * (x + y) * formula(p, q, *v) / lever(p, q, d), list(first))}


def with_lever(formula, *first):
    """k with another effect of the string and of the difference between both sides."""
    return {"k": (lambda x, y, p, q, d, a, *v: a * (x + y) * formula(p, q, d, *v), list(first))}


def with_lr(formula, *first):
    """k with another effect of the L and R cells."""
    return {"k": (lambda x, y, p, q, d, a, *v: a * formula(x, y, *v) * gm.c_cells(p, q) / lever(p, q, d), list(first))}


def with_offset(formula, *first):
    """k where the L and R cells add something to the effect of the C cells, instead of multiplying it."""
    return {"k": (lambda x, y, p, q, d, a, b, *v: (a * gm.c_cells(p, q) + b * formula(x, y, *v)) / lever(p, q, d), list(first))}


def own_constant(part, belongs):
    """General model where a group of joints has its own constant in one part."""
    formula, first = GENERAL[part]

    def with_group(x, y, p, q, d, *values):
        *before, others, group = values
        return np.where(belongs(p, q), formula(x, y, p, q, d, *before, group), formula(x, y, p, q, d, *before, others))
    return {part: (with_group, first * 2)}


GROUPS = {"C05": lambda p, q: p + q <= 1, "C05 and C10": lambda p, q: p + q <= 2, "C20 and C25": lambda p, q: np.minimum(p, q) >= 2}


TABLES = {
    "Step by step: k": {
        "a                                   same for all": {"k": (lambda x, y, p, q, d, a: a, [0.12])},
        "a (cl^2 + cr^2)": {"k": (lambda x, y, p, q, d, a: a * (p ** 2 + q ** 2), [0.027])},
        "a (cl^2 + cr^2) / D": {"k": (lambda x, y, p, q, d, a: a * (p ** 2 + q ** 2) / d, [0.08])},
        "a (cl^2 + cr^2) / lever arm": {"k": (lambda x, y, p, q, d, a: a * (p ** 2 + q ** 2) / lever(p, q, d), [0.08])},
        "a (cl^2 + cr^2) (1 + 0.1 (cl + cr)) / lever arm": {
            "k": (lambda x, y, p, q, d, a: a * gm.c_cells(p, q) / lever(p, q, d), [0.062])},
        "a (x + y) ... / lever arm           general model": {}},

    "Shape of the curve": {
        "straight line": curve(lambda r: r, [], 0.1),
        "start angle, straight line": curve(lambda r, start: start + r, [4], 0.1),
        "angle + b angle^2": curve(lambda r, b: (np.sqrt(1 + 4 * max(b, 1e-6) * r) - 1) / (2 * max(b, 1e-6)), [0.05], 0.03),
        "power n": curve(power, [1.6]),
        "power 3/2": curve(lambda r: power(r, 1.5), []),
        "start angle, 2 straight lines": curve(lines, [2.9, 29, 4], 0.1),
        "soft zone, 2 straight lines": curve(soft_lines, [4.8, 0.25, 29, 4], 0.1),
        "power n, knee, straight line": curve(power, [1.45, 31, 4]),
        "power 3/2, knee, straight line      general model": {}},

    "Effect of the C cells: k * lever arm / (x + y)": {
        "a": with_c(lambda p, q: 1, 0.12),
        "a (cl + cr)": with_c(lambda p, q: p + q, 0.04),
        "a (cl + cr)^2": with_c(lambda p, q: (p + q) ** 2, 0.012),
        "a (cl + cr)^n": with_c(lambda p, q, n: 9 * ((p + q) / 3) ** n, 0.012, 2.2),
        "a (cl^3 + cr^3)": with_c(lambda p, q: p ** 3 + q ** 3, 0.012),
        "a (cl^n + cr^n)": with_c(lambda p, q, n: 2.25 * ((p / 1.5) ** n + (q / 1.5) ** n), 0.023, 2.2),
        "a (cl^2 + cr^2)": with_c(lambda p, q: p ** 2 + q ** 2, 0.023),
        "a (cl^2 + cr^2) (1 + g (cl + cr))": with_c(lambda p, q, g: (p ** 2 + q ** 2) * (1 + g * (p + q)), 0.018, 0.1),
        "a (cl^2 + cr^2) (1 + 0.1 (cl + cr)) general model": {},
        "springs, compression only": {"k": (lambda x, y, p, q, d, a: a * springs(x, y, p, q, d, 0), [0.4])},
        "springs, compression and shear": {"k": (lambda x, y, p, q, d, a, shear: a * springs(x, y, p, q, d, shear), [0.4, 0.5])}},

    "Effect of the string and of the side: k / (x + y) / effect of the C cells": {
        "a                                   no lever arm": with_lever(lambda p, q, d: gm.c_cells(p, q), 0.006),
        "a / D": with_lever(lambda p, q, d: gm.c_cells(p, q) / d, 0.018),
        "a / D^g": with_lever(lambda p, q, d, g: gm.c_cells(p, q) / 3 * (3 / d) ** g, 0.018, 1),
        "a / D, other side w times": with_lever(
            lambda p, q, d, w: (p ** 2 + w * q ** 2) * (1 + 0.1 * (p + q)) / d, 0.02, 0.7),
        "a / (D - dif / 2)": with_lever(lambda p, q, d: gm.c_cells(p, q) / (d - (p - q) / 2), 0.018),
        "a / (D - s dif)": with_lever(lambda p, q, d, s: gm.c_cells(p, q) / (d - s * (p - q)), 0.018, 0.3),
        "a / (D - dif / 3)                   general model": {}},

    "Effect of the L and R cells: k * lever arm / effect of the C cells": {
        "a": with_lr(lambda x, y: 1, 0.06),
        "a y": with_lr(lambda x, y: y, 0.03),
        "a x y": with_lr(lambda x, y: x * y, 0.02),
        "a (x + y)^2": with_lr(lambda x, y: (x + y) ** 2 / 3.5, 0.018),
        "a (x + y)^n": with_lr(lambda x, y, n: 3.5 * ((x + y) / 3.5) ** n, 0.018, 1.3),
        "a + d (x + y) / C cells             offset": with_offset(lambda x, y: x + y, 0.06, 0.003),
        "a + d (x + y)^n / C cells           offset": with_offset(lambda x, y, n: ((x + y) / 3.5) ** n, 0.06, 0.01, 8),
        "a (x + y)                           general model": {}},

    "Knee and end of the curve": {
        "no knee": curve(lambda r: power(r, 1.5), []),
        "knee = b (p + 0.5) / p              springs": {"knee": (lambda x, y, p, q, d, k, b: b * (p + 0.5) / p, [20])},
        "knee = b + d p": {"knee": (lambda x, y, p, q, d, k, b, slope: b + slope * p, [33, -1])},
        "knee = b + d lever arm": {"knee": (lambda x, y, p, q, d, k, b, slope: b + slope * lever(p, q, d), [30, 0.6])},
        "same k2 for all": {"k2": (lambda x, y, p, q, d, k, k2: k2, [2.5])},
        "k2 = e / lever arm": {"k2": (lambda x, y, p, q, d, k, e: e / lever(p, q, d), [8])},
        "same knee, k2 = e k                 general model": {}},

    "Groups on the C cells, with their own constant": {
        **{f"{group}, own {constant}": own_constant(part, belongs) for group, belongs in GROUPS.items()
           for constant, part in (("a", "k"), ("knee", "knee"), ("e", "k2"))},
        "no groups                           general model": {}}}

KIND_NAMES = {"symmetric": "sym.", "asymmetric": "asym.", "center not in the middle": "PLA"}
OWN_FORMULAS = {                                # each kind of joint with its own formula of k
    "symmetric": {"k": (lambda x, y, p, q, d, a, b, n: a * ((x + y) / 3.5) ** b * (p / 1.5) ** n, [0.12, 1.3, 2.2])},
    "asymmetric": {"k": (lambda x, y, p, q, d, a, n, w: a * ((p / 1.5) ** n + w * (q / 1.5) ** n), [0.06, 2, 0.7])},
    "center not in the middle": {"k": (lambda x, y, p, q, d, a, g: a * (3 / d) ** g, [0.12, 1])}}


# -------------------------------- Comparison --------------------------------
@lru_cache(maxsize=None)
def measurements():
    """All the sides in arrays, once per process: geometry (x, y, p, q, d) and joint of each side, and force, angle, side and
    weight of each point."""
    sides = gm.load_joints()
    geometry = []
    for side in sides:
        x, y, cl, cr, dl, dr = side["cells"]
        geometry.append((x, y, cl, cr, dl) if side["side"] == "positive" else (x, y, cr, cl, dr))
    count = np.array([len(side["angle"]) for side in sides])
    number = np.repeat(np.arange(len(sides)), count)
    kinds = [next(kind for kind, belongs in gm.KINDS.items() if belongs(*side["cells"])) for side in sides]
    return {"geometry": np.array(geometry).T, "joint": np.array([side["joint"] for side in sides]), "kind": np.array(kinds),
            "force": np.maximum(np.concatenate([side["force"] for side in sides]), 0),
            "angle": np.concatenate([side["angle"] for side in sides]), "side": number, "weight": 1 / np.sqrt(count[number])}


def model_error(parts, constants):
    """Predicted angle - measured angle (deg), all the points. constants = those of each part, in the order of the parts."""
    data, values, first = measurements(), {}, 0
    for part, (formula, start) in parts.items():
        own = constants[first:first + len(start)]
        first += len(start)
        if part == "k":
            values[part] = np.maximum(formula(*data["geometry"], *own) * np.ones(len(data["joint"])), 1e-5)      # possible values only
        elif part == "curve":
            return formula(data["force"] / values["k"][data["side"]], *own) - data["angle"]
        else:
            values[part] = formula(*data["geometry"], values["k"], *own) * np.ones(len(data["joint"]))
    knee, k2 = np.clip(values["knee"], 3, 200), np.maximum(values["k2"], 0.01)
    return gm.angle_from_force(data["force"], *(value[data["side"]] for value in (values["k"], knee, k2))) - data["angle"]


def side_errors(parts, constants):
    """RMS error of each side (deg)."""
    data = measurements()
    return np.sqrt(np.bincount(data["side"], (model_error(parts, constants) * data["weight"]) ** 2))


def fit(parts, used, starts):
    """Same fit as the general model, on the sides where used is True: smallest error of angle, same weight for every side. The best
    of several starts is kept."""
    data = measurements()
    points = used[data["side"]]

    def residuals(constants):
        return (model_error(parts, constants) * data["weight"])[points]
    with np.errstate(all="ignore"):
        return min((least_squares(residuals, start) for start in starts), key=lambda constants: np.sum(residuals(constants) ** 2))


def around(constants, factors):
    return [np.array(constants) * factor for factor in factors]


def merged(changes):
    """Parts of the general model with the changes of one solution. The knee and k2 disappear with another curve."""
    return {part: value for part, value in {**GENERAL, **changes}.items() if "curve" not in changes or part in ("k", "curve")}


def fit_and_test(changes, among=None):
    """(constants, error of each side, error of each side when its joint is not used). among = sides to use (all by default)."""
    parts, joints = merged(changes), measurements()["joint"]
    among = np.ones(len(joints), bool) if among is None else among
    first = np.concatenate([start for _, start in parts.values()])
    constants = fit(parts, among, around(first, (0.75, 0.85, 0.95, 1.05, 1.2)))
    constants = fit(parts, among, around(constants, (0.97, 1, 1.03)))
    not_used = np.full(len(joints), np.nan)
    for joint in dict.fromkeys(joints[among]):
        without = fit(parts, among & (joints != joint), [*around(constants, (0.85, 1, 1.12)), first])
        not_used[joints == joint] = side_errors(parts, without)[joints == joint]
    return constants, np.where(among, side_errors(parts, constants), np.nan), not_used


def compare(task):
    """Line of one solution in its table."""
    title, name = task
    changes, kinds = TABLES[title][name], measurements()["kind"]
    constants, errors, not_used = fit_and_test(changes)
    if name.startswith("C05, "):                                 # the constant of C05 cannot be found without this joint
        not_used[:2] = np.nan
    largest = np.abs(model_error(merged(changes), constants)).max()
    by_kind = "".join(f"{rms(not_used[kinds == kind]):8.2f}" for kind in gm.KINDS)
    return (f"  {name:<52}{rms(errors):7.2f}{rms(not_used):10.2f}{by_kind}{largest:10.1f}"
            f"     {' '.join(f'{c:.4g}' for c in constants)}")


def compare_kinds():
    """One model for all the joints, or one per kind of joint?"""
    kinds = measurements()["kind"]
    results = {"one model for all the joints": fit_and_test({}),
               "same formulas, own constants for each kind": {kind: fit_and_test({}, kinds == kind) for kind in gm.KINDS},
               "own formula and constants for each kind": {kind: fit_and_test(OWN_FORMULAS[kind], kinds == kind) for kind in gm.KINDS}}
    print(f"\n{'One model or one per kind of joint':<46}{'all':>14}" + "".join(f"{kind[:14]:>18}" for kind in gm.KINDS) + "     (fit / not used)")
    for name, result in results.items():
        if isinstance(result, dict):
            errors, not_used = (np.nansum([r[i] for r in result.values()], axis=0) for i in (1, 2))
            constants = "   ".join(" ".join(f"{c:.4g}" for c in r[0]) for r in result.values())
        else:
            (values, errors, not_used), constants = result, " ".join(f"{c:.4g}" for c in result[0])
        cells = [f"{rms(errors[chosen]):.2f} / {rms(not_used[chosen]):.2f}" for chosen in (kinds == kinds, *(kinds == k for k in gm.KINDS))]
        print(f"  {name:<44}{cells[0]:>14}" + "".join(f"{cell:>18}" for cell in cells[1:]) + f"     {constants}")


def check_shape():
    """What the formulas could reach at best with this shape of curve: constants chosen for each side, then only k."""
    data = measurements()
    sides, (constants, _, _) = np.arange(len(data["joint"])), fit_and_test({})
    parts = {**GENERAL, "k": (lambda x, y, p, q, d, k: k, [0.1])}
    k = np.array([gm.best_k([side], constants) for side in gm.load_joints()])
    own = [side_errors(parts, fit(parts, sides == i, [[k[i], knee, e] for knee in (20, 26, 32, 36) for e in (20, 45)]))[i] for i in sides]
    print(f"k, knee and e chosen for each side: {rms(own):.2f} deg")
    parts["k"] = (lambda x, y, p, q, d, *values: np.array(values), list(k))
    found = fit(parts, sides >= 0, [[*k, knee, e] for knee, e in (constants[1:], (30, 30))])
    print(f"One k per side, same knee and e: {rms(side_errors(parts, found)):.2f} deg, knee, e = {found[-2:].round(1)}")

    exponents = []                                               # power that suits each side best, up to 25 deg
    for i in sides:
        points = (data["side"] == i) & (data["angle"] <= 25)
        force, angle = data["force"][points], data["angle"][points]
        exponents.append(least_squares(lambda v: 20 * (force / abs(v[0])) ** (1 / v[1]) - angle, [89 * k[i], 1.5])[1])
    others = np.array(exponents)[2:]
    print(f"Power chosen for each side up to 25 deg: {others.mean():.2f} on average ({others.min():.2f} to {others.max():.2f}), "
          f"without L15_R20_C05 ({exponents[0]:.2f} and {exponents[1]:.2f})")


def check_springs(shear):
    """k of the springs, of the formula, and the k that suits each side best (N/deg^1.5)."""
    sides, constants = gm.load_joints(), gm.fit_general(gm.load_joints())
    geometry = measurements()["geometry"]
    best = np.array([gm.best_k([side], constants) for side in sides])
    formula = np.array([gm.shape(side["cells"], side["side"], constants)[0] for side in sides])
    of_springs = springs(*geometry, shear)
    constant = np.exp(np.mean(np.log(best / of_springs)))                                 # the one that suits the sides best
    print("\nk (N/deg^1.5)                              springs   formula  best for the side     s0 and dif / 3 (cells, towards the string)")
    for side, x, y, p, q, *values in zip(sides, *geometry[:4], constant * of_springs, formula, best):
        print(f"  {gm.name_of(*side['cells']):<26}{side['side']:<12}" + "".join(f"{value:10.4f}" for value in values)
              + f"             {spring_values(x, y, p, q)[2]:+.2f}   {(p - q) / 3:+.2f}")
    print("Joints to print")
    for cells in JOINTS_TO_PRINT:
        for model in gm.models_of(cells):
            side = model.replace("both", "positive")
            x, y, cl, cr, dl, dr = cells
            values = (x, y, cl, cr, dl) if side == "positive" else (x, y, cr, cl, dr)
            print(f"  {gm.name_of(*cells):<26}{model:<12}{constant * springs(*np.array([values]).T, shear)[0]:10.4f}"
                  f"{gm.shape(cells, side, constants)[0]:10.4f}")

    centers = np.array([0.5, 1, 1.5, 2, 2.5])
    k = np.array([springs(1.5 * np.ones(5), y * np.ones(5), centers, centers, 3 * np.ones(5), shear) for y in (2, 2.5, 3)])
    slope, first = np.polyfit(2 * centers, k[0] / centers ** 2, 1)
    print(f"Springs, C cells: k / (cl^2 + cr^2) grows like 1 + {slope / first:.3f} (cl + cr) from C05 to C25")
    print(f"Springs, R cells: k grows like (x + y)^{np.log(k[2, 2] / k[0, 2]) / np.log(4.5 / 3.5):.2f} from R20 to R30 with C15")


def check_constants():
    """Do the constants depend on one joint, or on the first values given to the fit?"""
    sides, joints = gm.load_joints(), measurements()["joint"]
    without = np.array([gm.fit_general([side for side in sides if side["joint"] != joint]) for joint in dict.fromkeys(joints)])
    print("\nConstants a, knee, e:", gm.fit_general(sides).round(5))
    print("  fitted without one joint, smallest:", without.min(axis=0).round(5), " largest:", without.max(axis=0).round(5))

    random, every = np.random.default_rng(0), np.ones(len(joints), bool)
    errors = []
    for start in random.uniform([0.005, 15, 5], [0.05, 45, 80], (RANDOM_STARTS, 3)):
        errors.append(rms(side_errors(GENERAL, fit(GENERAL, every, [start]))))
    print(f"  {np.sum(np.array(errors) < min(errors) + 0.005)} of {RANDOM_STARTS} random starts reach the same error, "
          f"{min(errors):.2f} deg. The others stop at {sorted({round(float(e), 1) for e in errors if e > min(errors) + 0.005})}")


# ---------------------------------- Videos ----------------------------------
def follow(task):
    """Largest pull of one side of a joint: position of the point around which the joint turns, in cells from the center (mean from
    10 deg, + = to the right), its place in the image (pixels) at the end of the pull, first and last image."""
    name, sign = task
    cv2.setNumThreads(1)
    folder = VIDEOS / f"2Dof_{name}_2ndDof"
    angles = pd.read_csv(next(folder.glob("joint_angles*.csv"))).query("tracking_ok")
    sync = pd.read_csv(next(folder.glob("sync_summary*.csv")))
    pulls = sync.loc[(sync["motor1_target_deg"] == 0) & (np.sign(sync["motor2_target_deg"]) == sign), "position_number"]
    angles = angles[angles["position_number"].isin(pulls)]
    last = angles.loc[(sign * angles["angle_deg"]).idxmax()]
    video = angles[angles["position_number"] == last["position_number"]]
    first = video.loc[(sign * video["angle_deg"]).gt(0.5), "frame_index"].min()             # nothing moves before
    path = str(folder / f"video_{int(last['position_number'])}.mp4")
    start = read_reference_image(path)
    tracker = JointTracker(start, np.array(json.loads((folder / "joint_roi.json").read_text())["polygon"], float))
    capture, points = cv2.VideoCapture(path), []
    for i in range(int(last["frame_index"]) + 1):
        capture.grab()
        if i < first - 2 or (i % 3 and i != last["frame_index"]):
            continue
        image = capture.retrieve()[1]
        found, _ = tracker.track(image)                          # start position = turn * present position + move
        if found and abs(np.degrees(found[0])) > 10:
            turn = np.array([[np.cos(found[0]), -np.sin(found[0])], [np.sin(found[0]), np.cos(found[0])]])
            points.append(np.linalg.solve(np.eye(2) - turn, found[1:]))                    # the point that does not move
    return (np.mean(points, axis=0)[0] - CENTER_PX[name]) / CELL_PX, points[-1], start, image


def check_turning_point(results):
    """Point around which the joints turn on the videos, compared with the formula."""
    print("\nPoint around which the joint turns (cells, to the right of the center)")
    print("                      left string pulls   right string pulls   middle   formula")
    for joint in CENTER_PX:
        left, right = (results[joint, sign][0] for sign in (1, -1))
        _, _, cl, cr, _, _ = gm.cells_of(f"2Dof_{joint}_2ndDof")
        print(f"  {joint:<22}{left:+13.2f}{right:+20.2f}{(left + right) / 2:+13.2f}{(cr - cl) / 3:+10.2f}")


def draw_turning_point(results):
    """Images at rest and at the end of the largest pulls, with the point around which the joint turns. Right: all the joints."""
    fig = plt.figure(figsize=(17, 8.6), layout="constrained")
    images, plot = fig.subfigures(1, 2, width_ratios=(1.12, 1))
    axes = images.subplots(len(VIDEO_JOINTS), 3)
    for row, name in zip(axes, VIDEO_JOINTS):
        center = CENTER_PX[name]
        columns = [(results[name, 1][2], None, "rest"), *((results[name, sign][3], results[name, sign][1], f"{side} string pulls")
                                                          for sign, side in ((1, "left"), (-1, "right")))]
        for ax, (image, point, moment) in zip(row, columns):
            ax.imshow(np.sqrt(image[..., ::-1] / 255), interpolation="bicubic")                         # brighter dark parts
            ax.axvline(center, color="white", ls=":", lw=1.5)
            if point is not None:
                ax.plot(*point, "o", ms=9, mfc="yellow", mec="black", mew=1.3)
            ax.set_xlim(center - 105, center + 105)
            ax.set_ylim(372, 192)
            ax.set_title(f"{name}, {moment}", fontsize=10)
            ax.axis("off")

    ax = plot.subplots()
    for i, joint in enumerate(CENTER_PX):
        _, _, cl, cr, _, _ = gm.cells_of(f"2Dof_{joint}_2ndDof")
        left, right = results[joint, 1][0], results[joint, -1][0]
        ax.plot([left, right], [i, i], color="0.75", lw=2, zorder=1)
        ax.plot(left, i, "o", ms=8, mfc="white", mec="tab:blue", mew=1.8)
        ax.plot(right, i, "s", ms=8, mfc="white", mec="tab:red", mew=1.8)
        ax.plot((cr - cl) / 3, i, "|", ms=22, mew=3, color="black", zorder=4)
    ax.set_yticks(range(len(CENTER_PX)), CENTER_PX)
    ax.invert_yaxis()
    ax.grid(alpha=0.3)
    ax.set_xlabel("position to the right of the center (cells)")
    ax.set_title("Point around which the joint turns", fontsize=11)
    ax.legend(handles=[Line2D([], [], ls="none", marker="o", ms=8, mfc="white", mec="tab:blue", mew=1.8, label="measured, left string pulls"),
                       Line2D([], [], ls="none", marker="s", ms=8, mfc="white", mec="tab:red", mew=1.8, label="measured, right string pulls"),
                       Line2D([], [], ls="none", marker="|", ms=16, mew=3, color="black", label="general model")], fontsize=10, loc="upper right")
    ax.set_xlim(-0.95, 1.85)
    fig.savefig(gm.FIGURES / "turning_point_general_model.png", dpi=fm.FIGURE_DPI)
    plt.close(fig)


# ---------------------------------- Scheme ----------------------------------
def draw_principle(x=1.5, y=2.0, cl=1.0, cr=2.0, angle_deg=20):
    """Scheme of a joint seen as springs between its two rigid parts: both views at rest, bent joint, joint with a shifted center."""
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 10.4), layout="constrained")
    angle, shift = np.radians(angle_deg), (cr - cl) / 3
    turning = np.array([shift, 0])
    rotation = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    same = np.eye(2)

    def fixed_part(left, right):                                     # pyramid, seen from the front
        return np.array([(-0.5, -0.5), (0.5, -0.5), (3.1, -3.1), (right + 0.45, -3.1), (right + 0.45, -4.1), (-left - 0.45, -4.1),
                         (-left - 0.45, -3.1), (-3.1, -3.1)] if left > 2.65 else
                        [(-0.5, -0.5), (0.5, -0.5), (3.1, -3.1), (right + 0.45, -3.1), (right + 0.45, -4.1), (-left - 0.45, -4.1),
                         (-left - 0.45, -left - 0.45)])

    def front(ax, cells, distances, turn):
        moving = np.array([(-distances[0] - 0.45, 0.5), (distances[1] + 0.45, 0.5), (distances[1] + 0.45, 2.6), (-distances[0] - 0.45, 2.6)])
        moved = (moving - turning) @ turn.T + turning
        for part in (fixed_part(*distances), moved):
            ax.fill(*part.T, facecolor="0.85", edgecolor="0.4", lw=1.2, zorder=2)
        for s in np.arange(-cells[0], cells[1] + 0.1, 0.5):
            top = turn @ (np.array([s, 0.5]) - turning) + turning
            color = "0.45" if turn is same else "tab:red" if s < shift else "tab:blue"
            draw_spring(ax, top, np.array([s, -max(abs(s), 0.5)]), color)
        for sign, distance in zip((-1, 1), distances):
            top = turn @ (np.array([sign * distance, 0.5]) - turning) + turning
            ax.plot(*np.array([top, (sign * distance, -3.1)]).T, color="tab:green", lw=2, zorder=4)
        ax.set_xlim(-distances[0] - 1.6, distances[1] + 1.6)

    ax = axes[0, 0]
    front(ax, (cl, cr), (3, 3), same)
    ax.plot([0, 0], [-3.9, 2.4], ":", color="0.3", lw=1.2, zorder=4)
    draw_dimension(ax, (-cl, 0.8), (0, 0.8), "cL", (-cl / 2, 1.05))
    draw_dimension(ax, (0, 0.8), (cr, 0.8), "cR", (cr / 2, 1.05))
    draw_dimension(ax, (-3, -3.5), (0, -3.5), "DL", (-1.5, -3.75))
    draw_dimension(ax, (0, -3.5), (3, -3.5), "DR", (1.5, -3.75))
    draw_dimension(ax, (cr + 0.3, -cr), (cr + 0.3, 0.5), "", (0, 0))
    ax.text(cr + 0.52, -0.75, "cR + 0.5", fontsize=12, ha="center", va="center", rotation=90)
    ax.text(0.1, 1.95, "moving part", fontsize=12, ha="left")
    ax.text(0.1, -2.6, "fixed part", fontsize=12, ha="left")
    for sign, name in ((-1, "left\nstring"), (1, "right\nstring")):
        ax.text(3.18 * sign, -1.3, name, fontsize=12, ha="right" if sign < 0 else "left", va="center")
    ax.set_title(f"{gm.name_of(x, y, cl, cr)}, front view, at rest", fontsize=12)

    ax = axes[0, 1]                                                  # the moving part is cut at 45 deg in the 1st direction
    for part in (np.array([(-2.9, 2.9), (-0.5, 0.5), (0.5, 0.5), (2.9, 2.9)]), np.array([(-2.9, -0.5), (2.9, -0.5), (2.9, -3.1), (-2.9, -3.1)])):
        ax.fill(*part.T, facecolor="0.85", edgecolor="0.4", lw=1.2, zorder=2)
    for r in np.arange(-x, y + 0.1, 0.5):
        draw_spring(ax, np.array([r, max(abs(r), 0.5)]), np.array([r, -0.5]), "0.45")
    ax.plot([0, 0], [-2.6, 2.6], ":", color="0.3", lw=1.2, zorder=4)
    draw_dimension(ax, (-x, -0.85), (0, -0.85), "x", (-x / 2, -1.1))
    draw_dimension(ax, (0, -0.85), (y, -0.85), "y", (y / 2, -1.1))
    draw_dimension(ax, (y + 0.3, -0.5), (y + 0.3, y), "y + 0.5", (y + 0.85, 0.6))
    ax.text(0.1, 2.3, "moving part", fontsize=12, ha="left")
    ax.text(0.1, -2.3, "fixed part", fontsize=12, ha="left")
    ax.set_xlim(-4.6, 4.6)
    ax.set_title(f"{gm.name_of(x, y, cl, cr)}, side view, at rest", fontsize=12)

    ax = axes[1, 0]
    front(ax, (cl, cr), (3, 3), rotation)
    axis = np.array([(shift, 0), (shift, 2.45)])                      # vertical line through the turning point, before and after
    ax.plot(*axis.T, ":", color="0.3", lw=1.2, zorder=4)
    ax.plot(*((axis - turning) @ rotation.T + turning).T, ":", color="0.3", lw=1.2, zorder=4)
    ax.plot(*turning, "o", ms=9, mfc="yellow", mec="black", mew=1.3, zorder=6)
    turned = np.linspace(0, angle, 30)
    ax.plot(shift - 1.9 * np.sin(turned), 1.9 * np.cos(turned), color="black", lw=1.2, zorder=4)
    ax.text(shift - 2.15 * np.sin(angle / 2), 2.15 * np.cos(angle / 2), "θ", fontsize=13, ha="center", va="center", zorder=6)
    ax.plot([shift, shift], [0, -3.75], ":", color="0.3", lw=1.2, zorder=4)
    ax.plot([0, 0], [-0.5, -2.9], ":", color="0.3", lw=1.2, zorder=4)
    ax.text(-0.08, -1.7, "center", fontsize=12, ha="right", va="center")
    ax.plot([0, shift], [-2.6, -2.6], color="black", lw=1.2, marker="|", ms=8, zorder=5)
    ax.text(shift + 0.12, -2.6, "(cR − cL) / 3", fontsize=12, ha="left", va="center")
    draw_dimension(ax, (-3, -3.5), (shift, -3.5), "lever arm of the left string", (-1.35, -3.77))
    pulled = rotation @ (np.array([-3, 0.5]) - turning) + turning
    ax.annotate("", pulled + 0.62 * (np.array([-3, -3.1]) - pulled), pulled, zorder=5,
                arrowprops={"arrowstyle": "-|>", "color": "tab:green", "lw": 4, "mutation_scale": 22, "shrinkA": 0, "shrinkB": 0})
    ax.text(-3.45, -1.9, "F", fontsize=13, ha="center", va="center")
    ax.text(-2.01, -0.85, "compressed", fontsize=12, ha="center", va="center")
    ax.annotate("stretched", (1.85, 0.0), (3.75, 0.1), fontsize=12, ha="center", va="center", zorder=7,
                arrowprops={"arrowstyle": "-", "color": "0.4"})
    ax.set_title(f"{gm.name_of(x, y, cl, cr)}, front view, the left string pulls", fontsize=12)

    ax = axes[1, 1]
    front(ax, (1.5, 1.5), (2, 4), same)
    ax.plot([0, 0], [-3.9, 2.4], ":", color="0.3", lw=1.2, zorder=4)
    draw_dimension(ax, (-1.5, 0.8), (0, 0.8), "cL", (-0.75, 1.05))
    draw_dimension(ax, (0, 0.8), (1.5, 0.8), "cR", (0.75, 1.05))
    draw_dimension(ax, (-2, -3.5), (0, -3.5), "DL", (-1, -3.75))
    draw_dimension(ax, (0, -3.5), (4, -3.5), "DR", (2, -3.75))
    ax.set_title("PLA_CL20_CR40, front view, at rest", fontsize=12)
    for ax in axes.flat:
        ax.set_aspect("equal")
        ax.set_ylim(-4.3, 3.1 if ax is not axes[1, 0] else 3.7)
        ax.axis("off")
    fig.savefig(gm.FIGURES / "principle_general_model.png", dpi=fm.FIGURE_DPI)
    plt.close(fig)


# ----------------------------------- Main -----------------------------------
def main():
    with ProcessPoolExecutor(max_workers=4) as pool:
        table_lines = {title: pool.map(compare, [(title, name) for name in table]) for title, table in TABLES.items()}
        pulls = [(joint, sign) for joint in CENTER_PX for sign in (1, -1)]
        videos = pool.map(follow, pulls)
        check_shape()
        for title in TABLES:
            print(f"\n{title}\n{'':<54}13 joints  not used" + "".join(f"{name:>8}" for name in KIND_NAMES.values())
                  + "   largest     constants", *table_lines[title], sep="\n", flush=True)
        compare_kinds()
        check_springs(shear=0.5)
        check_constants()
        results = dict(zip(pulls, videos))
    check_turning_point(results)
    draw_turning_point(results)
    draw_principle()


if __name__ == "__main__":
    main()
