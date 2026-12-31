"""
Study behind the general model of the 1Dof joints: how its formulas, its groups and its constants were chosen.

    python analysis/mathematical_models/general_model_1Dof_study.py        (needs numpy, pandas, matplotlib, opencv)

The general model has three parts: k1, the angle of the knee, and k2 / k1 with its groups. Every table tries other
solutions for one part. The two other parts stay the same, and all the constants are fitted again. Errors (RMS, deg):
    12 joints    on the joints used for the fit
    not used     on each joint, predicted from the other ones
To try another formula, add a line to K1, KNEE, RATIO or GROUPS.

The tables are only printed. Two figures are written in the folder 1Dof_general_model: the scheme of a joint seen as
springs, and frames of the videos (in joint_tests) at the knee.
The results are described in general_model_1Dof.md, sections 5 and 6, which this script does not change.
"""
from concurrent.futures import ProcessPoolExecutor

import cv2
import numpy as np
import pandas as pd

import general_model_1Dof as gm                 # same folder: the model, its fit and the measurements
from general_model_1Dof import fm, plt, rms

VIDEOS = fm.ANALYSIS_DIR.parent / "joint_tests" / "1Dof"
VIDEO_JOINTS = ["1Dof_L10_R10", "1Dof_L10_R15", "1Dof_L15_R20", "1Dof_L15_R05"]
VIDEO_CROP = slice(232, 332), slice(290, 400)   # rows and columns of the flexible cells in the videos
STRING_LEVER = 4.0                              # distance between the string and the center (cells), read on the videos
RANDOM_STARTS = 60                              # number of random first values, to check that the fit has only one solution


# --------------------------- Joint seen as springs ---------------------------
def center(x, y):
    """Point around which the springs turn, in cells from the center of the joint (> 0 on the right)."""
    return (y - x) / (2 + np.log(4 * x * y))


def springs(x, y):
    """Stiffness of the springs in bending, without its constant."""
    log = np.log(4 * x * y)
    return (x + y) ** 2 - 1 / 3 + (y - x) ** 2 * (log - 2) / (log + 2)


# ----------------- Solutions to compare: (formula, first values of its constants) -----------------
def small(x, y):
    return y < 1 and x + y < 2                  # group 1 of the general model


K1 = {
    "a [(x+y)^2 - 0.5]          general model": (lambda x, y, a: a * ((x + y) ** 2 - 0.5), [0.06]),
    "a [(x+y)^2 - c]": (lambda x, y, a, c: a * ((x + y) ** 2 - c), [0.06, 0.5]),
    "a [(x + w y)^2 - 0.5]": (lambda x, y, a, w: a * ((x + w * y) ** 2 - 0.5), [0.06, 1]),
    "a [(x+y)^2 - 1/3]          springs, short": (lambda x, y, a: a * ((x + y) ** 2 - 1 / 3), [0.06]),
    "a springs(x, y)            springs": (lambda x, y, a: a * springs(x, y), [0.06]),
    "a springs(x, y) / (4-c)    springs + lever": (lambda x, y, a: a * springs(x, y) / (STRING_LEVER - center(x, y)), [0.24]),
    "a (x+y)^n": (lambda x, y, a, n: a * (x + y) ** n, [0.04, 2.4]),
    "a (x+y)^2": (lambda x, y, a: a * (x + y) ** 2, [0.06]),
    "a x^p + b y^q": (lambda x, y, a, p, b, q: a * x ** p + b * y ** q, [0.1, 2, 0.1, 2]),
    "a x^p y^q": (lambda x, y, a, p, q: a * x ** p * y ** q, [0.25, 1, 1.3]),
    "a x y": (lambda x, y, a: a * x * y, [0.25]),
    "a (x+y)": (lambda x, y, a: a * (x + y), [0.06])}

KNEE = {
    "b y / (y + 0.5 x)          general model": (lambda x, y, b: b * y / (y + 0.5 * x), [58]),
    "b y / (y + w x)": (lambda x, y, b, w: b * y / (y + w * x), [58, 0.5]),
    "b y / (y - c)              springs": (lambda x, y, b: b * y / (y - center(x, y)), [40]),
    "b y / (x + y)": (lambda x, y, b: b * y / (x + y), [70]),
    "b + c (y-x)": (lambda x, y, b, c: b + c * (y - x), [40, 10]),
    "b + c x + d y": (lambda x, y, b, c, d: b + c * x + d * y, [40, -10, 10]),
    "b + c x / y": (lambda x, y, b, c: b + c * x / y, [50, -10]),
    "b + c y": (lambda x, y, b, c: b + c * y, [25, 15]),
    "b": (lambda x, y, b: b, [42])}

RATIO = {                                       # k2 / k1 in group 2. In group 1, always a constant m
    "m                          general model": (lambda x, y, m1, m: m1 if small(x, y) else m, [4.7, 2.4]),
    "c (x+y)": (lambda x, y, m1, c: m1 if small(x, y) else c * (x + y), [5, 1.2]),
    "c (x+y)^r": (lambda x, y, m1, c, r: m1 if small(x, y) else c * (x + y) ** r, [4.7, 2, 0.2]),
    "1 + c (x+y)^2": (lambda x, y, m1, c: m1 if small(x, y) else 1 + c * (x + y) ** 2, [5, 0.3]),
    "1 + c x y": (lambda x, y, m1, c: m1 if small(x, y) else 1 + c * x * y, [5, 1.7]),
    "c + d y": (lambda x, y, m1, c, d: m1 if small(x, y) else c + d * y, [5, 2, 0.4]),
    "1 + c y": (lambda x, y, m1, c: m1 if small(x, y) else 1 + c * y, [5, 2.5])}

GROUPS = {                                      # number of the group of a joint: one constant m = k2 / k1 per group
    "y < 1 and x+y < 2          general model": lambda x, y: 0 if small(x, y) else 1,
    "no groups": lambda x, y: 0,
    "x+y < 1.5                  L05_R05 alone": lambda x, y: 0 if x + y < 1.5 else 1,
    "x+y < 2": lambda x, y: 0 if x + y < 2 else 1,
    "x+y < 2.5": lambda x, y: 0 if x + y < 2.5 else 1,
    "x < 1                      the L05 joints": lambda x, y: 0 if x < 1 else 1,
    "y < 1                      the R05 joints": lambda x, y: 0 if y < 1 else 1,
    "3 groups, 3rd: x < 1": lambda x, y: 0 if small(x, y) else 1 if x >= 1 else 2,
    "3 groups, 3rd: x+y >= 3": lambda x, y: 0 if small(x, y) else 1 if x + y < 3 else 2,
    "3 groups, 3rd: y >= 1.5, x+y >= 2.5": lambda x, y: 0 if small(x, y) else 1 if y < 1.5 or x + y < 2.5 else 2}

TABLES = {"k1 =": K1, "Angle of the knee =": KNEE, "k2 / k1 in group 2 =": RATIO, "Group 1 =": GROUPS}


# -------------------------------- Comparison --------------------------------
def model_error(joint, parts, constants):
    """Predicted angle - measured angle (deg). constants = those of k1, then of the knee, then of k2 / k1."""
    values, first = [], 0
    for formula, start in parts:
        values.append(formula(joint["x"], joint["y"], *constants[first:first + len(start)]))
        first += len(start)
    k1, knee, ratio = max(values[0], 1e-3), np.clip(values[1], 5, 80), max(values[2], 0.1)      # possible values only
    return gm.angle_error(joint, (k1, knee, ratio * k1))


def fit(parts, joints, start):
    """Same fit as the general model: smallest error of angle, same weight for every joint."""
    def residuals(constants):
        return np.concatenate([model_error(j, parts, constants) / np.sqrt(len(j["angle"])) for j in joints])
    found = gm.least_squares(residuals, start)
    again = [gm.least_squares(residuals, found * factor) for factor in (0.97, 1.03)]      # it can stop just before the minimum
    return min([found, *again], key=lambda constants: np.sum(residuals(constants) ** 2))


def load_joints():
    return [gm.load_joint(folder.name) for folder in sorted((fm.ANALYSIS_DIR / fm.RAW_FOLDERS["1Dof"]).iterdir())]


def compare(task):
    """Line of one solution in its table. The other parts are those of the general model."""
    title, name = task
    joints, group = load_joints(), None
    parts = {part: next(iter(table.values())) for part, table in TABLES.items() if table is not GROUPS}
    if TABLES[title] is GROUPS:
        group = GROUPS[name]
        number_of_groups = len({group(j["x"], j["y"]) for j in joints})
        parts["k2 / k1 in group 2 ="] = (lambda x, y, *m: m[group(x, y)]), [3.0] * number_of_groups
    else:
        parts[title] = TABLES[title][name]
    parts = list(parts.values())

    constants = fit(parts, joints, np.concatenate([start for _, start in parts]))
    errors = [model_error(j, parts, constants) for j in joints]
    not_used = []
    for joint in joints:
        others = [j for j in joints if j is not joint]
        if group and group(joint["x"], joint["y"]) not in {group(j["x"], j["y"]) for j in others}:
            continue                                                # nothing gives the m of a group without any joint
        not_used.append(rms(model_error(joint, parts, fit(parts, others, constants))))
    largest = max(np.abs(e).max() for e in errors)
    note = f"   ({len(not_used)} joints)" if len(not_used) < len(joints) else ""
    return (f"  {name:<44}{rms([rms(e) for e in errors]):8.2f}{rms(not_used):10.2f}{largest:12.1f}"
            f"     {' '.join(f'{c:.4g}' for c in constants)}{note}")


def fit_one_joint(joint):
    """Smallest error with two straight zones chosen for this joint only: what the formulas could reach at best."""
    parts = [(lambda x, y, value: value, [1])] * 3
    k1, knee, k2 = gm.read_fitted(joint)
    fits = [fit(parts, [joint], [k1, start, k2 / k1]) for start in (0.4 * knee, 0.7 * knee, knee)]
    return min(rms(model_error(joint, parts, constants)) for constants in fits)


def best_ratio(joint, constants):
    """k2 / k1 that suits this joint best, with the k1 and the knee of the general model."""
    k1, knee, _ = gm.shape(joint["x"], joint["y"], constants)
    return gm.least_squares(lambda m: gm.angle_error(joint, (k1, knee, m[0] * k1)), [3.0])[0]


def check_constants(joints):
    """Do the constants depend on one joint, or on the first values given to the fit?"""
    constants = gm.fit_general(joints)
    without = np.array([gm.fit_general([j for j in joints if j is not joint]) for joint in joints])
    print("\nConstants a, b, m of group 1, m of group 2:", constants.round(4))
    print("  fitted without one joint, smallest:", without.min(axis=0).round(4), " largest:", without.max(axis=0).round(4))

    parts = [next(iter(table.values())) for table in (K1, KNEE, RATIO)]
    random = np.random.default_rng(0)
    errors = []
    for start in random.uniform([0.02, 25, 1, 1], [0.2, 100, 10, 10], (RANDOM_STARTS, 4)):
        found = fit(parts, joints, start)
        errors.append(rms([rms(model_error(j, parts, found)) for j in joints]))
    print(f"  {np.sum(np.array(errors) < min(errors) + 0.001)} of {RANDOM_STARTS} random starts reach the same error, "
          f"{min(errors):.2f} deg. The others stop at {sorted({round(float(e), 1) for e in errors if e > min(errors) + 0.001})}")


# ---------------------------------- Figures ----------------------------------
def draw_spring(ax, start, end, color):
    along = np.array([0, 0.15, 0.2, 0.32, 0.44, 0.56, 0.68, 0.8, 0.85, 1])
    across = 0.09 * np.array([0, 0, 1, -1, 1, -1, 1, -1, 0, 0])
    direction = (end - start) / np.hypot(*(end - start))
    points = start + np.outer(along, end - start) + np.outer(across, [-direction[1], direction[0]])
    ax.plot(*points.T, color=color, lw=2.2, solid_joinstyle="round", zorder=3)


def draw_dimension(ax, start, end, text, text_position):
    ax.annotate("", start, end, zorder=5, arrowprops={"arrowstyle": "<->", "lw": 1.2, "shrinkA": 0, "shrinkB": 0})
    ax.text(*text_position, text, fontsize=12, ha="center", va="center", zorder=6)


def draw_principle(x=1.0, y=1.5, angle_deg=25):
    """Scheme of a joint seen as springs between its two rigid parts, at rest and bent."""
    fig, axes = plt.subplots(1, 2, figsize=(12, 7.2), layout="constrained")
    c, angle = np.array([center(x, y), 0]), np.radians(angle_deg)
    rotation = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    fixed_part = np.array([(-x, 3.75), (-x, max(x, 0.5)), (-0.5, 0.5), (0.5, 0.5), (3.75, 3.75)])

    for ax, turn, title in zip(axes, (np.eye(2), rotation), ("at rest", "when the string pulls")):
        def moved(points):
            return (np.asarray(points) - c) @ turn.T + c

        for part in (fixed_part, moved(fixed_part * [1, -1])):
            ax.fill(*part.T, facecolor="0.85", edgecolor="0.4", lw=1.2, zorder=2)
        for r in np.arange(-x, y + 0.1, 0.5):
            half_height = max(abs(r), 0.5)
            color = "0.45" if ax is axes[0] else "tab:blue" if r < c[0] else "tab:red"
            draw_spring(ax, np.array([r, half_height]), moved([r, -half_height]), color)
        string = np.array([(3.5, 3.5), moved([3.5, -3.5])])
        ax.plot(*string.T, color="tab:green", lw=2, zorder=4)
        ax.text(*(string.mean(axis=0) + [0.15, 0]), "string", fontsize=12, va="center")
        ax.set_title(f"{gm.name_of(x, y)} {title}", fontsize=12)
        ax.set_aspect("equal")
        ax.set_xlim(-1.9, 5.2)
        ax.set_ylim(-4, 3.8)
        ax.axis("off")

    ax = axes[0]
    ax.plot([0, 0], [-2.3, 3.1], ":", color="0.3", lw=1.2, zorder=4)
    draw_dimension(ax, (-x, -2.1), (0, -2.1), "x", (-x / 2, -1.85))
    draw_dimension(ax, (0, -2.1), (y, -2.1), "y", (y / 2, -1.85))
    draw_dimension(ax, (0, 2.9), (3.5, 2.9), "D", (1.5, 3.15))
    draw_dimension(ax, (-0.25, -0.5), (-0.25, 0.5), "1 cell", (-0.33, 0.72))
    draw_dimension(ax, (y + 0.3, -y), (y + 0.3, y), "2 y", (y + 0.65, 0))
    ax.text(0.9, 1.9, "fixed part", fontsize=12, ha="center")
    ax.text(0.9, -3.0, "moving part", fontsize=12, ha="center")

    ax = axes[1]                                                    # still with the points of the bent joint
    middle = np.array([c, c - [0, 3.0]])
    for line in (middle, moved(middle)):
        ax.plot(*line.T, ":", color="0.3", lw=1.2, zorder=4)
    turned = np.linspace(0, angle, 30)
    ax.plot(c[0] + 2.4 * np.sin(turned), -2.4 * np.cos(turned), color="black", lw=1.2, zorder=4)
    ax.text(c[0] + 2.65 * np.sin(angle / 2), -2.65 * np.cos(angle / 2), "θ", fontsize=13, ha="center", va="center")
    ax.plot(*c, "o", color="black", ms=7, zorder=6)
    ax.text(c[0] + 0.13, 0.14, "c", fontsize=13, zorder=6)
    ax.annotate("", string[1] + 0.3 * (string[0] - string[1]), string[1], zorder=5,
                arrowprops={"arrowstyle": "-|>", "color": "tab:green", "lw": 4, "mutation_scale": 22, "shrinkA": 0, "shrinkB": 0})
    ax.text(*(string[1] + 0.2 * (string[0] - string[1]) + [0.2, 0]), "F", fontsize=13, va="center")
    ax.text(-1.0, -0.4, "stretched", fontsize=12, ha="right", va="center")
    ax.text(2.1, 0.2, "compressed", fontsize=12, va="center")
    fig.savefig(gm.FIGURES / "principle_general_model.png", dpi=fm.FIGURE_DPI)
    plt.close(fig)


def draw_knee_videos(joints):
    """Frames of the videos at rest, half-way to the knee and at the knee of the model fitted on the joint."""
    joints = sorted((j for j in joints if j["joint"] in VIDEO_JOINTS), key=lambda j: VIDEO_JOINTS.index(j["joint"]))
    fig, axes = plt.subplots(3, len(joints), figsize=(3.2 * len(joints), 9.4), layout="constrained")
    for column, joint in zip(axes.T, joints):
        table = pd.read_csv(VIDEOS / joint["joint"] / "joint_angles.csv").query("tracking_ok")
        position = table.loc[table["angle_deg"].idxmax(), "position_number"]
        outbound = table[table["position_number"] == position].loc[:table["angle_deg"].idxmax()]
        knee = gm.read_fitted(joint)[1]
        for ax, angle, name in zip(column, (0, knee / 2, knee), ("rest", "half-way", "knee")):
            row = outbound.loc[(outbound["angle_deg"] - angle).abs().idxmin()]
            video = cv2.VideoCapture(str(VIDEOS / joint["joint"] / f"video_{position}.mp4"))
            for _ in range(int(row["frame_index"]) + 1):
                video.grab()
            image = video.retrieve()[1][VIDEO_CROP][::-1, ::-1, ::-1]           # turned by 180 deg (right cells on the right), RGB
            ax.imshow(np.sqrt(image / 255), interpolation="bicubic")            # square root: brighter dark parts
            ax.set_title(f"{joint['joint'][5:]}, {name}, {row['angle_deg']:.0f} deg", fontsize=11)
            ax.axis("off")
    fig.savefig(gm.FIGURES / "knee_videos_general_model.png", dpi=fm.FIGURE_DPI)
    plt.close(fig)


# ----------------------------------- Main -----------------------------------
def main():
    joints = load_joints()
    best = {j["joint"]: fit_one_joint(j) for j in joints}
    print("Two straight zones chosen for each joint, error (deg):", {name[5:]: round(float(e), 1) for name, e in best.items()},
          f"-> all the joints: {rms(list(best.values())):.2f}")
    with ProcessPoolExecutor(max_workers=4) as pool:
        for title, table in TABLES.items():
            print(f"\n{title:<46}12 joints  not used  largest error  constants")
            print(*pool.map(compare, [(title, name) for name in table]), sep="\n")

    constants = gm.fit_general(joints)
    print("\nBest k2 / k1 of each joint, with k1 and the knee of the general model:",
          {j["joint"][5:]: round(float(best_ratio(j, constants)), 1) for j in joints})
    check_constants(joints)
    draw_principle()
    draw_knee_videos(joints)


if __name__ == "__main__":
    main()
