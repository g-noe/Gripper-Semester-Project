"""
General model "angle vs force" of the 2nd Dof of the 2Dof joints: it needs only the geometry, so it also works for a joint
never measured.

    python analysis/mathematical_models/general_model_2Dof_2ndDof.py        (needs numpy, pandas, matplotlib)

x, y   = number of cells on the left and on the right in the 1st direction (L15_R20: x = 1.5, y = 2.0)
cl, cr = number of cells on the left and on the right in the 2nd direction (C15: cl = cr = 1.5, CL10_CR20: cl = 1.0, cr = 2.0)
dl, dr = distance of the left and of the right string to the center (cells). 3.0 and 3.0 for all the joints, except the PLA ones:
         for them, the name gives these distances (PLA_CL20_CR40: dl = 2.0, dr = 4.0) and the cells are those of L15_R20_C15
Positive side: the left string pulls. Negative side: the right string pulls.

There is one model for the symmetric joints, the asymmetric joints and the joints with a center that is not in the middle of the
strings. All the curves have the same shape, only their stiffness k depends on the geometry:
    lever = dl + (cr - cl) / 3    left string  \\  lever arm of the string: the joint turns around a point on the side with
    lever = dr - (cr - cl) / 3    right string  >  more cells, at 1/3 of the difference
    k     = a * (x + y) * (cl^2 + cr^2) * (1 + 0.1 * (cl + cr)) / lever   stiffness (N/deg^1.5)
    force = k * angle^1.5                                               up to the knee
    force = k * knee^1.5 + k2 * (angle - knee), with k2 = e * k         above the knee

The constants a, knee and e are fitted on all the measured joints together, with the data of fit_models.py (force delay
corrected, outbound movement). The error to minimize is the difference of angle for the same force (deg), and every side of
every joint counts the same. To know the error to expect on a new joint, the fit is repeated without each joint, which is then
predicted.

Written: general_model_2Dof_2ndDof.csv (one row per joint, or per side when the two sides have different models) and the figures
of the folder 2Dof_2ndDof_general_model.
The model is described in general_model_2Dof_2ndDof.md, which this script does not change.
The comparison with other formulas is made by general_model_2Dof_2ndDof_study.py.
"""
from itertools import groupby
from pathlib import Path
import re

import numpy as np
import pandas as pd

import fit_models as fm                         # same folder: loading of the measurements and style of the figures
from fit_models import Line2D, plt
from general_model_1Dof import FITTED_COLOR, GENERAL_COLOR, least_squares, measured_handle, rms      # tools only, no 1Dof data

# ============================ SETTINGS TO EDIT ============================
# Joints never measured to predict: (x, y, cl, cr, dl, dr)
NEW_JOINTS = [(1.5, 2.0, 1.5, 2.5, 3.0, 3.0), (1.5, 2.5, 1.0, 1.0, 3.0, 3.0), (1.5, 2.5, 2.0, 2.0, 3.0, 3.0),
              (1.5, 2.0, 1.0, 1.0, 2.0, 4.0)]
NEW_JOINTS_UP_TO_DEG = 25                       # largest angle drawn for them
STRING_DISTANCE = 3.0                           # strings of the joints that are not PLA joints (cells)
PLA_CELLS = (1.5, 2.0, 1.5, 1.5)                # x, y, cl, cr of the PLA joints: those of L15_R20_C15
# ==========================================================================

HERE = Path(__file__).resolve().parent          # the fitted models to compare with are in this folder
FAMILY = "2Dof_2ndDof"
FIGURES = HERE / "2Dof_2ndDof_general_model"
DELAY_S = fm.SOLUTIONS[HERE.name]["delay_s"]
SIDES = ("positive", "negative")                # the left string pulls, the right string pulls
KINDS = {"symmetric": lambda x, y, cl, cr, dl, dr: cl == cr and dl == dr, "asymmetric": lambda x, y, cl, cr, dl, dr: cl != cr,
         "center not in the middle": lambda x, y, cl, cr, dl, dr: dl != dr}
TESTS = {"asymmetric joints, predicted from the others": KINDS["asymmetric"],
         "PLA joints, predicted from the others": KINDS["center not in the middle"],
         "asymmetric and PLA joints, predicted from the symmetric ones": lambda *cells: not KINDS["symmetric"](*cells),
         "C20 and C25, predicted from the others": lambda x, y, cl, cr, dl, dr: cl >= 2,
         "R25 and R30, predicted from the others": lambda x, y, cl, cr, dl, dr: y > 2}


# ----------------------------------- Model -----------------------------------
def c_cells(cl, cr):
    """Effect of the cells of the 2nd direction on the stiffness."""
    return (cl ** 2 + cr ** 2) * (1 + 0.1 * (cl + cr))


def lever_arm(cells, side):
    """Distance between the string that pulls and the point around which the joint turns (cells)."""
    _, _, cl, cr, dl, dr = cells
    shift = (cr - cl) / 3                                            # position of this point, to the right of the center
    return dl + shift if side == "positive" else dr - shift


def shape(cells, side, constants):
    """(k, knee, k2) of one side of a joint. cells = x, y, cl, cr, dl, dr. constants = a, knee, e."""
    x, y, cl, cr, _, _ = cells
    a, knee, e = constants
    k = a * (x + y) * c_cells(cl, cr) / lever_arm(cells, side)
    return k, knee, e * k


def angle_from_force(force, k, knee, k2):
    knee_force = k * knee ** 1.5
    return np.where(force <= knee_force, (np.clip(force, 0, knee_force) / k) ** (2 / 3), knee + (force - knee_force) / k2)


def force_from_angle(angle, k, knee, k2):
    return k * np.minimum(angle, knee) ** 1.5 + k2 * np.maximum(angle - knee, 0)


# ------------------------------------ Fit ------------------------------------
def cells_of(joint):
    """x, y, cl, cr, dl, dr from the name of a measured joint."""
    pla = re.fullmatch(r"2Dof_PLA_CL(\d+)_CR(\d+)_2ndDof", joint)
    if pla:
        return *PLA_CELLS, *(int(n) / 10 for n in pla.groups())
    left, right, center, center_left, center_right = re.fullmatch(
        r"2Dof_L(\d+)_R(\d+)_(?:C(\d+)|CL(\d+)_CR(\d+))_2ndDof", joint).groups()
    return (*(int(n) / 10 for n in (left, right, center or center_left, center or center_right)), STRING_DISTANCE, STRING_DISTANCE)


def load_joint(joint):
    """Both sides of a joint: measurements (mean force needed to reach 1, 2, 3, ... deg) and the model fitted on them."""
    movements = fm.correct_late_pulls(FAMILY, joint, fm.load_movements(FAMILY, joint))
    models = pd.read_csv(HERE / "model_coefficients.csv")
    sides = []
    for side in SIDES:
        positions = {n: fm.outbound(m, DELAY_S) for n, m in movements[side].items()}
        targets = np.arange(fm.ANGLE_STEP_DEG, max(angle.max() for angle, _ in positions.values()), fm.ANGLE_STEP_DEG)
        table = fm.reach_table(positions, targets)
        mean = fm.mean_of_reached(table)
        used = np.isfinite(mean)
        zones = models[(models["joint"] == joint) & models["side"].isin([side, "both"])]
        sides.append({"joint": joint, "side": side, "cells": cells_of(joint), "table": table, "targets": targets,
                      "angle": targets[used], "force": mean[used],
                      "fitted_deg": np.append(0, zones["angle_to_deg"]), "fitted_N": np.append(0, zones["force_to_N"])})
    return sides


def load_joints():
    """List of the sides of all the joints: they are fitted independently of each other."""
    return [side for folder in sorted((fm.ANALYSIS_DIR / fm.RAW_FOLDERS[FAMILY]).iterdir()) for side in load_joint(folder.name)]


def by_joint(sides):
    """[(joint, [positive side, negative side])]"""
    return [(joint, list(pair)) for joint, pair in groupby(sides, key=lambda s: s["joint"])]


def angle_error(side, parameters):
    """Predicted angle - measured angle, for the same force (deg)."""
    return angle_from_force(side["force"], *parameters) - side["angle"]


def fit_general(sides):
    """a, knee and e, with the same weight for every side of every joint."""
    def residuals(constants):
        return np.concatenate([angle_error(s, shape(s["cells"], s["side"], constants)) / np.sqrt(len(s["angle"])) for s in sides])
    fits = [least_squares(residuals, [0.018, knee, 35]) for knee in range(26, 38, 2)]          # one start can stop just before the minimum
    return min(fits, key=lambda constants: np.sum(residuals(constants) ** 2))


def best_k(sides, constants):
    """k that suits these sides best, with the knee and e of the general model."""
    _, knee, e = constants

    def residuals(k):
        return np.concatenate([angle_error(s, (k[0], knee, e * k[0])) / np.sqrt(len(s["angle"])) for s in sides])
    return least_squares(residuals, [shape(sides[0]["cells"], sides[0]["side"], constants)[0]])[0]


# ---------------------------------- Figures ----------------------------------
def name_of(x, y, cl, cr, dl=STRING_DISTANCE, dr=STRING_DISTANCE):
    """Name used in the figures. A PLA joint keeps the name of its folder, DL and DR are added to the other joints with these strings."""
    if (x, y, cl, cr) == PLA_CELLS and dl != dr:
        return f"PLA_CL{10 * dl:02.0f}_CR{10 * dr:02.0f}"
    center = f"C{10 * cl:02.0f}" if cl == cr else f"CL{10 * cl:02.0f}_CR{10 * cr:02.0f}"
    strings = "" if dl == dr == STRING_DISTANCE else f"_DL{10 * dl:02.0f}_DR{10 * dr:02.0f}"
    return f"L{10 * x:02.0f}_R{10 * y:02.0f}_{center}{strings}"


def general_line(side, constants):
    """(force, angle) of the general model, from 0 to the largest force measured."""
    parameters = shape(side["cells"], side["side"], constants)
    largest = angle_from_force(side["force"].max(), *parameters)
    angle = np.sort(np.append(np.linspace(0, largest, 200), min(parameters[1], largest)))          # with the corner of the knee
    return force_from_angle(angle, *parameters), angle


def fitted_line(side):
    """(force, angle) of the model fitted on this joint, up to the largest angle measured on this side."""
    angle = np.append(side["fitted_deg"][side["fitted_deg"] < side["angle"][-1]], side["angle"][-1])
    return np.interp(angle, side["fitted_deg"], side["fitted_N"]), angle


def two_panels():
    """Negative side on the left, positive side on the right, as in the figures of the fitted models."""
    fig, axes = plt.subplots(1, 2, figsize=(1.5 * fm.FIGURE_SIZE[0], fm.FIGURE_SIZE[1]), sharex=True, sharey=True, layout="constrained")
    return fig, dict(zip(("negative", "positive"), axes))


def finish_panels(fig, axes, title, handles, file_name):
    for side, ax in axes.items():
        fm.finish(ax, f"{side} side")
    axes["positive"].set_ylabel("")
    axes["negative"].set_ylabel("|joint angle| (deg)")
    fig.suptitle(title, fontsize=11)
    fig.legend(handles=handles, fontsize=9, loc="outside lower center", ncol=min(len(handles), 6))
    fig.savefig(FIGURES / file_name, dpi=fm.FIGURE_DPI)
    plt.close(fig)


def draw_joint(pair, constants, constants_without):
    fig, axes = two_panels()
    for side in pair:
        ax = axes[side["side"]]
        fm.draw_measured(ax, side["table"], side["targets"], "tab:blue", "o")
        ax.plot(*fitted_line(side), color=FITTED_COLOR, lw=2, zorder=4)
        ax.plot(*general_line(side, constants), color=GENERAL_COLOR, lw=2, zorder=5)
        ax.plot(*general_line(side, constants_without), "--", color=GENERAL_COLOR, lw=1.3, zorder=5)
    joint = pair[0]["joint"]
    handles = [measured_handle("measured, mean of the positions"),
               Line2D([], [], color=FITTED_COLOR, lw=2, label="model fitted on this joint"),
               Line2D([], [], color=GENERAL_COLOR, lw=2, label="general model"),
               Line2D([], [], color=GENERAL_COLOR, lw=1.3, ls="--", label="general model, made without this joint")]
    finish_panels(fig, axes, f"{joint} - general model vs fitted model", handles, f"{joint}_general_model.png")


def draw_comparison(name, pairs, constants):
    """One comparison of comparison.txt: solid = general model, dashed = fitted model."""
    fig, axes = two_panels()
    handles = []
    for i, pair in enumerate(pairs):
        color = plt.cm.tab10.colors[i]
        for side in pair:
            axes[side["side"]].plot(*general_line(side, constants), color=color, lw=2, zorder=4)
            axes[side["side"]].plot(*fitted_line(side), "--", color=color, lw=1.5, zorder=3)
        handles.append(Line2D([], [], color=color, lw=2, label=name_of(*pair[0]["cells"])))
    handles += [Line2D([], [], color="0.4", lw=2, label="solid: general model"),
                Line2D([], [], color="0.4", lw=1.5, ls="--", label="dashed: model fitted on each joint")]
    file_name = re.sub(r"[^A-Za-z0-9_-]+", "_", name).strip("_")
    finish_panels(fig, axes, f"{name} - general model vs fitted models", handles, f"{file_name}_general_model.png")


def draw_overview(sides, constants):
    """All the joints, with the same axes. Points = measured, lines = general model."""
    joints = by_joint(sides)
    fig, axes = plt.subplots(3, 5, figsize=(18, 11), sharex=True, sharey=True, layout="constrained")
    for ax in axes.flat[len(joints):]:
        ax.set_visible(False)
    for ax, (_, pair) in zip(axes.flat, joints):
        same = KINDS["symmetric"](*pair[0]["cells"])
        for side in pair:
            color, marker = fm.SIDE_STYLE[side["side"]]
            fm.draw_measured(ax, side["table"], side["targets"], color, marker)
            ax.plot(*general_line(side, constants), color="black" if same else color, lw=2, zorder=5)
        fm.finish(ax, name_of(*pair[0]["cells"]))
        ax.label_outer(remove_inner_ticks=False)
        ax.tick_params(labelbottom=True, labelleft=True)
    axes[0, 0].set_xlim(0, 34)
    axes[0, 0].set_ylim(0, 44)
    for ax in axes[1, len(joints) - 10:]:                      # no figure below them
        ax.set_xlabel(fm.FORCE_LABEL)
    for ax in axes[:, 0]:
        ax.set_ylabel("|joint angle| (deg)")
    fig.suptitle("2Dof joints, 2nd Dof - general model vs measurements", fontsize=12)
    handles = [Line2D([], [], ls="none", marker=marker, ms=6, mfc="white", mec=color, mew=1.5, label=f"measured, {side} side")
               for side, (color, marker) in fm.SIDE_STYLE.items() if side]
    handles += [Line2D([], [], color=color, lw=2, label=f"general model, {side}")
                for side, color in (("both sides", "black"), ("positive side", "tab:blue"), ("negative side", "tab:red"))]
    fig.legend(handles=handles, fontsize=10, loc="outside lower center", ncol=len(handles))
    fig.savefig(FIGURES / "overview_general_model.png", dpi=fm.FIGURE_DPI)
    plt.close(fig)


def draw_formulas(sides, constants):
    """Lines = general model. Points = k that suits each side best, corrected for the two other effects, and all the measurements / k."""
    fig, axes = plt.subplots(2, 2, figsize=(13, 9.6), layout="constrained")
    a, knee, e = constants
    styles = dict(zip(KINDS, (("tab:blue", "o"), ("tab:orange", "s"), ("tab:green", "^"))))
    for side in sides:
        x, y, cl, cr, _, _ = side["cells"]
        kind = next(name for name, belongs in KINDS.items() if belongs(*side["cells"]))
        color, marker = styles[kind]
        k, lever, effect = best_k([side], constants), lever_arm(side["cells"], side["side"]), c_cells(cl, cr)
        style = {"ls": "none", "color": color, "marker": marker, "ms": 8, "mfc": "white", "mew": 1.8, "zorder": 3}
        axes[0, 0].plot(cl + cr, k * lever / (x + y), **style)
        axes[0, 1].plot(lever, k / (x + y) / effect, **style)
        axes[1, 0].plot(x + y, k * lever / effect, **style)
        axes[1, 1].plot(side["force"] / k, side["angle"], ls="none", marker=".", ms=6, color=color, alpha=0.6, mew=0)
    center, lever, total = np.linspace(0, 5.3, 100), np.linspace(1.3, 4.8, 100), np.linspace(3.2, 4.8, 50)
    angle = np.array([*np.linspace(0, knee, 200), 42])
    for ax, line in zip(axes.flat, ((center, a * c_cells(center / 2, center / 2)), (lever, a / lever), (total, a * total),
                                    (force_from_angle(angle, 1, knee, e), angle))):
        ax.plot(*line, color="0.3", lw=2, zorder=2 if ax is not axes[1, 1] else 4)
    thick = np.linspace(1, 2.6, 50)
    axes[0, 0].plot(1 + thick, a * c_cells(1, thick), "--", color="0.3", lw=2, zorder=2)
    axes[1, 1].annotate("knee", (knee ** 1.5, knee), xytext=(-8, 26), textcoords="offset points", fontsize=10, color="0.2", ha="right",
                        arrowprops={"arrowstyle": "-", "color": "0.5"})
    labels = [("cL + cR", "k · lever arm / (x + y)", "Effect of the C cells"),
              ("lever arm of the string (cells)", "k / (x + y) / effect of the C cells", "Effect of the lever arm"),
              ("x + y", "k · lever arm / effect of the C cells", "Effect of the L and R cells"),
              ("string force / k of each side (deg$^{1.5}$)", "|joint angle| (deg)", "Same curve for all the joints")]
    for ax, (x_label, y_label, title) in zip(axes.flat, labels):
        fm.finish(ax, title)
        ax.set_xlabel(x_label)
        ax.set_ylabel(y_label)
        ax.set_ylim(bottom=0)
    axes[0, 0].set_xlim(left=0)
    axes[1, 1].set_xlim(left=-5)
    handles = [Line2D([], [], ls="none", marker=marker, ms=8, mfc="white", mec=color, mew=1.8, label=kind)
               for kind, (color, marker) in styles.items()]
    handles += [Line2D([], [], color="0.3", lw=2, label="lines: general model"),
                Line2D([], [], color="0.3", lw=2, ls="--", label="dashed: general model with CL10")]
    fig.legend(handles=handles, fontsize=10, loc="outside lower center", ncol=len(handles))
    fig.savefig(FIGURES / "formulas_general_model.png", dpi=fm.FIGURE_DPI)
    plt.close(fig)


def draw_new_joints(constants):
    """Predictions for the joints of NEW_JOINTS. Dashed = negative side, when it is not the same."""
    fig, ax = plt.subplots(figsize=fm.FIGURE_SIZE)
    angle = np.linspace(0, NEW_JOINTS_UP_TO_DEG, 200)
    for i, cells in enumerate(NEW_JOINTS):
        for side, style in zip(SIDES[:1] if KINDS["symmetric"](*cells) else SIDES, ("-", "--")):
            ax.plot(force_from_angle(angle, *shape(cells, side, constants)), angle, style, color=plt.cm.tab10.colors[i], lw=2,
                    label=name_of(*cells) if side == "positive" else None)
    ax.plot([], [], color="0.4", lw=2, label="solid: positive side, or both sides")
    ax.plot([], [], "--", color="0.4", lw=2, label="dashed: negative side")
    fm.finish(ax, "2Dof joints never measured, 2nd Dof - general model")
    ax.set_ylabel("|joint angle| (deg)")
    ax.legend(fontsize=9, loc="lower right")
    fig.tight_layout()
    fig.savefig(FIGURES / "new_joints_general_model.png", dpi=fm.FIGURE_DPI)
    plt.close(fig)


# ----------------------------------- Main -----------------------------------
def models_of(cells):
    """Sides with their own model: "both" when the two sides have the same one."""
    return ("both",) if KINDS["symmetric"](*cells) else SIDES


def describe(cells, side, constants):
    """First columns of the CSV: the general model of a joint."""
    k, knee, k2 = parameters = shape(cells, side.replace("both", "positive"), constants)
    return {"joint": f"2Dof_{name_of(*cells)}_2ndDof", "side": side, **dict(zip(("x", "y", "cl", "cr", "dl", "dr"), cells)),
            "lever_arm_cells": lever_arm(cells, side.replace("both", "positive")), "k_N_per_deg1.5": k, "knee_deg": knee,
            "knee_N": k * knee ** 1.5, "k2_N_per_deg": k2,
            "force_at_10_deg_N": force_from_angle(10, *parameters), "force_at_20_deg_N": force_from_angle(20, *parameters)}


def compare(sides, constants, constants_without):
    """Other columns, for a measured joint: its best k, its fitted model, and the errors against the measurements."""
    def error_of(values):                                      # every side has the same weight
        return rms([rms(angle_error(s, shape(s["cells"], s["side"], values))) for s in sides])
    errors = np.concatenate([angle_error(s, shape(s["cells"], s["side"], constants)) for s in sides])
    force = np.concatenate([s["force"] for s in sides])
    largest = np.abs(errors).argmax()
    longest = max(sides, key=lambda s: s["angle"][-1])
    fitted_errors = [rms(np.interp(s["force"], s["fitted_N"], s["fitted_deg"]) - s["angle"]) for s in sides]
    return {"best_k_N_per_deg1.5": best_k(sides, constants),
            "fitted_force_at_10_deg_N": np.interp(10, sides[0]["fitted_deg"], sides[0]["fitted_N"]),
            "fitted_force_at_20_deg_N": np.interp(20, sides[0]["fitted_deg"], sides[0]["fitted_N"], right=np.nan),
            "measured_up_to_deg": longest["angle"][-1], "measured_up_to_N": longest["force"][-1],
            "fitted_rms_error_deg": rms(fitted_errors), "general_rms_error_deg": error_of(constants),
            "general_max_error_deg": errors[largest], "general_max_error_at_N": force[largest],
            "without_this_joint_rms_error_deg": error_of(constants_without)}


def error_of_all(sides, column):
    """RMS of a column of the table over the sides (a joint with one model for both sides counts twice)."""
    weights = np.where(sides["side"] == "both", 2, 1)
    return np.sqrt(np.average(sides[column] ** 2, weights=weights))


def main():
    FIGURES.mkdir(exist_ok=True)
    sides = load_joints()
    constants = fm.rounded(fit_general(sides), 3)              # the published values: the errors and figures use them
    print("a, knee, e:", constants)

    rows = []
    for joint, pair in by_joint(sides):
        without = fit_general([s for s in sides if s["joint"] != joint])
        for model in models_of(pair[0]["cells"]):
            described = pair if model == "both" else [s for s in pair if s["side"] == model]
            rows.append({**describe(pair[0]["cells"], model, constants), **compare(described, constants, without)})
        draw_joint(pair, constants, without)
    new = [describe(cells, model, constants) for cells in NEW_JOINTS for model in models_of(cells)]
    table = pd.DataFrame(rows + new)
    table.round(4).to_csv(HERE / "general_model_2Dof_2ndDof.csv", index=False)
    print(table.round(3).to_string())
    measured = table.iloc[:len(rows)]
    kinds = np.array([next(name for name, belongs in KINDS.items() if belongs(*cells)) for cells in
                      measured[["x", "y", "cl", "cr", "dl", "dr"]].itertuples(index=False)])
    for column in ("fitted_rms_error_deg", "general_rms_error_deg", "without_this_joint_rms_error_deg"):
        print(f"RMS of the joints, {column}: {error_of_all(measured, column):.2f} deg   ",
              {kind: round(float(error_of_all(measured[kinds == kind], column)), 2) for kind in KINDS})
    for name, chosen in TESTS.items():                         # is a kind of joint well predicted from the other ones?
        constants_others = fit_general([s for s in sides if not chosen(*s["cells"])])
        errors = {joint: rms([rms(angle_error(s, shape(s["cells"], s["side"], constants_others))) for s in pair])
                  for joint, pair in by_joint(sides) if chosen(*pair[0]["cells"])}
        print(f"{name}: {rms(list(errors.values())):.2f} deg", {joint[5:-7]: round(float(error), 1) for joint, error in errors.items()})

    pairs = dict(by_joint(sides))
    for name, block in fm.read_comparisons():
        if all(joint in pairs for joint in block):
            draw_comparison(name, [pairs[joint] for joint in block], constants)
    draw_overview(sides, constants)
    draw_formulas(sides, constants)
    draw_new_joints(constants)


if __name__ == "__main__":
    main()
