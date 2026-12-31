"""
General model "angle vs force" of the 1st Dof of the 2Dof joints: it needs only the geometry, so it also works for a joint
never measured.

    python analysis/mathematical_models/general_model_2Dof_1stDof.py        (needs numpy, pandas, matplotlib)

x, y   = number of cells on the left and on the right in the 1st direction (L15_R20: x = 1.5, y = 2.0)
cl, cr = number of cells on the left and on the right in the 2nd direction (C15: cl = cr = 1.5, CL10_CR20: cl = 1.0, cr = 2.0)
All the joints have the same curve, only its stiffness k1 depends on the cells:
    start                                      angle reached almost without force (deg)
    k1   = a * (x + y)^3 * (1 + cl + cr)       stiffness from the start angle to the knee (N/deg)
    knee                                       angle where the joint becomes stiffer (deg)
    k2   = m * k1                              stiffness above the knee (N/deg)

The constants a, start, knee and m are fitted on all the measured joints together, with the data of fit_models.py (force
delay corrected, outbound movement). The error to minimize is the difference of angle for the same force (deg), and every
joint counts the same. To know the error to expect on a new joint, the fit is repeated without each joint, which is then
predicted.

Written: general_model_2Dof_1stDof.csv (one row per joint) and the figures of the folder 2Dof_1stDof_general_model.
The model is described in general_model_2Dof_1stDof.md, which this script does not change.
The comparison with other formulas is made by general_model_2Dof_1stDof_study.py.
"""
from pathlib import Path
import re

import numpy as np
import pandas as pd

import fit_models as fm                         # same folder: loading of the measurements and style of the figures
from fit_models import Line2D, plt
from general_model_1Dof import FITTED_COLOR, GENERAL_COLOR, least_squares, measured_handle, rms      # tools only, no 1Dof data

# ============================ SETTINGS TO EDIT ============================
# Joints never measured to predict: (x, y, cl, cr)
NEW_JOINTS = [(1.5, 2.0, 1.5, 2.5), (1.5, 2.5, 1.0, 1.0), (1.5, 2.5, 2.0, 2.0), (1.5, 3.0, 1.0, 1.0)]
NEW_JOINTS_UP_TO_DEG = 30                       # largest angle drawn for them
# ==========================================================================

HERE = Path(__file__).resolve().parent          # the fitted models to compare with are in this folder
FAMILY = "2Dof_1stDof"
FIGURES = HERE / "2Dof_1stDof_general_model"
DELAY_S = fm.SOLUTIONS[HERE.name]["delay_s"]
TESTS = {"asymmetric joints, predicted from the symmetric ones": lambda x, y, cl, cr: cl != cr,
         "joints with 4 or 5 C cells, predicted from the ones with less": lambda x, y, cl, cr: cl + cr >= 4,
         "R25 and R30, predicted from the R20 joints": lambda x, y, cl, cr: y > 2}


# ----------------------------------- Model -----------------------------------
def shape(cells, constants):
    """(start, k1, knee, k2) of a joint. cells = x, y, cl, cr. constants = a, start, knee, m."""
    x, y, cl, cr = cells
    a, start, knee, m = constants
    k1 = a * (x + y) ** 3 * (1 + cl + cr)
    return start, k1, knee, m * k1


def angle_from_force(force, start, k1, knee, k2):
    knee_force = k1 * (knee - start)
    return np.where(force <= knee_force, start + force / k1, knee + (force - knee_force) / k2)


def force_from_angle(angle, start, k1, knee, k2):
    return k1 * np.clip(angle - start, 0, knee - start) + k2 * np.maximum(angle - knee, 0)


# ------------------------------------ Fit ------------------------------------
def load_joint(joint):
    """Measurements of a joint (mean force needed to reach 1, 2, 3, ... deg) and the model fitted on them."""
    movements = fm.load_movements(FAMILY, joint)[""]
    positions = {n: fm.outbound(m, DELAY_S) for n, m in movements.items()}
    targets = np.arange(fm.ANGLE_STEP_DEG, max(angle.max() for angle, _ in positions.values()), fm.ANGLE_STEP_DEG)
    table = fm.reach_table(positions, targets)
    mean = fm.mean_of_reached(table)
    used = np.isfinite(mean)
    models = pd.read_csv(HERE / "model_coefficients.csv")
    zones = models[models["joint"] == joint]
    left, right, center, center_left, center_right = re.fullmatch(
        r"2Dof_L(\d+)_R(\d+)_(?:C(\d+)|CL(\d+)_CR(\d+))_1stDof", joint).groups()
    return {"joint": joint, "cells": tuple(int(n) / 10 for n in (left, right, center or center_left, center or center_right)),
            "table": table, "targets": targets, "angle": targets[used], "force": mean[used],
            "fitted_deg": np.append(0, zones["angle_to_deg"]), "fitted_N": np.append(0, zones["force_to_N"])}


def load_joints():
    return [load_joint(folder.name) for folder in sorted((fm.ANALYSIS_DIR / fm.RAW_FOLDERS[FAMILY]).iterdir())]


def angle_error(joint, parameters):
    """Predicted angle - measured angle, for the same force (deg)."""
    return angle_from_force(joint["force"], *parameters) - joint["angle"]


def fit_general(joints):
    """a, start, knee and m, with the same weight for every joint."""
    def residuals(constants):
        return np.concatenate([angle_error(j, shape(j["cells"], constants)) / np.sqrt(len(j["angle"])) for j in joints])
    fits = [least_squares(residuals, [0.004, 3, knee, 3.5]) for knee in range(20, 30)]         # one start can stop just before the minimum
    return min(fits, key=lambda constants: np.sum(residuals(constants) ** 2))


def best_k1(joint, constants):
    """k1 that suits this joint best, with the start angle, the knee and m of the general model."""
    _, start, knee, m = constants
    return least_squares(lambda k1: angle_error(joint, (start, k1[0], knee, m * k1[0])), [shape(joint["cells"], constants)[1]])[0]


# ---------------------------------- Figures ----------------------------------
def name_of(x, y, cl, cr):
    center = f"C{10 * cl:02.0f}" if cl == cr else f"CL{10 * cl:02.0f}_CR{10 * cr:02.0f}"
    return f"L{10 * x:02.0f}_R{10 * y:02.0f}_{center}"


def general_line(joint, constants):
    """(force, angle) of the general model, from 0 to the largest force measured."""
    start, k1, knee, k2 = shape(joint["cells"], constants)
    force = np.unique([0, min(k1 * (knee - start), joint["force"].max()), joint["force"].max()])
    return np.append(0, force), np.append(0, angle_from_force(force, start, k1, knee, k2))


def draw_joint(joint, constants, constants_without):
    fig, ax = plt.subplots(figsize=fm.FIGURE_SIZE)
    fm.draw_measured(ax, joint["table"], joint["targets"], "tab:blue", "o")
    ax.plot(joint["fitted_N"], joint["fitted_deg"], color=FITTED_COLOR, lw=2, zorder=4)
    ax.plot(*general_line(joint, constants), color=GENERAL_COLOR, lw=2, zorder=5)
    ax.plot(*general_line(joint, constants_without), "--", color=GENERAL_COLOR, lw=1.3, zorder=5)
    fm.finish(ax, f"{joint['joint']} - general model vs fitted model")
    ax.legend(handles=[measured_handle("measured, mean of the positions"),
                       Line2D([], [], color=FITTED_COLOR, lw=2, label="model fitted on this joint"),
                       Line2D([], [], color=GENERAL_COLOR, lw=2, label="general model"),
                       Line2D([], [], color=GENERAL_COLOR, lw=1.3, ls="--", label="general model, made without this joint")],
              fontsize=9, loc="lower right")
    fig.tight_layout()
    fig.savefig(FIGURES / f"{joint['joint']}_general_model.png", dpi=fm.FIGURE_DPI)
    plt.close(fig)


def draw_comparison(name, joints, constants):
    """One comparison of comparison.txt: solid = general model, dashed = fitted model."""
    fig, ax = plt.subplots(figsize=fm.FIGURE_SIZE)
    handles = []
    for i, joint in enumerate(joints):
        color = plt.cm.tab10.colors[i]
        ax.plot(*general_line(joint, constants), color=color, lw=2, zorder=4)
        ax.plot(joint["fitted_N"], joint["fitted_deg"], "--", color=color, lw=1.5, zorder=3)
        handles.append(Line2D([], [], color=color, lw=2, label=name_of(*joint["cells"])))
    handles += [Line2D([], [], color="0.4", lw=2, label="solid: general model"),
                Line2D([], [], color="0.4", lw=1.5, ls="--", label="dashed: model fitted on each joint")]
    fm.finish(ax, f"{name} - general model vs fitted models")
    ax.legend(handles=handles, fontsize=9, loc="lower right")
    fig.tight_layout()
    file_name = re.sub(r"[^A-Za-z0-9_-]+", "_", name).strip("_")
    fig.savefig(FIGURES / f"{file_name}_general_model.png", dpi=fm.FIGURE_DPI)
    plt.close(fig)


def draw_overview(joints, constants):
    """All the joints, with the same axes."""
    rows = int(np.ceil(len(joints) / 5))
    fig, axes = plt.subplots(rows, 5, figsize=(18, 3.7 * rows), sharex=True, sharey=True, squeeze=False, layout="constrained")
    for ax in axes.flat[len(joints):]:
        ax.set_visible(False)
    for ax, joint in zip(axes.flat, joints):
        fm.draw_measured(ax, joint["table"], joint["targets"], "tab:blue", "o")
        ax.plot(joint["fitted_N"], joint["fitted_deg"], color=FITTED_COLOR, lw=2, zorder=4)
        ax.plot(*general_line(joint, constants), color=GENERAL_COLOR, lw=2, zorder=5)
        fm.finish(ax, name_of(*joint["cells"]))
        ax.label_outer(remove_inner_ticks=False)
        ax.tick_params(labelbottom=True, labelleft=True)
    axes[0, 0].set_xlim(0, 40)
    axes[0, 0].set_ylim(0, 38)
    fig.suptitle("2Dof joints, 1st Dof - general model vs fitted models", fontsize=12)
    fig.legend(handles=[measured_handle("measured, mean of the positions"),
                        Line2D([], [], color=FITTED_COLOR, lw=2, label="model fitted on each joint"),
                        Line2D([], [], color=GENERAL_COLOR, lw=2, label="general model")],
               fontsize=10, loc="outside lower center", ncol=3)
    fig.savefig(FIGURES / "overview_general_model.png", dpi=fm.FIGURE_DPI)
    plt.close(fig)


def draw_formulas(joints, constants):
    """Lines = general model. Points = k1 that suits each joint best (left, middle) and measurements divided by this k1 (right)."""
    fig, axes = plt.subplots(1, 3, figsize=(17, 5.4), layout="constrained")
    a, start, knee, m = constants
    rights = sorted({j["cells"][1] for j in joints})
    center, total = np.linspace(0.5, 5.5, 50), np.linspace(3.2, 4.7, 50)
    for i, right in enumerate(rights):
        color = plt.cm.tab10.colors[i]
        axes[0].plot(center, a * (1.5 + right) ** 3 * (1 + center), color=color, lw=2, label=f"L15_R{10 * right:.0f}")
    axes[1].plot(total, a * total ** 3, color="0.3", lw=2)
    for joint in joints:
        x, y, cl, cr = joint["cells"]
        k1 = best_k1(joint, constants)
        style = {"ls": "none", "color": plt.cm.tab10.colors[rights.index(y)], "marker": "o" if cl == cr else "s", "ms": 8, "mfc": "white", "mew": 1.8}
        axes[0].plot(cl + cr, k1, **style)
        axes[1].plot(x + y, k1 / (1 + cl + cr), **style)
        axes[2].plot(joint["force"] / k1, joint["angle"], ls="none", marker=".", ms=6, color=style["color"], alpha=0.6, mew=0)
    axes[2].plot([0, 0, knee - start, knee - start + 9 * m], [0, start, knee, knee + 9], color="0.2", lw=2, zorder=4)
    axes[2].annotate("start angle", (0, start), xytext=(28, -4), textcoords="offset points", fontsize=10, color="0.2",
                     arrowprops={"arrowstyle": "-", "color": "0.5"})
    axes[2].annotate("knee", (knee - start, knee), xytext=(-8, 22), textcoords="offset points", fontsize=10, color="0.2", ha="right",
                     arrowprops={"arrowstyle": "-", "color": "0.5"})
    labels = [("cells in the 2nd direction, left + right", "k1 (N/deg)", "Effect of the C cells"),
              ("cells in the 1st direction, left + right", "k1 / (1 + C cells)  (N/deg)", "Effect of the L and R cells"),
              ("string force / k1 of the joint (deg)", fm.ANGLE_LABEL, "Same curve for all the joints")]
    for ax, (x_label, y_label, title) in zip(axes, labels):
        fm.finish(ax, title)
        ax.set_xlabel(x_label)
        ax.set_ylabel(y_label)
        ax.set_ylim(bottom=0)
    axes[0].set_xlim(0, 5.7)
    axes[2].set_xlim(left=-1)
    handles = [Line2D([], [], color=plt.cm.tab10.colors[i], lw=2, label=f"L15_R{10 * right:.0f}") for i, right in enumerate(rights)]
    handles += [Line2D([], [], ls="none", marker=marker, ms=8, mfc="white", mec="0.4", mew=1.8, label=label)
                for marker, label in (("o", "symmetric center"), ("s", "asymmetric center"))]
    fig.legend(handles=[*handles, Line2D([], [], color="0.3", lw=2, label="lines: general model")], fontsize=10,
               loc="outside lower center", ncol=len(handles) + 1)
    fig.savefig(FIGURES / "formulas_general_model.png", dpi=fm.FIGURE_DPI)
    plt.close(fig)


def draw_new_joints(constants):
    """Predictions for the joints of NEW_JOINTS. Dashed above the knee: less certain."""
    fig, ax = plt.subplots(figsize=fm.FIGURE_SIZE)
    for i, cells in enumerate(NEW_JOINTS):
        start, k1, knee, k2 = shape(cells, constants)
        color, knee_force = plt.cm.tab10.colors[i], k1 * (knee - start)
        ax.plot([0, 0, knee_force], [0, start, knee], color=color, lw=2, label=name_of(*cells))
        ax.plot([knee_force, knee_force + k2 * (NEW_JOINTS_UP_TO_DEG - knee)], [knee, NEW_JOINTS_UP_TO_DEG], "--", color=color, lw=2)
    ax.plot([], [], "--", color="0.4", lw=2, label="dashed: above the knee, less certain")
    fm.finish(ax, "2Dof joints never measured, 1st Dof - general model")
    ax.legend(fontsize=9, loc="lower right")
    fig.tight_layout()
    fig.savefig(FIGURES / "new_joints_general_model.png", dpi=fm.FIGURE_DPI)
    plt.close(fig)


# ----------------------------------- Main -----------------------------------
def describe(cells, constants):
    """First columns of the CSV: the general model of a joint."""
    start, k1, knee, k2 = parameters = shape(cells, constants)
    return {"joint": f"2Dof_{name_of(*cells)}_1stDof", **dict(zip(("x", "y", "cl", "cr"), cells)), "start_deg": start,
            "k1_N_per_deg": k1, "knee_deg": knee, "knee_N": k1 * (knee - start), "k2_N_per_deg": k2,
            "force_at_10_deg_N": force_from_angle(10, *parameters), "force_at_20_deg_N": force_from_angle(20, *parameters)}


def compare(joint, constants, constants_without):
    """Other columns, for a measured joint: its best k1, its fitted model, and the errors against the measurements."""
    fitted_error = np.interp(joint["force"], joint["fitted_N"], joint["fitted_deg"]) - joint["angle"]
    error = angle_error(joint, shape(joint["cells"], constants))
    largest = np.abs(error).argmax()
    return {"best_k1_N_per_deg": best_k1(joint, constants),
            "fitted_force_at_10_deg_N": np.interp(10, joint["fitted_deg"], joint["fitted_N"]),
            "fitted_force_at_20_deg_N": np.interp(20, joint["fitted_deg"], joint["fitted_N"]),
            "measured_up_to_deg": joint["angle"][-1], "measured_up_to_N": joint["force"][-1],
            "fitted_rms_error_deg": rms(fitted_error), "general_rms_error_deg": rms(error),
            "general_max_error_deg": error[largest], "general_max_error_at_N": joint["force"][largest],
            "without_this_joint_rms_error_deg": rms(angle_error(joint, shape(joint["cells"], constants_without)))}


def main():
    FIGURES.mkdir(exist_ok=True)
    joints = load_joints()
    constants = fm.rounded(fit_general(joints), 3)             # the published values: the errors and figures use them
    print("a, start, knee, m:", constants)

    rows = []
    for joint in joints:
        without = fit_general([j for j in joints if j is not joint])
        rows.append({**describe(joint["cells"], constants), **compare(joint, constants, without)})
        draw_joint(joint, constants, without)
    table = pd.DataFrame(rows + [describe(cells, constants) for cells in NEW_JOINTS])
    table.round(4).to_csv(HERE / "general_model_2Dof_1stDof.csv", index=False)
    print(table.round(3).to_string())
    for column in ("fitted_rms_error_deg", "general_rms_error_deg", "without_this_joint_rms_error_deg"):
        print(f"RMS of the joints, {column}: {rms(table[column].dropna()):.2f} deg")
    for name, chosen in TESTS.items():                         # is a kind of joint well predicted from the other ones?
        constants_others = fit_general([j for j in joints if not chosen(*j["cells"])])
        errors = {name_of(*j["cells"]): rms(angle_error(j, shape(j["cells"], constants_others))) for j in joints if chosen(*j["cells"])}
        print(f"{name}: {rms(list(errors.values())):.2f} deg", {joint: round(float(error), 1) for joint, error in errors.items()})

    by_name = {j["joint"]: j for j in joints}
    for name, block in fm.read_comparisons():
        if all(j in by_name for j in block):
            draw_comparison(name, [by_name[j] for j in block], constants)
    draw_overview(joints, constants)
    draw_formulas(joints, constants)
    draw_new_joints(constants)


if __name__ == "__main__":
    main()
