"""
General model "angle vs force" of the 1Dof joints: it needs only the geometry, so it also works for a joint never measured.

    python analysis/mathematical_models/general_model_1Dof.py        (needs numpy, pandas, matplotlib)

x = number of cells on the left, y = number of cells on the right (1Dof_L10_R15: x = 1.0, y = 1.5).
The curve has two straight zones, joined at the "knee":
    k1   = a * ((x + y)^2 - 0.5)          stiffness below the knee (N/deg)
    knee = b * y / (y + 0.5 * x)          angle of the knee (deg)
    k2   = m * k1                         stiffness above the knee (N/deg)
a and b are the same for all the joints, m depends on the group of the joint (GROUPS below).

The constants a, b and m are fitted on all the measured joints together, with the data of fit_models.py (force delay
corrected, outbound movement). The error to minimize is the difference of angle for the same force (deg), and every joint
counts the same. To know the error to expect on a new joint, the fit is repeated without each joint, which is then predicted.

Written: general_model_1Dof.csv (one row per joint) and the figures of the folder 1Dof_general_model.
The model is described in general_model_1Dof.md, which this script does not change.
The comparison with other formulas and other groups is made by general_model_1Dof_study.py.
"""
from pathlib import Path
import re

import numpy as np
import pandas as pd

import fit_models as fm                         # same folder: loading of the measurements and style of the figures
from fit_models import Line2D, plt

# ============================ SETTINGS TO EDIT ============================
# Groups of joints. A joint belongs to the first group whose condition is true (x = cells on the left, y = on the right).
GROUPS = {"group 1": lambda x, y: y < 1 and x + y < 2,         # L05_R05 and L10_R05
          "group 2": lambda x, y: True}                        # all the other joints
# Joints never measured to predict: (x, y)
NEW_JOINTS = [(2.0, 0.5), (2.0, 1.0), (1.0, 2.5), (2.0, 2.0)]
# ==========================================================================

HERE = Path(__file__).resolve().parent          # the fitted models to compare with are in this folder
FIGURES = HERE / "1Dof_general_model"
DELAY_S = fm.SOLUTIONS[HERE.name]["delay_s"]
FITTED_COLOR, GENERAL_COLOR = "black", "tab:red"


# ----------------------------------- Model -----------------------------------
def group_number(x, y):
    """Position in GROUPS of the group of a joint."""
    return next(i for i, belongs in enumerate(GROUPS.values()) if belongs(x, y))


def shape(x, y, constants):
    """(k1, knee, k2) of a joint with x cells on the left and y cells on the right. constants = a, b, m of each group."""
    a, b, *m = constants
    k1 = a * ((x + y) ** 2 - 0.5)
    return k1, b * y / (y + 0.5 * x), m[group_number(x, y)] * k1


def angle_from_force(force, k1, knee, k2):
    return np.where(force <= k1 * knee, force / k1, knee + (force - k1 * knee) / k2)


def force_from_angle(angle, k1, knee, k2):
    return k1 * np.minimum(angle, knee) + k2 * np.maximum(angle - knee, 0)


# ------------------------------------ Fit ------------------------------------
def load_joint(joint):
    """Measurements of a joint (mean force needed to reach 1, 2, 3, ... deg) and the model fitted on them."""
    movements = fm.load_movements("1Dof", joint)[""]
    positions = {n: fm.outbound(m, DELAY_S) for n, m in movements.items()}
    targets = np.arange(fm.ANGLE_STEP_DEG, max(angle.max() for angle, _ in positions.values()), fm.ANGLE_STEP_DEG)
    table = fm.reach_table(positions, targets)
    mean = fm.mean_of_reached(table)
    used = np.isfinite(mean)
    models = pd.read_csv(HERE / "model_coefficients.csv")
    zones = models[models["joint"] == joint]
    left, right = re.fullmatch(r"1Dof_L(\d+)_R(\d+)", joint).groups()
    return {"joint": joint, "x": int(left) / 10, "y": int(right) / 10, "table": table, "targets": targets,
            "angle": targets[used], "force": mean[used],
            "fitted_deg": np.append(zones["angle_from_deg"].iloc[0], zones["angle_to_deg"]),
            "fitted_N": np.append(0, zones["force_to_N"])}


def least_squares(residuals, start):
    """Parameters with the smallest sum of squared residuals (Levenberg-Marquardt, numerical derivatives)."""
    p, damping = np.array(start, dtype=float), 1e-3
    r = residuals(p)
    while damping < 1e8:
        step = 1e-6 * p
        slopes = np.column_stack([(residuals(p + move) - r) / size for move, size in zip(np.diag(step), step)])
        matrix = slopes.T @ slopes
        new_p = p - np.linalg.solve(matrix + damping * np.diag(np.diag(matrix) + 1e-12), slopes.T @ r)
        new_r = residuals(new_p)
        if new_r @ new_r < (1 - 1e-12) * (r @ r):
            p, r, damping = new_p, new_r, damping / 10
        else:
            damping *= 10
    return p


def angle_error(joint, parameters):
    """Predicted angle - measured angle, for the same force (deg)."""
    return angle_from_force(joint["force"], *parameters) - joint["angle"]


def fit_general(joints):
    """a, b and the m of each group, with the same weight for every joint. m = NaN for a group without any joint."""
    def residuals(constants):
        return np.concatenate([angle_error(j, shape(j["x"], j["y"], constants)) / np.sqrt(len(j["angle"])) for j in joints])
    constants = least_squares(residuals, [0.06, 60] + [3.0] * len(GROUPS))
    used = {group_number(j["x"], j["y"]) for j in joints}
    constants[2:] = [m if i in used else np.nan for i, m in enumerate(constants[2:])]
    return constants


def read_fitted(joint):
    """k1, knee and k2 read on the fitted model. Its knee is the first angle where the stiffness rises by more than 50 %."""
    angle, force = joint["fitted_deg"], joint["fitted_N"]
    stiffness = np.diff(force) / np.diff(angle)
    i = 1 + np.argmax(stiffness[1:] > 1.5 * stiffness[:-1])
    return force[i] / angle[i], angle[i], (force[-1] - force[i]) / (angle[-1] - angle[i])


def rms(values):
    return np.sqrt(np.mean(np.square(values)))


# ---------------------------------- Figures ----------------------------------
def name_of(x, y):
    return f"L{10 * x:02.0f}_R{10 * y:02.0f}"


def general_line(joint, constants):
    """(force, angle) of the general model, from 0 to the largest force measured."""
    parameters = shape(joint["x"], joint["y"], constants)
    force = np.unique([0, min(parameters[0] * parameters[1], joint["force"].max()), joint["force"].max()])
    return force, angle_from_force(force, *parameters)


def measured_handle(label):
    return Line2D([], [], ls="none", marker="o", ms=6, mfc="white", mec="tab:blue", mew=1.5, label=label)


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
        handles.append(Line2D([], [], color=color, lw=2, label=joint["joint"]))
    handles += [Line2D([], [], color="0.4", lw=2, label="solid: general model"),
                Line2D([], [], color="0.4", lw=1.5, ls="--", label="dashed: model fitted on each joint")]
    fm.finish(ax, f"{name} - general model vs fitted models")
    ax.legend(handles=handles, fontsize=9, loc="lower right")
    fig.tight_layout()
    fig.savefig(FIGURES / f"{name.replace(' ', '_')}_general_model.png", dpi=fm.FIGURE_DPI)
    plt.close(fig)


def draw_overview(joints, constants):
    """All the joints: one row per L, one column per R."""
    lefts, rights = sorted({j["x"] for j in joints}), sorted({j["y"] for j in joints})
    fig, axes = plt.subplots(len(lefts), len(rights), figsize=(4 * len(rights), 3.3 * len(lefts)), sharey=True, layout="constrained")
    for joint in joints:
        ax = axes[lefts.index(joint["x"]), rights.index(joint["y"])]
        fm.draw_measured(ax, joint["table"], joint["targets"], "tab:blue", "o")
        ax.plot(joint["fitted_N"], joint["fitted_deg"], color=FITTED_COLOR, lw=2, zorder=4)
        ax.plot(*general_line(joint, constants), color=GENERAL_COLOR, lw=2, zorder=5)
        fm.finish(ax, f"{name_of(joint['x'], joint['y'])} - {list(GROUPS)[group_number(joint['x'], joint['y'])]}")
        ax.label_outer(remove_inner_ticks=False)
        ax.tick_params(labelbottom=True)
        ax.set_xlim(left=0)
    axes[0, 0].set_ylim(0, 70)
    fig.suptitle("1Dof joints - general model vs fitted models", fontsize=12)
    fig.legend(handles=[measured_handle("measured, mean of the positions"),
                        Line2D([], [], color=FITTED_COLOR, lw=2, label="model fitted on each joint"),
                        Line2D([], [], color=GENERAL_COLOR, lw=2, label="general model")],
               fontsize=10, loc="outside lower center", ncol=3)
    fig.savefig(FIGURES / "overview_general_model.png", dpi=fm.FIGURE_DPI)
    plt.close(fig)


def draw_formulas(joints, constants):
    """The three parts of the general model (lines) and the same values read on the fitted models (points)."""
    fig, axes = plt.subplots(1, 3, figsize=(16, 5), layout="constrained")
    total, right = np.linspace(0.9, 3.6, 100), np.linspace(0.4, 2.1, 100)
    axes[0].plot(total, constants[0] * (total ** 2 - 0.5), color="0.3", lw=2)
    handles = []
    for i, x in enumerate(sorted({j["x"] for j in joints})):
        style = {"color": plt.cm.tab10.colors[i], "marker": fm.MARKERS[i], "ms": 8, "mfc": "white", "mew": 1.8}
        y = np.array([j["y"] for j in joints if j["x"] == x])
        k1, knee, k2 = np.array([read_fitted(j) for j in joints if j["x"] == x]).T
        axes[0].plot(x + y, k1, ls="none", **style)
        axes[1].plot(right, [shape(x, r, constants)[1] for r in right], color=style["color"], lw=2)
        axes[1].plot(y, knee, ls="none", **style)
        axes[2].plot(x + y, k2 / k1, ls="none", **style)
        handles.append(Line2D([], [], ls="none", label=f"L{10 * x:02.0f}, fitted models", **style))
    for i, name in enumerate(GROUPS):
        cells = [j["x"] + j["y"] for j in joints if group_number(j["x"], j["y"]) == i]
        axes[2].plot([min(cells) - 0.1, max(cells) + 0.1], [constants[2 + i]] * 2, color="0.3", lw=2)
        axes[2].annotate(name, (max(cells) + 0.1, constants[2 + i]), xytext=(0, 5), textcoords="offset points", ha="right",
                         fontsize=10, color="0.2")
    labels = [("cells on the left + right, x + y", "k1 (N/deg)", "Stiffness below the knee"),
              ("cells on the right, y", "knee (deg)", "Angle of the knee"),
              ("cells on the left + right, x + y", "k2 / k1", "Stiffness above the knee / below the knee")]
    for ax, (x_label, y_label, title) in zip(axes, labels):
        fm.finish(ax, title)
        ax.set_xlabel(x_label)
        ax.set_ylabel(y_label)
        ax.set_ylim(0, 1.12 * ax.get_ylim()[1])
    fig.legend(handles=[*handles, Line2D([], [], color="0.3", lw=2, label="lines: general model")], fontsize=10,
               loc="outside lower center", ncol=len(handles) + 1)
    fig.savefig(FIGURES / "formulas_general_model.png", dpi=fm.FIGURE_DPI)
    plt.close(fig)


def draw_new_joints(constants):
    """Predictions for the joints of NEW_JOINTS, up to 50 deg. Dashed above the knee: less certain."""
    fig, ax = plt.subplots(figsize=fm.FIGURE_SIZE)
    for i, (x, y) in enumerate(NEW_JOINTS):
        parameters, color = shape(x, y, constants), plt.cm.tab10.colors[i]
        knee = min(parameters[1], 50)
        ax.plot([0, force_from_angle(knee, *parameters)], [0, knee], color=color, lw=2, label=name_of(x, y))
        ax.plot(force_from_angle(np.array([knee, 50]), *parameters), [knee, 50], "--", color=color, lw=2)
    ax.plot([], [], "--", color="0.4", lw=2, label="dashed: above the knee, less certain")
    fm.finish(ax, "1Dof joints never measured - general model")
    ax.legend(fontsize=9, loc="lower right")
    fig.tight_layout()
    fig.savefig(FIGURES / "new_joints_general_model.png", dpi=fm.FIGURE_DPI)
    plt.close(fig)


# ----------------------------------- Main -----------------------------------
def describe(x, y, constants):
    """First columns of the CSV: the general model of a joint."""
    k1, knee, k2 = shape(x, y, constants)
    return {"joint": f"1Dof_{name_of(x, y)}", "x": x, "y": y, "group": list(GROUPS)[group_number(x, y)],
            "k1_N_per_deg": k1, "knee_deg": knee, "knee_N": k1 * knee, "k2_N_per_deg": k2}


def compare(joint, constants, constants_without):
    """Other columns, for a measured joint: its fitted model, and the errors against the measurements."""
    k1, knee, k2 = read_fitted(joint)
    fitted_error = np.interp(joint["force"], joint["fitted_N"], joint["fitted_deg"]) - joint["angle"]
    parameters = shape(joint["x"], joint["y"], constants)
    error = angle_error(joint, parameters)
    largest = np.abs(error).argmax()
    last_force = force_from_angle(joint["angle"][-1], *parameters)
    return {"fitted_k1_N_per_deg": k1, "fitted_knee_deg": knee, "fitted_k2_N_per_deg": k2,
            "measured_up_to_deg": joint["angle"][-1], "measured_up_to_N": joint["force"][-1],
            "fitted_rms_error_deg": rms(fitted_error), "general_rms_error_deg": rms(error),
            "general_max_error_deg": error[largest], "general_max_error_at_N": joint["force"][largest],
            "general_force_error_at_last_angle_percent": 100 * (last_force / joint["force"][-1] - 1),
            "without_this_joint_rms_error_deg": rms(angle_error(joint, shape(joint["x"], joint["y"], constants_without)))}


def main():
    FIGURES.mkdir(exist_ok=True)
    joints = [load_joint(folder.name) for folder in sorted((fm.ANALYSIS_DIR / fm.RAW_FOLDERS["1Dof"]).iterdir())]
    constants = fm.rounded(fit_general(joints), 3)             # the published values: the errors and figures use them
    print("a, b, m of each group:", constants)

    rows = []
    for joint in joints:
        without = fit_general([j for j in joints if j is not joint])
        rows.append({**describe(joint["x"], joint["y"], constants), **compare(joint, constants, without)})
        draw_joint(joint, constants, without)
    table = pd.DataFrame(rows + [describe(x, y, constants) for x, y in NEW_JOINTS])
    table.round(4).to_csv(HERE / "general_model_1Dof.csv", index=False)
    print(table.round(3).to_string())
    for column in ("fitted_rms_error_deg", "general_rms_error_deg", "without_this_joint_rms_error_deg"):
        print(f"RMS of the joints, {column}: {rms(table[column].dropna()):.2f} deg")
    for cells in (3, 2.5):                                     # are large joints well predicted from small ones?
        constants_small = fit_general([j for j in joints if j["x"] + j["y"] < cells])
        errors = {j["joint"]: rms(angle_error(j, shape(j["x"], j["y"], constants_small))) for j in joints if j["x"] + j["y"] >= cells}
        print(f"joints with x + y >= {cells}, predicted from the smaller ones: {rms(list(errors.values())):.2f} deg",
              {joint: round(float(error), 1) for joint, error in errors.items()})

    by_name = {j["joint"]: j for j in joints}
    for name, block in fm.read_comparisons():
        if all(j in by_name for j in block):
            draw_comparison(name, [by_name[j] for j in block], constants)
    draw_overview(joints, constants)
    draw_formulas(joints, constants)
    draw_new_joints(constants)


if __name__ == "__main__":
    main()
