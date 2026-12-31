"""
Mathematical models "angle vs force" of the joints, fitted on the results of the analysis folder.

    python analysis/mathematical_models/fit_models.py        (needs numpy, pandas, matplotlib)

Three solutions are fitted (SOLUTIONS below), each in its own folder of analysis/, with the same file names:
    mathematical_models_no_correction    linear zones, on the data of the analysis (first solution)
    mathematical_models                  linear zones, after correcting a delay of the force (the models to use)
    mathematical_models_polynomial       polynomial, on the data of the analysis

Linear zones: a broken line of up to MAX_ZONES straight zones joined end to end, one stiffness (N/deg) per zone.
    1-DOF joints: no force up to a start angle, then the zones.   2-DOF joints: the first zone starts at 0 deg.
Polynomial: F = a1*angle + a2*angle^2 + ... up to POLYNOMIAL_DEGREE (0 N at 0 deg).
All the models describe the OUTBOUND movement (string pulling), with the 1st Dof not pulled for the 2nd Dof models.
    2nd Dof: one model for both sides of a symmetric joint (Cxx), one per side of an asymmetric one (CLxx_CRxx).

Written in each folder: model_coefficients.csv, and the figures model vs measurements (one per joint, and one per
comparison of comparison.txt). The models are described in the .md file of each folder, which this script does not change.
"""
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np
import pandas as pd

# ============================ SETTINGS TO EDIT ============================
# One entry per solution, named after its folder in analysis/.
#   form:    "linear zones" or "polynomial"
#   delay_s: delay of the force values compared with the angle, to correct (s). 0 = data of the analysis unchanged
#            mathematical_models: 0.25 s is final for the 1-DOF joints, do not change it
#   late:    optional, True = also correct the pulls of LATE_PULLS
#   title:   end of the title of the figures
#   name:    name of the model in the legends
#   first:   optional, to also draw the first solution (dashed) in the figure of each joint: its name in the legend
SOLUTIONS = {
    "mathematical_models_no_correction": {"form": "linear zones", "delay_s": 0.0, "title": "model vs measurements", "name": "model"},
    "mathematical_models": {"form": "linear zones", "delay_s": 0.25, "late": True, "title": "model vs measurements", "name": "model"},
    "mathematical_models_polynomial": {"form": "polynomial", "delay_s": 0.0,
                                       "title": "polynomial vs measurements", "name": "polynomial",
                                       "first": "model with linear zones"},
}
# Pulls matched with the wrong moment of the video: the offset found by the synchronization is 0.2 to 0.6 s too long (the string
# relaxes before the joint comes back). To correct them, the usual offset of the run is used instead. Positions of each joint:
LATE_PULLS = {"2Dof_PLA_CL20_CR40_2ndDof": [13, 15, 17, 19], "2Dof_PLA_CL25_CR35_2ndDof": [11, 13, 15]}
POLYNOMIAL_DEGREE = 5
MAX_ZONES = 3                  # largest number of straight zones in a model
MAX_RMS_ERROR = 0.025          # the model with the fewest zones is kept if its RMS error and its largest error are
MAX_ERROR = 0.05               #   below these fractions of the largest force (otherwise: MAX_ZONES zones)
ANGLE_STEP_DEG = 1.0           # the fit uses the mean force needed to reach 1, 2, 3, ... deg
MAX_START_ANGLE_DEG = 3.0      # 1-DOF joints: largest start angle allowed
MIN_ZONE_DEG = 2.0             # smallest width of a zone

FIGURE_SIZE = (8, 5)
FIGURE_DPI = 150
PLOT_STEP_DEG = 2              # measured points drawn every 2 deg, as in the figures of the analysis folder
# ==========================================================================

ANALYSIS_DIR = Path(__file__).resolve().parent.parent
COMPARISONS = ANALYSIS_DIR.parent / "comparison.txt"
RAW_FOLDERS = {"1Dof": "1Dof_raw", "2Dof_1stDof": "2Dof_1stDof_raw", "2Dof_2ndDof": "2Dof_2ndDof_raw"}
SIDES = {"positive": (1, 1), "negative": (3, -1)}     # side: (load cell that pulls, sign of the motor 2 target and angle)
SIDE_STYLE = {"": ("tab:blue", "o"), "positive": ("tab:blue", "o"), "negative": ("tab:red", "s")}
MARKERS = ["o", "s", "^", "D", "v"]
FORCE_LABEL, ANGLE_LABEL = "string force F_T (N)", "joint angle (deg)"


# ------------------------------ Measurements ------------------------------
def load_movements(family, joint):
    """{side: {position: (time, angle, force, time when the motor stops)}}; side = "" when there is only one."""
    f = pd.read_csv(ANALYSIS_DIR / RAW_FOLDERS[family] / joint / "force_angle_converted.csv")
    f = f.sort_values(["position_number", "time_s"], kind="stable").dropna(subset=["angle_deg"])
    movements = {}
    for side in (SIDES if family == "2Dof_2ndDof" else [""]):
        g, sign = f, 1
        if side:
            cell, sign = SIDES[side]
            g = f[(f["motor1_target_deg"] == 0) & (np.sign(f["motor2_target_deg"]) == sign) & (f["load_cell"] == cell)]
        movements[side] = {}
        for position, p in g.groupby("position_number"):
            time = p["time_s"].to_numpy()
            stopped = p["motor_stopped"].astype(str).str.lower().to_numpy() == "true"
            stop_time = time[stopped][0] if stopped.any() else np.inf
            movements[side][position] = time, sign * p["angle_deg"].to_numpy(), p["string_force_FT_N"].to_numpy(), stop_time
    return movements


def correct_late_pulls(family, joint, movements):
    """Same movements, but the angles of LATE_PULLS are read in the video with the usual offset of the run (median)."""
    if joint not in LATE_PULLS:
        return movements
    folder = ANALYSIS_DIR / RAW_FOLDERS[family] / joint
    sync, video = pd.read_csv(folder / "sync_summary.csv"), pd.read_csv(folder / "joint_angles.csv").query("tracking_ok")
    offset = sync.loc[sync["method"] == "detected", "offset_s"].median()
    corrected = {side: dict(positions) for side, positions in movements.items()}
    for side, positions in corrected.items():
        for position in set(positions) & set(LATE_PULLS[joint]):
            time, _, force, stop_time = positions[position]
            frames = video[video["position_number"] == position]
            angle = SIDES[side][1] * np.interp(time + offset, frames["video_time_s"], frames["angle_deg"])
            positions[position] = time, angle, force, stop_time
    return corrected


def outbound(movement, delay_s):
    """(angle, force) while the string is pulled. The force value of the time t goes with the angle at t - delay_s."""
    time, angle, force, stop_time = movement
    pulling = time - delay_s < stop_time                           # before the first value with the motor stopped
    return np.interp(time - delay_s, time, angle)[pulling], force[pulling]


def force_to_reach(angle, force, targets):
    """Force at the first crossing of each target angle, interpolated (same as in the notebooks). NaN = not reached."""
    first = np.searchsorted(np.maximum.accumulate(angle), targets)
    result = np.full(len(targets), np.nan)
    for j, (i, target) in enumerate(zip(first, targets)):
        if i == 0:
            result[j] = force[0]
        elif i < len(angle):
            result[j] = force[i - 1] + (target - angle[i - 1]) * (force[i] - force[i - 1]) / (angle[i] - angle[i - 1])
    return result


def reach_table(positions, targets):
    """One row per position, one column per target angle."""
    return np.array([force_to_reach(angle, force, targets) for angle, force in positions.values()])


def mean_of_reached(table):
    """Mean of each column without the NaN (NaN if the whole column is NaN)."""
    count = np.isfinite(table).sum(axis=0)
    return np.where(count > 0, np.nansum(table, axis=0) / np.maximum(count, 1), np.nan)


# ----------------------------------- Models -----------------------------------
def model_force(model, angle):
    if "coefficients" in model:
        return np.polyval([*model["coefficients"][::-1], 0], angle)
    return np.interp(angle, model["nodes_deg"], model["nodes_N"])


def model_line(model):
    """(force, angle) of the line to draw."""
    angle = np.linspace(0, model["nodes_deg"][-1], 300) if "coefficients" in model else model["nodes_deg"]
    return model_force(model, angle), angle


def rounded(values, digits):
    """The published coefficients: the errors and the figures are made with them."""
    return np.array([float(f"{v:.{digits}g}") for v in values])


def fit_polynomial(angle, force):
    """a1, a2, ... of F = a1*angle + a2*angle^2 + ..., by least squares on the force."""
    powers = np.arange(1, POLYNOMIAL_DEGREE + 1)
    scaled = (angle[:, None] / angle[-1]) ** powers                # between 0 and 1: more precise
    coefficients = np.linalg.lstsq(scaled, force, rcond=None)[0] / angle[-1] ** powers
    return {"coefficients": rounded(coefficients, 6), "nodes_deg": np.array([0, angle[-1]])}


def solve_stiffness(angle, force, starts):
    """Best stiffness of each zone for many candidates at once. starts[c] = angles where the zones of candidate c start."""
    ends = np.column_stack([starts[:, 1:], np.full(len(starts), np.inf)])
    travel = np.clip(angle[None, :, None] - starts[:, None, :], 0, (ends - starts)[:, None, :])   # deg done in each zone
    a = np.einsum("cni,cnj->cij", travel, travel) + 1e-9 * np.eye(starts.shape[1])
    b = np.einsum("cni,n->ci", travel, force)
    stiffness = np.linalg.solve(a, b[..., None])[..., 0]
    error = ((np.einsum("cni,ci->cn", travel, stiffness) - force) ** 2).sum(axis=1)
    return stiffness, np.where((stiffness > 0).all(axis=1), error, np.inf)


def fit_zones(angle, force, n_zones, free_start):
    """Least squares on the force. The zone limits are searched on a 1 deg grid, then refined to 0.1 deg."""
    first = np.arange(0, MAX_START_ANGLE_DEG + 0.01, 0.5) if free_start else np.zeros(1)
    inner = np.arange(MIN_ZONE_DEG, angle[-1] - MIN_ZONE_DEG + 0.01, 1.0)

    def allowed(c):
        c = np.unique(c.round(3), axis=0)
        ok = (c[:, 0] >= 0) & (c[:, 0] <= first[-1]) & (c[:, -1] <= angle[-1] - MIN_ZONE_DEG)
        return c[ok & (np.diff(c, axis=1) >= MIN_ZONE_DEG - 1e-6).all(axis=1)]

    candidates = allowed(np.stack(np.meshgrid(first, *[inner] * (n_zones - 1), indexing="ij"), -1).reshape(-1, n_zones))
    for step in (1.0, 0.5, 0.5, 0.1, 0.1, 0.1, 0.1):
        stiffness, error = solve_stiffness(angle, force, candidates)
        best = np.argsort(error)[:8]                               # several starting points: avoids a local minimum
        result = candidates[best[0]], stiffness[best[0]]
        moves = np.arange(-2, 3) * step
        moves = np.stack(np.meshgrid(moves if free_start else [0.0], *[moves] * (n_zones - 1), indexing="ij"), -1)
        candidates = allowed((candidates[best][:, None] + moves.reshape(1, -1, n_zones)).reshape(-1, n_zones))
    return result


def fit_linear_zones(angle, force, free_start):
    """Model with the fewest zones that is close enough to the measurements."""
    for n_zones in range(1, MAX_ZONES + 1):
        starts, stiffness = fit_zones(angle, force, n_zones, free_start)
        stiffness = rounded(stiffness, 3)
        nodes = np.append(starts.round(1), angle[-1])
        model = {"nodes_deg": nodes, "nodes_N": np.append(0, np.cumsum(stiffness * np.diff(nodes))), "stiffness": stiffness}
        error = model_force(model, angle) - force
        if np.sqrt(np.mean(error ** 2)) <= MAX_RMS_ERROR * force.max() and np.abs(error).max() <= MAX_ERROR * force.max():
            break
    return model


def fit_model(form, family, joint, side, tables, targets):
    """Fit on the mean force to reach each angle. tables: one reach_table per side to describe (they count the same)."""
    mean = mean_of_reached(np.array([mean_of_reached(t) for t in tables]))
    used = np.isfinite(mean)
    angle, force = targets[used], mean[used]
    if form == "polynomial":
        model = fit_polynomial(angle, force)
    else:
        model = fit_linear_zones(angle, force, free_start=family == "1Dof")
    error = model_force(model, angle) - force
    return {**model, "family": family, "joint": joint, "side": side, "max_force_N": force.max(),
            "rms_error_N": np.sqrt(np.mean(error ** 2)), "max_error_N": np.abs(error).max(),
            "max_error_at_deg": angle[np.abs(error).argmax()],
            "r2": 1 - np.sum(error ** 2) / np.sum((force - force.mean()) ** 2)}


# --------------------------------- Figures ---------------------------------
def finish(ax, title):
    ax.set_xlabel(FORCE_LABEL)
    ax.set_ylabel(ANGLE_LABEL)
    ax.set_title(title, fontsize=11)
    ax.grid(alpha=0.3)


def draw_measured(ax, table, targets, color, marker):
    """Mean force to reach each angle, with the min to max of the positions."""
    shown = (targets % PLOT_STEP_DEG == 0) & np.isfinite(table).any(axis=0)
    t, y = table[:, shown], targets[shown]
    mean = mean_of_reached(t)
    ax.errorbar(mean, y, xerr=[mean - np.nanmin(t, axis=0), np.nanmax(t, axis=0) - mean], fmt="none", ecolor=color,
                elinewidth=1, capsize=2.5, alpha=0.5, zorder=2)
    ax.plot(mean, y, ls="none", marker=marker, ms=6, mfc="white", mec=color, mew=1.5, zorder=3)


def draw_joint(folder, r, first_models):
    """One joint. first_models: models of the first solution, drawn dashed ([] = not drawn)."""
    models, name = r["models"], SOLUTIONS[folder]["name"]
    left_label = (-22, 22) if first_models else (-14, 12)          # further from the line if there are dashed lines
    fig, ax = plt.subplots(figsize=FIGURE_SIZE)
    handles = []
    for side, positions in r["data"].items():
        color, marker = SIDE_STYLE[side]
        for angle, force in positions.values():
            ax.plot(force, angle, ".", ms=5, color=color, alpha=0.35, mew=0, zorder=1)
        draw_measured(ax, r["tables"][side], r["targets"], color, marker)
        handles.append(Line2D([], [], ls="none", marker=marker, ms=6, mfc="white", mec=color, mew=1.5,
                              label=f"measured, {side} side" if side else "measured, mean of the positions"))
    handles.append(Line2D([], [], ls="none", marker=".", ms=6, color="0.5", mew=0, label="all the outbound values"))
    for model in models:
        color = SIDE_STYLE[model["side"]][0] if model["side"] in SIDES else "black"
        ax.plot(*model_line(model), "-", color=color, lw=2, zorder=4, solid_joinstyle="round")
        if "stiffness" in model:
            ax.plot(model["nodes_N"], model["nodes_deg"], "|", color=color, ms=11, mew=2, zorder=5)
        others = [m for m in models if m is not model]
        for i, k in enumerate(model.get("stiffness", [])):
            middle = np.mean(model["nodes_N"][i:i + 2]), np.mean(model["nodes_deg"][i:i + 2])
            left = any(middle[0] < model_force(m, middle[1]) for m in others)      # label on the free side of the line
            ax.annotate(f"{k:#.3g} N/deg", middle, xytext=left_label if left else (16, -16), textcoords="offset points",
                        fontsize=9, color="0.2", ha="right" if left else "left", va="center", zorder=6)
        described = {"": "", "both": ", both sides"}.get(model["side"], f", {model['side']} side")
        handles.append(Line2D([], [], color=color, lw=2, label=name + described))
    for model in first_models:
        color = SIDE_STYLE[model["side"]][0] if model["side"] in SIDES else "0.5"
        ax.plot(*model_line(model), "--", color=color, lw=1.3, zorder=3.5)
    if first_models:
        handles.append(Line2D([], [], color="0.5", ls="--", lw=1.3, label=SOLUTIONS[folder]["first"]))
    if len(models) > 1 and "stiffness" in models[0]:               # room for the labels on the left
        ax.set_xlim(left=-0.17 * ax.get_xlim()[1])
    finish(ax, f"{r['joint']} - {SOLUTIONS[folder]['title']}")
    ax.legend(handles=handles, fontsize=9, loc="lower right")
    fig.tight_layout()
    fig.savefig(ANALYSIS_DIR / folder / r["family"] / f"{r['joint']}_model.png", dpi=FIGURE_DPI)
    plt.close(fig)


def draw_comparison(task):
    """One comparison of comparison.txt: points = measured, lines = models."""
    folder, name, results = task
    family, title = results[0]["family"], f"{name} - {SOLUTIONS[folder]['title']}"
    sides = ["negative", "positive"] if family == "2Dof_2ndDof" else [""]
    fig, axes = plt.subplots(1, len(sides), figsize=(FIGURE_SIZE[0] * (1 if len(sides) == 1 else 1.5), FIGURE_SIZE[1]),
                             squeeze=False, sharex=True, sharey=True, layout="constrained")
    for ax, side in zip(axes[0], sides):
        for i, r in enumerate(results):
            color, marker = plt.cm.tab10.colors[i], MARKERS[i]
            draw_measured(ax, r["tables"][side], r["targets"], color, marker)
            model = next(m for m in r["models"] if m["side"] in (side, "both"))
            ax.plot(*model_line(model), "-", color=color, lw=2, zorder=4)
        finish(ax, f"{side} side" if side else title)
    handles = [Line2D([], [], color=plt.cm.tab10.colors[i], marker=MARKERS[i], ms=6, mfc="white", mew=1.5, lw=2,
                      label=re.sub(r"^2Dof_|_(1st|2nd)Dof$", "", r["joint"])) for i, r in enumerate(results)]
    handles += [Line2D([], [], ls="none", marker="o", ms=6, mfc="white", mec="0.4", mew=1.5, label="points: measured"),
                Line2D([], [], color="0.4", lw=2, label=f"lines: {SOLUTIONS[folder]['name']}")]
    if side:
        fig.suptitle(title, fontsize=11)
        axes[0, 1].set_ylabel("")
        fig.legend(handles=handles, fontsize=9, loc="outside lower center", ncol=len(handles))
        axes[0, 0].set_ylabel("|joint angle| (deg)")
    else:
        axes[0, 0].legend(handles=handles, fontsize=9, loc="lower right")
    file_name = re.sub(r"[^A-Za-z0-9_-]+", "_", name).strip("_")
    fig.savefig(ANALYSIS_DIR / folder / family / f"{file_name}_model.png", dpi=FIGURE_DPI)
    plt.close(fig)


# ----------------------------------- Main -----------------------------------
def process_joint(task):
    """Loads, fits and draws one joint, for all the solutions: {folder: results}."""
    family, joint = task
    movements = load_movements(family, joint)
    results = {}
    for folder, solution in SOLUTIONS.items():
        chosen = correct_late_pulls(family, joint, movements) if solution.get("late") else movements
        data = {side: {n: outbound(m, solution["delay_s"]) for n, m in positions.items()} for side, positions in chosen.items()}
        largest = max(angle.max() for positions in data.values() for angle, _ in positions.values())
        targets = np.arange(ANGLE_STEP_DEG, largest, ANGLE_STEP_DEG)
        tables = {side: reach_table(positions, targets) for side, positions in data.items()}
        if family == "2Dof_2ndDof" and "_CL" not in joint:         # symmetric joint: one model for both sides
            models = [fit_model(solution["form"], family, joint, "both", list(tables.values()), targets)]
        else:
            models = [fit_model(solution["form"], family, joint, side, [table], targets) for side, table in tables.items()]
        first_models = next(iter(results.values()))["models"] if "first" in solution else []
        results[folder] = {"family": family, "joint": joint, "data": data, "tables": tables, "targets": targets, "models": models}
        draw_joint(folder, results[folder], first_models)
    return results


def write_coefficients(folder, models):
    """model_coefficients.csv: one row per zone (linear zones) or per model (polynomial)."""
    rows = []
    for m in models:
        name = {"family": m["family"], "joint": m["joint"], "side": m["side"] or "-"}
        errors = {"model_rms_error_N": m["rms_error_N"], "model_max_error_N": m["max_error_N"],
                  "model_max_error_at_deg": m["max_error_at_deg"], "model_r2": m["r2"]}
        if "coefficients" in m:
            last = m["nodes_deg"][-1]
            rows.append({**name, "angle_to_deg": last, "force_to_N": model_force(m, last),
                         **{f"a{i + 1}": a for i, a in enumerate(m["coefficients"])}, **errors})
            text = f"up to {last:g} deg  coefficients {m['coefficients']}"
        else:
            for i, k in enumerate(m["stiffness"]):
                rows.append({**name, "zone": i + 1, "angle_from_deg": m["nodes_deg"][i], "angle_to_deg": m["nodes_deg"][i + 1],
                             "force_from_N": m["nodes_N"][i], "force_to_N": m["nodes_N"][i + 1], "stiffness_N_per_deg": k, **errors})
            text = f"nodes (deg) {m['nodes_deg']}  stiffness {m['stiffness']}"
        print(f"{m['joint']:32s} {m['side']:9s} {text}  RMS {m['rms_error_N']:.2f} N, max {m['max_error_N']:.2f} N = "
              f"{100 * m['max_error_N'] / m['max_force_N']:.1f} %")
    table = pd.DataFrame(rows)
    table = table.round({c: 4 for c in table if not re.fullmatch(r"a\d+", c)})
    table.to_csv(ANALYSIS_DIR / folder / "model_coefficients.csv", index=False)


def read_comparisons():
    """[(title, [joints])] from comparison.txt."""
    blocks = []
    for line in COMPARISONS.read_text(encoding="utf-8").splitlines():
        if line.startswith("#"):
            blocks.append((line.lstrip("# ").strip().replace("Assymetric", "Asymmetric"), []))
        elif line.strip():
            blocks[-1][1].append(line.strip())
    return blocks


def main():
    tasks = [(family, folder.name) for family, raw in RAW_FOLDERS.items() for folder in sorted((ANALYSIS_DIR / raw).iterdir())]
    for folder in SOLUTIONS:
        for family in RAW_FOLDERS:
            (ANALYSIS_DIR / folder / family).mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(max_workers=8) as pool:
        joints = {joint: r for (_, joint), r in zip(tasks, pool.map(process_joint, tasks))}
        list(pool.map(draw_comparison, [(folder, name, [joints[j][folder] for j in block])
                                        for folder in SOLUTIONS for name, block in read_comparisons()]))
    for folder in SOLUTIONS:
        print(f"\n=== {folder}")
        write_coefficients(folder, [m for r in joints.values() for m in r[folder]["models"]])


if __name__ == "__main__":
    main()
