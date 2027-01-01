"""
Sync plots of the 1Dof joints with the force in the tendon instead of the raw value of the load cell.

    python analysis/1Dof_raw_converted/convert_sync_plots.py        (needs numpy, pandas, matplotlib; about 15 s)

Same data and same file names as the plots of analysis/1Dof_raw (<joint>/sync_position_N.png), with both curves on one graph:
tendon force on the left axis, bending angle on the right axis. The raw value is converted as in results_analysis.ipynb:
    F_L = raw / LOAD_CELL_CONVERSION / 1000 * GRAVITY        force on the load cell (N)
    F_T = F_L / (2 cos(STRING_ANGLE_DEG))                    force in the tendon (N)
The time is the one of the original plots: the 0.25 s delay of the force used for the models is not corrected here.

Read in analysis/1Dof_raw/<joint>/: force_test.csv, joint_angles.csv and sync_summary.csv.
"""
from multiprocessing import Pool
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from matplotlib.patheffects import withStroke
from matplotlib.ticker import MaxNLocator

HERE = Path(__file__).resolve().parent

# ============================ SETTINGS TO EDIT ============================
JOINTS = []                         # e.g. ["1Dof_L10_R15"]; empty = all the joints
RAW_DIR = HERE.parent / "1Dof_raw"
OUTPUT_DIR = HERE
PROCESSES = 6                       # joints drawn at the same time

LOAD_CELL_CONVERSION = -700.0       # raw value per gram
GRAVITY = 9.81                      # m/s^2
STRING_ANGLE_DEG = 80.0             # angle of the string on each side of the load cell

FORCE_COLOR, ANGLE_COLOR = "#dc3c3d", "#257de0"
FIGURE_SIZE, DPI = (6.4, 3.7), 200
# ==========================================================================

# Pulls whose original plot uses all the video frames, also those with tracking_ok = False (corrected on 2026-12-30)
ALL_FRAMES = {("1Dof_L15_R05", 14), ("1Dof_L15_R05", 15)}

# Layout. The heights are parts of the height of the graph, the widths parts of its width.
HOLD_COLOR, GRID_COLOR, AXIS_COLOR, TEXT_COLOR = "#f0f0f0", "#e2e2e2", "#666666", "#1a1a1a"
MARGIN_S = 0.25                                 # time shown before and after the recording of the force
PULL_MIN_WIDTH, RETURN_MIN_WIDTH = 0.085, 0.125     # room for the names of these phases in the short pulls
ANGLE_HEIGHTS = np.linspace(0.79, 0.865, 9)     # possible heights of the largest angle
FORCE_HEIGHT, MAX_FORCE_HEIGHT = 0.66, 0.70     # wanted and largest height of the largest force
LABEL_ROOM = 0.115                              # room for the label of the largest force, below the angle
TICK_STEPS = {1: 0, 2: 0, 5: 0, 2.5: 0.03, 4: 0.03, 1.5: 0.05, 3: 0.05, 6: 0.06, 8: 0.06}    # step: penalty

plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman"], "font.size": 12, "axes.labelsize": 13,
                     "xtick.labelsize": 12, "ytick.labelsize": 12})


def tendon_force(raw):
    """Force in the tendon (N) from the raw value of the load cell."""
    load_cell_force = np.asarray(raw, float) / LOAD_CELL_CONVERSION / 1000 * GRAVITY
    return load_cell_force / (2 * np.cos(np.radians(STRING_ANGLE_DEG)))


# --------------------------------- Scales ---------------------------------
def possible_steps(largest):
    power = np.floor(np.log10(largest))
    return [(step * 10.0 ** k, penalty) for k in (power - 2, power - 1, power) for step, penalty in TICK_STEPS.items()]


def choose_scales(largest_angle, hold_angle, largest_force):
    """Top and tick step of both axes, and number of ticks. Both axes have the same zero and share the grid lines. The force stays
    below the angle, with enough room for its label."""
    best = None
    for angle_step, angle_penalty in possible_steps(largest_angle):
        for height in ANGLE_HEIGHTS:
            angle_top = largest_angle / height
            ticks = int(np.floor(angle_top * 0.90 / angle_step + 1e-9))         # no tick behind the names of the phases
            if not 3 <= ticks <= 5:
                continue
            for force_step, force_penalty in possible_steps(largest_force):
                force_top = angle_top / angle_step * force_step
                force_height = largest_force / force_top
                if not 0.4 <= force_height <= max(0.45, min(MAX_FORCE_HEIGHT, hold_angle / angle_top - LABEL_ROOM)):
                    continue
                cost = (abs(force_height - FORCE_HEIGHT) + angle_penalty + force_penalty + (0.02 if ticks == 3 else 0)
                        + 0.2 * abs(height - 0.84))
                if best is None or cost < best[0]:
                    best = (cost, angle_top, angle_step, force_top, force_step, ticks)
    return best[1:]


def tick_labels(step, ticks):
    decimals = next(d for d in range(5) if abs(round(step, d) - step) < 1e-9)
    return [f"{k * step:.{decimals}f}" if k else "0" for k in range(ticks + 1)]


def force_label(force):
    return f"{force:.1f} N" if force >= 0.95 else f"{force:.2f} N"


# ---------------------------------- Plot ----------------------------------
def draw_pull(time, force, stopped, return_time, angle_time, angle, path):
    """time, force, stopped: values of the load cell. return_time: start of the return. angle_time, angle: video frames."""
    first, last = np.flatnonzero(stopped)[[0, -1]]                  # first and last values with the motor stopped
    hold_start = (time[first - 1] + time[first]) / 2
    hold_end = return_time if np.isfinite(return_time) else (time[last] + time[last + 1]) / 2

    # Time axis, wider for the short pulls. The video starts before the force: what is not shown is removed.
    left, right = -MARGIN_S, max(time.max(), angle_time.max()) + MARGIN_S
    for _ in range(3):
        left = min(left, hold_start - PULL_MIN_WIDTH * (right - left))
        right = max(right, hold_end + RETURN_MIN_WIDTH * (right - left))
    left = max(left, angle_time.min())
    shown = angle_time >= left
    angle = np.r_[np.interp(left, angle_time, angle), angle[shown]]
    angle_time = np.r_[left, angle_time[shown]]

    hold_angle = np.percentile(angle[(angle_time > hold_start) & (angle_time < hold_end - 0.5)], 2)
    angle_top, angle_step, force_top, force_step, ticks = choose_scales(angle.max(), hold_angle, force.max())
    bottom = min(angle.min() / angle_top, force.min() / force_top)
    bottom = 0.0 if bottom > -0.01 else bottom - 0.02               # 0, or lower if a curve goes clearly below 0

    fig, force_ax = plt.subplots(figsize=FIGURE_SIZE, dpi=DPI)
    angle_ax = force_ax.twinx()
    force_ax.set_zorder(angle_ax.get_zorder() + 1)                  # the force is drawn over the angle
    force_ax.patch.set_visible(False)
    angle_ax.axvspan(hold_start, hold_end, color=HOLD_COLOR, lw=0, zorder=0)
    for k in range(1 if bottom == 0 else 0, ticks + 1):
        angle_ax.axhline(k * angle_step, color=GRID_COLOR, lw=0.8, zorder=0.5)
    angle_line, = angle_ax.plot(angle_time, angle, "-", color=ANGLE_COLOR, lw=2, solid_capstyle="butt", clip_on=False, zorder=2,
                                label="Bending angle")
    force_line, = force_ax.plot(time, force, "-o", color=FORCE_COLOR, lw=1.8, ms=3.6, mew=0, clip_on=False, zorder=3,
                                label="Tendon force")

    force_ax.set_xlim(left, right)
    force_ax.xaxis.set_major_locator(MaxNLocator(nbins=9, steps=[1, 2, 5, 10], integer=True))
    force_ax.set_xlabel("Time (s)", color=TEXT_COLOR)
    for ax, top, step, label, color in ((force_ax, force_top, force_step, "Tendon force (N)", FORCE_COLOR),
                                        (angle_ax, angle_top, angle_step, "Bending angle (°)", ANGLE_COLOR)):
        ax.set_ylim(bottom * top, top)
        ax.set_yticks([k * step for k in range(ticks + 1)], tick_labels(step, ticks))
        ax.set_ylabel(label, color=color)
        ax.tick_params(color=AXIS_COLOR, labelcolor=AXIS_COLOR, length=4)
        ax.tick_params(axis="y", labelcolor=color)
        ax.spines["top"].set_visible(False)
        for side in ("left", "right", "bottom"):
            ax.spines[side].set_color(AXIS_COLOR)
    force_ax.spines["right"].set_visible(False)
    angle_ax.spines["left"].set_visible(False)
    fig.tight_layout(pad=0.6)

    # Names of the phases, largest force, force at the end of the hold
    for name, start, end in (("Pull", left, hold_start), ("Hold (15 s)", hold_start, hold_end), ("Return", hold_end, right)):
        force_ax.text((start + end) / 2, 0.985, name, transform=force_ax.get_xaxis_transform(), ha="center", va="top",
                      color=TEXT_COLOR, fontsize=12.5)
    style = dict(textcoords="offset points", va="bottom", color=TEXT_COLOR, fontsize=12.5, zorder=5,
                 path_effects=[withStroke(linewidth=3, foreground=HOLD_COLOR)])
    force_ax.annotate(force_label(force.max()), (hold_start, force.max()), (4, 2.5), ha="left", **style)
    force_ax.annotate(force_label(force[last]), (hold_end, force[last]), (-4, 4), ha="right", **style)
    angle_ax.legend(handles=[force_line, angle_line], loc="lower center", bbox_to_anchor=((hold_start + hold_end) / 2, 0.03),
                    bbox_transform=angle_ax.get_xaxis_transform(), frameon=False, fontsize=11.5, labelcolor=TEXT_COLOR,
                    handlelength=1.8, borderaxespad=0, labelspacing=0.3)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path)
    plt.close(fig)


def draw_joint(folder):
    """All the pulls of one joint."""
    forces = pd.read_csv(folder / "force_test.csv")
    angles = pd.read_csv(folder / "joint_angles.csv")
    sync = pd.read_csv(folder / "sync_summary.csv").set_index("position_number")
    for position, pull in forces.groupby("position_number"):
        video = angles[angles["position_number"] == position]
        if (folder.name, position) not in ALL_FRAMES:
            video = video[video["tracking_ok"]]
        draw_pull(pull["time_s"].to_numpy(), tendon_force(pull["raw_value"]), pull["motor_stopped"].to_numpy(bool),
                  sync.loc[position, "force_event_time_s"],
                  video["video_time_s"].to_numpy() - sync.loc[position, "offset_s"], video["angle_deg"].to_numpy(),
                  OUTPUT_DIR / folder.name / f"sync_position_{position}.png")
    return folder.name, forces["position_number"].nunique()


if __name__ == "__main__":
    folders = [RAW_DIR / joint for joint in JOINTS] or sorted(RAW_DIR.glob("1Dof_*"))
    with Pool(min(PROCESSES, len(folders))) as pool:
        for joint, plots in pool.imap(draw_joint, folders):
            print(f"{joint}: {plots} plots")
