"""
2nd Dof of the 2Dof joints while the 1st direction is pulled too, and out-of-plane angle found from the force only: comparison of the
tests with the two general models. The models are not changed.

    python "analysis/mathematical_models/non linear comparison/non_linear_comparison.py"        (needs numpy, pandas, matplotlib)

Three joints were tested with five positions of the 1st Dof: the string of the 1st direction pulls first and stays pulled, then a
string of the 2nd direction pulls. In position 1, the 1st direction is not pulled. Two questions:
1. Does the general model of the 2nd Dof, made with position 1 only, also describe positions 2 to 5?
2. Does the force of the 1st direction give the out-of-plane angle, with the general model of the 1st Dof?

The data are processed as for the models: force delay corrected, movement during the pull only, mean force needed to reach 1, 2,
3, ... deg. The error is the predicted angle - the measured angle, for the same force (deg).

Written: non_linear_comparison.csv (question 1, one row per joint, side and 1st Dof position), out_of_plane_angle.csv (question 2, one
row per joint and 1st Dof position) and the figures. The out-of-plane angles measured in the videos are read in
out_of_plane_videos.csv, which is made by out_of_plane_videos.py.
The results are described in non_linear_comparison.md, which this script does not change.
"""
from pathlib import Path
import sys

import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))            # the modules of the models are in the folder above
import fit_models as fm                         # loading of the measurements and style of the figures
from fit_models import Line2D, plt
import general_model_2Dof_1stDof as first       # general model of the 1st Dof
import general_model_2Dof_2ndDof as second      # general model of the 2nd Dof
from general_model_1Dof import GENERAL_COLOR, least_squares, measured_handle, rms      # tools only, no 1Dof data

# ============================ SETTINGS TO EDIT ============================
JOINTS = ["2Dof_L15_R20_C10", "2Dof_L15_R20_C15", "2Dof_L15_R20_C20"]
FIRST_MODEL = (0.00401, 2.84, 24.5, 3.46)       # constants of the general model of the 1st Dof: a, start, knee, m
SECOND_MODEL = (0.0178, 31.9, 43.8)             # constants of the general model of the 2nd Dof: a, knee, e
SMALL_ANGLES_DEG = 10                           # the error is also given up to this angle, and above it
POWER_UP_TO_DEG = 25                            # largest angle used to find the power of the angle that fits each curve best
ANGLES_IN_TABLE = (5, 10, 15, 20)               # the forces needed for these angles are written in the table (deg)
WRONG_OFFSET_S = 0.5                            # a video offset further than this from the usual one of the run is wrong
# ==========================================================================

DELAY_S = fm.SOLUTIONS[HERE.parent.name]["delay_s"]
POSITIONS = {0: 1, -45: 2, -90: 3, -135: 4, -180: 5}           # motor 1 target (deg): 1st Dof position
SHADES = dict(zip(POSITIONS.values(), plt.cm.Blues(np.linspace(0.4, 1, len(POSITIONS)))))
JOINT_STYLES = dict(zip(JOINTS, (("tab:orange", "o"), ("tab:green", "s"), ("tab:red", "^"))))


# ------------------------------ Measurements ------------------------------
def load_run(joint):
    """{position: pull} of a run of the 2nd Dof tests.
    The offset between the video and the forces could not be found for some pulls with a small movement, and is wrong for one. For them,
    the angle is read again in the video with the usual offset of the run (median)."""
    folder = fm.ANALYSIS_DIR / fm.RAW_FOLDERS["2Dof_2ndDof"] / joint
    values = pd.read_csv(folder / "force_angle_converted.csv").sort_values(["position_number", "time_s"], kind="stable")
    video = pd.read_csv(folder / "joint_angles_homography.csv").query("tracking_ok")
    sync = pd.read_csv(folder / "sync_summary_homography.csv").set_index("position_number")
    usual = sync.loc[sync["method"] == "detected", "offset_s"].median()

    def video_angle(position, time):
        frames = video[video["position_number"] == position]
        return np.interp(time, frames["video_time_s"], frames["angle_deg"])

    one = values[values["position_number"] == 1]                   # C20: a correction of the zero was added to the angles of the run
    zero = np.nanmedian(one["angle_deg"] - video_angle(1, one["time_s"] + sync.loc[1, "offset_s"]))
    pulls = {}
    for position, p in values.groupby("position_number"):
        offset, time = sync.loc[position, "offset_s"], p["time_s"].to_numpy()
        if sync.loc[position, "method"] != "detected" or abs(offset - usual) > WRONG_OFFSET_S:
            p, offset = p.assign(angle_deg=video_angle(position, time + usual) + zero), usual
        stopped = p["motor_stopped"].astype(str).str.lower() == "true"
        pulling_second = p["phase"] == "out_motor2"
        pulls[position] = {"first_position": POSITIONS[int(p["motor1_target_deg"].iloc[0])],
                           "side": {1: "positive", -1: "negative", 0: ""}[int(np.sign(p["motor2_target_deg"].iloc[0]))],
                           "start_s": time[pulling_second].min() if pulling_second.any() else time[stopped].min(),      # end of the 1st pull
                           "stop_s": time[stopped].min(), "offset_s": offset, "values": p.dropna(subset=["angle_deg"])}
    return pulls


def second_pull(pull):
    """(angle, force) while the string of the 2nd direction pulls. The force value of the time t goes with the angle at t - DELAY_S."""
    cell, sign = fm.SIDES[pull["side"]]
    p = pull["values"][pull["values"]["load_cell"] == cell]
    time = p["time_s"].to_numpy()
    pulling = (time >= pull["start_s"]) & (time - DELAY_S < pull["stop_s"])
    return np.interp(time - DELAY_S, time, sign * p["angle_deg"])[pulling], p["string_force_FT_N"].to_numpy()[pulling]


def second_curve(run, side, position):
    """Force needed to reach 1, 2, 3, ... deg on one side, in one 1st Dof position."""
    pulls = {n: second_pull(pull) for n, pull in run.items() if (pull["side"], pull["first_position"]) == (side, position)}
    targets = np.arange(fm.ANGLE_STEP_DEG, max(angle.max() for angle, _ in pulls.values()), fm.ANGLE_STEP_DEG)
    starts = np.array([angle[0] for angle, _ in pulls.values()])               # the string of the 1st direction can move the joint a little
    table = np.where(starts[:, None] < targets, fm.reach_table(pulls, targets), np.nan)        # NaN also if already further at the start
    mean = fm.mean_of_reached(table)
    used = np.isfinite(mean)
    return {"table": table, "targets": targets, "angle": targets[used], "force": mean[used], "start_deg": starts.mean()}


def first_pull(pull, frames):
    """(out-of-plane angle, force) while the string of the 1st direction pulls, then angle and force at the end of this pull.
    frames: out-of-plane angle in each image of the video."""
    p = pull["values"][pull["values"]["load_cell"] == 2]
    time, force = p["time_s"].to_numpy(), p["string_force_FT_N"].to_numpy()
    video_time = frames["video_time_s"].to_numpy() - pull["offset_s"]
    angle = np.interp(time - DELAY_S, video_time, frames["out_of_plane_angle_deg"])
    pulling, end = time - DELAY_S < pull["start_s"], np.abs(video_time - pull["start_s"]) < 0.15
    return angle[pulling], force[pulling], frames["out_of_plane_angle_deg"][end].mean(), force[pulling].max()


def end_of_first_tests(joint):
    """Largest force and angle of each pull of the tests of the 1st direction (other tests, camera on the side)."""
    values = pd.read_csv(fm.ANALYSIS_DIR / fm.RAW_FOLDERS["2Dof_1stDof"] / f"{joint}_1stDof" / "force_angle_converted.csv")
    ends = values.groupby("position_number")[["string_force_FT_N", "angle_deg"]].max()
    return ends["string_force_FT_N"].to_numpy(), ends["angle_deg"].to_numpy()


# ------------------------------- Comparisons -------------------------------
def best_power(angle, force):
    """c and n of the curve force = c * angle^n that is the closest to the measurements (error on the angle)."""
    used = angle <= POWER_UP_TO_DEG
    return least_squares(lambda p: (force[used] / p[0]) ** (1 / p[1]) - angle[used], [force[used][-1] / angle[used][-1] ** 1.3, 1.3])


def compare_second(joint, side, position, curve, parameters):
    """One row of non_linear_comparison.csv."""
    angle, force = curve["angle"], curve["force"]
    error = second.angle_from_force(force, *parameters) - angle
    largest, small = np.abs(error).argmax(), angle <= SMALL_ANGLES_DEG
    needed = {}
    for a in ANGLES_IN_TABLE:
        needed[f"force_at_{a}_deg_N"] = force[angle == a][0] if a in angle else np.nan
        needed[f"model_force_at_{a}_deg_N"] = second.force_from_angle(a, *parameters)
    return {"joint": joint, "side": side, "first_dof_position": position, "rms_error_deg": rms(error),
            f"rms_error_up_to_{SMALL_ANGLES_DEG}_deg": rms(error[small]), f"rms_error_above_{SMALL_ANGLES_DEG}_deg": rms(error[~small]),
            "largest_error_deg": error[largest], "largest_error_at_deg": angle[largest], "power_of_the_angle": best_power(angle, force)[1],
            **needed, "angle_before_the_pull_deg": curve["start_deg"], "measured_up_to_deg": angle[-1], "measured_up_to_N": force[-1]}


def compare_first(joint, position, pulls, parameters):
    """One row of out_of_plane_angle.csv. pulls: results of first_pull."""
    angle, force = np.array([pull[2:] for pull in pulls]).T
    return {"joint": joint, "first_dof_position": position, "pulls": len(pulls),
            "force_N": force.mean(), "smallest_force_N": force.min(), "largest_force_N": force.max(),
            "general_model_deg": float(first.angle_from_force(force.mean(), *parameters)),
            "tests_of_the_1st_direction_deg": np.interp(force.mean(), *end_of_first_tests(joint)),
            "videos_deg": angle.mean(), "smallest_videos_deg": angle.min(), "largest_videos_deg": angle.max()}


# ---------------------------------- Figures ----------------------------------
def draw_second(curves):
    """Points = measured, line = general model. One column per joint, one row per side."""
    fig, axes = plt.subplots(2, len(JOINTS), figsize=(17, 11), sharey=True, sharex="col", layout="constrained")
    for column, joint in zip(axes.T, JOINTS):
        for ax, side in zip(column, fm.SIDES):
            parameters = second.shape(second.cells_of(f"{joint}_2ndDof"), side, SECOND_MODEL)
            for position, color in SHADES.items():
                curve = curves[joint, side, position]
                fm.draw_measured(ax, curve["table"], curve["targets"], color, fm.MARKERS[position - 1])
                shown = curve["angle"] % fm.PLOT_STEP_DEG == 0
                ax.plot(curve["force"][shown], curve["angle"][shown], color=color, lw=1, zorder=2.5)
            largest = max(curves[joint, side, position]["force"][-1] for position in SHADES)
            angle = np.linspace(0, second.angle_from_force(largest, *parameters), 300)
            ax.plot(second.force_from_angle(angle, *parameters), angle, color=GENERAL_COLOR, lw=2.5, zorder=5)
            fm.finish(ax, f"{joint.removeprefix('2Dof_')}, {side} side")
            ax.set_ylabel("|joint angle| (deg)" if ax in axes[:, 0] else "")
            ax.set_xlabel(fm.FORCE_LABEL if ax in axes[-1] else "")
        column[0].set_xlim(left=0)
    axes[0, 0].set_ylim(0, 36)
    fig.suptitle("2nd Dof with the 1st direction pulled - general model vs measurements", fontsize=12)
    handles = [Line2D([], [], color=color, marker=fm.MARKERS[position - 1], ms=6, mfc="white", mew=1.5, lw=1, label=f"1st Dof position {position}")
               for position, color in SHADES.items()]
    fig.legend(handles=[*handles, Line2D([], [], color=GENERAL_COLOR, lw=2.5, label="general model of the 2nd Dof")], fontsize=10,
               loc="outside lower center", ncol=6)
    fig.savefig(HERE / "2nd_Dof_general_model.png", dpi=fm.FIGURE_DPI)
    plt.close(fig)


def draw_errors(table, out_of_plane):
    """Error of the general model and power of the angle, against the out-of-plane angle. Mean of both sides of each joint."""
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.2), layout="constrained")
    for joint, (color, marker) in JOINT_STYLES.items():
        angle = np.append(0, out_of_plane.loc[out_of_plane["joint"] == joint, "videos_deg"])
        rows = table[table["joint"] == joint].groupby("first_dof_position")
        style = {"color": color, "marker": marker, "ms": 7, "mfc": "white", "mew": 1.6, "lw": 1.8}
        axes[0].plot(angle, rows[f"rms_error_up_to_{SMALL_ANGLES_DEG}_deg"].agg(rms), **style, label=joint.removeprefix("2Dof_"))
        axes[0].plot(angle, rows[f"rms_error_above_{SMALL_ANGLES_DEG}_deg"].agg(rms), **{**style, "lw": 1.2}, ls="--")
        axes[1].plot(angle, rows["power_of_the_angle"].mean(), **style, label=joint.removeprefix("2Dof_"))
    axes[0].plot([], [], color="0.4", lw=1.8, label=f"solid: up to {SMALL_ANGLES_DEG} deg")
    axes[0].plot([], [], color="0.4", lw=1.2, ls="--", label=f"dashed: above {SMALL_ANGLES_DEG} deg")
    for power, text, x, ha in ((1.5, "general model", 0.99, "right"), (1, "force proportional to the angle", 0.01, "left")):
        axes[1].axhline(power, color="0.4", lw=1.3, ls="--", zorder=1)
        axes[1].annotate(text, (x, power), xycoords=("axes fraction", "data"), xytext=(0, 5), textcoords="offset points", ha=ha, color="0.3", fontsize=10)
    for ax, title, label in zip(axes, ("Error of the general model of the 2nd Dof", "Shape of the curve of the 2nd Dof"),
                                ("RMS error of the angle (deg)", "power of the angle")):
        fm.finish(ax, title)
        ax.set_xlabel("out-of-plane angle in the videos (deg)")
        ax.set_ylabel(label)
        ax.legend(fontsize=9, loc="lower left" if ax is axes[1] else "upper left")
    axes[0].set_ylim(0, 4.8)
    axes[1].set_ylim(0.8, 1.65)
    fig.savefig(HERE / "2nd_Dof_errors.png", dpi=fm.FIGURE_DPI)
    plt.close(fig)


def draw_first(first_pulls, out_of_plane):
    """Force of the 1st direction and out-of-plane angle: general model and videos."""
    fig, axes = plt.subplots(1, len(JOINTS), figsize=(17, 5.8), sharey=True, layout="constrained")
    for ax, joint in zip(axes, JOINTS):
        pulls = [pull for position in list(POSITIONS.values())[1:] for pull in first_pulls[joint, position]]
        targets = np.arange(fm.ANGLE_STEP_DEG, max(angle.max() for angle, *_ in pulls), fm.ANGLE_STEP_DEG)
        fm.draw_measured(ax, fm.reach_table({i: pull[:2] for i, pull in enumerate(pulls)}, targets), targets, "tab:blue", "o")
        ends = out_of_plane[out_of_plane["joint"] == joint]
        ax.errorbar(ends["force_N"], ends["videos_deg"], xerr=[ends["force_N"] - ends["smallest_force_N"], ends["largest_force_N"] - ends["force_N"]],
                    yerr=[ends["videos_deg"] - ends["smallest_videos_deg"], ends["largest_videos_deg"] - ends["videos_deg"]],
                    fmt="s", color="tab:blue", ms=8, elinewidth=1.2, capsize=3, zorder=5)
        ax.plot(*end_of_first_tests(joint), "^", ms=8, mfc="white", mec="0.35", mew=1.5, zorder=4)
        cells = second.cells_of(f"{joint}_2ndDof")[:4]
        force = np.append(0, np.linspace(0, 1.1 * ends["largest_force_N"].max(), 200))
        ax.plot(force, np.append(0, first.angle_from_force(force[1:], *first.shape(cells, FIRST_MODEL))), color=GENERAL_COLOR, lw=2.5, zorder=3)
        fm.finish(ax, joint.removeprefix("2Dof_"))
        ax.set_xlabel("string force of the 1st direction (N)")
        ax.set_ylabel("out-of-plane angle (deg)" if ax is axes[0] else "")
        ax.set_xlim(0, force[-1])
    axes[0].set_ylim(0, 24)
    fig.suptitle("Out-of-plane angle from the force of the 1st direction", fontsize=12)
    fig.legend(handles=[Line2D([], [], color=GENERAL_COLOR, lw=2.5, label="general model of the 1st Dof"),
                        measured_handle("videos, during the pull"),
                        Line2D([], [], ls="none", marker="s", ms=8, color="tab:blue", label="videos, end of the pull in positions 2 to 5"),
                        Line2D([], [], ls="none", marker="^", ms=8, mfc="white", mec="0.35", mew=1.5, label="tests of the 1st direction, end of the pulls")],
               fontsize=10, loc="outside lower center", ncol=4)
    fig.savefig(HERE / "out_of_plane_angle.png", dpi=fm.FIGURE_DPI)
    plt.close(fig)


# ----------------------------------- Main -----------------------------------
def main():
    frames = dict(list(pd.read_csv(HERE / "out_of_plane_videos.csv").groupby(["joint", "position_number"])))
    curves, second_rows, first_pulls, first_rows = {}, [], {}, []
    for joint in JOINTS:
        run, cells = load_run(f"{joint}_2ndDof"), second.cells_of(f"{joint}_2ndDof")
        for side in fm.SIDES:
            for position in POSITIONS.values():
                curves[joint, side, position] = second_curve(run, side, position)
                second_rows.append(compare_second(joint, side, position, curves[joint, side, position], second.shape(cells, side, SECOND_MODEL)))
        for position in list(POSITIONS.values())[1:]:
            first_pulls[joint, position] = [first_pull(pull, frames[joint, n]) for n, pull in run.items() if pull["first_position"] == position]
            first_rows.append(compare_first(joint, position, first_pulls[joint, position], first.shape(cells[:4], FIRST_MODEL)))
    table, out_of_plane = pd.DataFrame(second_rows), pd.DataFrame(first_rows)
    table.round(4).to_csv(HERE / "non_linear_comparison.csv", index=False)
    out_of_plane.round(4).to_csv(HERE / "out_of_plane_angle.csv", index=False)

    with pd.option_context("display.width", 250, "display.max_columns", 30):
        print(table.round(2).to_string(), "\n")
        columns = [column for column in table if column.startswith("rms_error")]
        print("Error of the general model of the 2nd Dof, RMS of the 6 sides (deg)\n", table.groupby("first_dof_position")[columns].agg(rms).round(2), "\n")
        print("Power of the angle, mean of the 6 sides:", table.groupby("first_dof_position")["power_of_the_angle"].mean().round(2).to_dict(), "\n")
        print(out_of_plane.round(1).to_string())
    for name in ("general_model_deg", "tests_of_the_1st_direction_deg"):
        difference = out_of_plane[name] - out_of_plane["videos_deg"]
        print(f"Out-of-plane angle, {name} - videos: mean {difference.mean():+.1f}, RMS {rms(difference):.1f} deg",
              f"(positions 2 to 4: {rms(difference[out_of_plane['first_dof_position'] < 5]):.1f} deg)")

    draw_second(curves)
    draw_errors(table, out_of_plane)
    draw_first(first_pulls, out_of_plane)


if __name__ == "__main__":
    main()
