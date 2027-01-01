"""
Drop of the tendon force during the hold of the 1Dof tests, and what it depends on.

    python analysis/1Dof_raw_converted/force_drop_during_hold.py        (needs numpy, pandas, matplotlib; a few seconds)

    drop = 100 * (F_start - F_end) / F_start        F_start: largest force of the pull; F_end: last force with the motor stopped

Prints the tables and the other numbers of force_drop_during_hold.md, and draws force_drop_during_hold.png. It does not change the
.md file: copy the new values into it if the data change.

Read: force_test.csv and force_angle_converted.csv in analysis/1Dof_raw/<joint>/, and the tests of joint_tests/General_tests/ (other
motor speeds and rigid part). These tests are not in git: without them, only the numbers of the 12 joints are printed.
"""
import numpy as np
import pandas as pd
from matplotlib.ticker import FixedLocator, FuncFormatter, NullLocator

from convert_sync_plots import AXIS_COLOR, GRID_COLOR, HERE, RAW_DIR, TEXT_COLOR, plt, tendon_force

# ============================ SETTINGS TO EDIT ============================
GENERAL_TESTS_DIR = HERE.parents[1] / "joint_tests" / "General_tests"
SPEED_TESTS = {5: "1Dof_L10_R20_test2", 10: "1Dof_L10_R20_ref", 15: "1Dof_L10_R20_test3", 20: "1Dof_L10_R20_test4",
               25: "1Dof_L10_R20_test5"}        # motor speed setting: test. Same joint, angle and force
RIGID_PART_TEST = "Rigid_part_test"
NOT_USED = [("L15_R20", 1)]                     # the joint barely bends, and its force rises again during the hold
POSITION_GROUPS = [(1, 1), (2, 3), (4, 6), (7, 10), (11, 19)]
POSITIONS_OF_ALL_JOINTS = (2, 18)               # used to compare the joints
# ==========================================================================


# ------------------------------ Measurements ------------------------------
def measure_pull(pull):
    """Drop and description of one pull (values of force_test.csv for one position)."""
    time, force = pull["time_s"].to_numpy(), tendon_force(pull["raw_value"])
    first, last = np.flatnonzero(pull["motor_stopped"])[[0, -1]]    # first and last values with the motor stopped
    largest = int(np.argmax(force[:first + 2]))                     # the largest force is at most one value after the stop
    start, end = force[largest], force[last]
    after_1s = np.interp(time[first] + 1, time, force)
    return {
        "duration": time[first], "hold": time[last] - time[first], "force": start, "force_end": end,
        "drop": 100 * (1 - end / start),
        "drop_from_stop": 100 * (1 - end / force[first]),           # other start: first force with the motor stopped
        "drop_after_1s": 100 * (1 - end / after_1s),                # other start: 1 s after the stop
        "lost_first_second": 100 * (1 - after_1s / start),
        "lost_last_5s": 100 * (np.interp(time[last] - 5, time, force) - end) / start,
        "last_second": 100 * (1 - np.interp(time[largest] - 1, time, force) / start),    # force built in the last second of the pull
    }


def load_joints():
    rows = []
    for folder in sorted(RAW_DIR.glob("1Dof_*")):
        joint = folder.name.removeprefix("1Dof_")
        forces = pd.read_csv(folder / "force_test.csv")
        angles = pd.read_csv(folder / "force_angle_converted.csv").groupby("position_number")["angle_deg"]
        for position, pull in forces.groupby("position_number"):
            hold = angles.get_group(position).to_numpy()[np.flatnonzero(pull["motor_stopped"])][2:]
            rows.append({"joint": joint, "position": position, "cells": (int(joint[1:3]) + int(joint[5:7])) / 10,
                         **measure_pull(pull), "angle": np.median(hold), "angle_change": hold[-10:].mean() - hold[:10].mean()})
    return pd.DataFrame(rows)


def load_general_test(name):
    folder = GENERAL_TESTS_DIR / name
    pull = pd.read_csv(folder / "force_test.csv")                   # one position only
    angle = pd.read_csv(folder / "force_angle.csv")["angle_deg"][pull["motor_stopped"]]
    return {**measure_pull(pull), "angle": angle.median()}


# ------------------------------- Statistics -------------------------------
def correlation(x, y):
    return np.corrcoef(x, y)[0, 1]


def slope_per_decade(pulls):
    """Change of the drop when the pull takes 10 times longer (points)."""
    return np.polyfit(np.log10(pulls["duration"]), pulls["drop"], 1)[0]


def effect_of_one_cell(pulls, *others):
    """Change of the drop for one more cell, between pulls of the same position (points). others: other columns taken into account."""
    columns = [pulls[c] for c in ("cells", *others)] + [pulls["position"] == p for p in pulls["position"].unique()]
    return np.linalg.lstsq(np.column_stack(columns).astype(float), pulls["drop"], rcond=None)[0][0]


# --------------------------------- Output ---------------------------------
def two_digits(force):
    return f"{force:.1f}" if force >= 0.95 else f"{force:.2f}"


def print_table(title, header, rows):
    print(f"\n{title}\n")
    for row in (header, ["---"] * len(header), *rows):
        print("| " + " | ".join(str(cell) for cell in row) + " |")


def print_joints(every_pull, pulls):
    low, high = np.percentile(pulls["drop"], [5, 95])
    print(f"{len(pulls)} of {len(every_pull)} pulls used")
    print(f"Drop: {pulls['drop'].mean():.1f} % on average, {low:.1f} to {high:.1f} % for 9 pulls out of 10 "
          f"(force left: {100 - pulls['drop'].mean():.0f} %, {100 - high:.0f} to {100 - low:.0f} %)")
    print(f"Lost in the first second: {pulls['lost_first_second'].mean():.1f} points, in the last 5 s: {pulls['lost_last_5s'].mean():.1f}")
    print(f"From the first force with the motor stopped: {pulls['drop_from_stop'].mean():.1f} % on average")
    print(f"Change of the angle during the hold: below {np.percentile(pulls['angle_change'].abs(), 95):.2f} deg in 95 % of the pulls")

    rows = []
    for first, last in POSITION_GROUPS:
        group = pulls[pulls["position"].between(first, last)]
        durations = [f"{d:.1f}" for d in (group["duration"].min(), group["duration"].max())]
        name = str(first) if first == last else f"{first} and {last}" if last == first + 1 else f"{first} to {last}"
        rows.append([name, " to ".join(dict.fromkeys(durations)) + " s",
                     f"{two_digits(group['force'].min())} to {two_digits(group['force'].max())} N",
                     f"{group['last_second'].mean():.0f} %", f"**{group['drop'].mean():.1f} %**"])
    print_table("Size and duration of the pull", ["Position", "Duration of the pull", "Largest force", "Force built in the last second",
                                                  "Average drop"], rows)
    print(f"\nPositions 1 to 10: {slope_per_decade(pulls[pulls['position'] <= 10]):+.1f} points when the pull takes 10 times longer")

    same = pulls[pulls["position"] == 5]
    print(f"Position 5: force {same['force'].min():.2f} to {same['force'].max():.1f} N, drop {same['drop'].min():.1f} to "
          f"{same['drop'].max():.1f} %")
    same = pulls[pulls["force"].between(1, 1.5)]
    for text, group in (("shorter than 2 s", same[same["duration"] < 2]), ("of 7 to 9 s", same[same["duration"].between(7, 9)])):
        print(f"Force of 1 to 1.5 N ({len(same)} pulls), pulls {text}: drop {group['drop'].min():.1f} to {group['drop'].max():.1f} %")

    common = pulls[pulls["position"].between(*POSITIONS_OF_ALL_JOINTS)]
    mean = common.groupby("joint")["drop"].mean()
    print_table("Joint geometry, positions {} to {}".format(*POSITIONS_OF_ALL_JOINTS),
                ["", "0.5 cells on the right", "1.0 cell", "1.5 cells", "2.0 cells"],
                [[f"**{int(left) / 10:.1f} cells on the left**", *(f"{mean[f'L{left}_R{right}']:.1f} %" for right in ("05", "10", "15", "20"))]
                 for left in ("05", "10", "15")])
    print(f"\nOne more cell: {effect_of_one_cell(common):+.1f} points, {effect_of_one_cell(common, 'last_second'):+.1f} with the force "
          "built in the last second taken into account")

    for text, column in (("largest force", "drop"), ("force 1 s after the stop", "drop_after_1s")):
        print(f"Drop counted from the {text}: correlation of {correlation(pulls['last_second'], pulls[column]):.2f} with the force built in "
              f"the last second, {correlation(np.log10(pulls['duration']), pulls[column]):.2f} with the duration (log)")

    table = every_pull.pivot(index="position", columns="joint", values="drop")
    print_table("Drop of each pull (%)", ["Position", *(joint.replace("_", " ") for joint in table.columns)],
                [[position, *("–" if np.isnan(drop) else f"{drop:.1f}" + ("*" if (joint, position) in NOT_USED else "")
                              for joint, drop in row.items())] for position, row in table.iterrows()])


def print_general_tests(speed_tests, rigid):
    print_table("L10_R20 at different motor speeds", ["Motor speed setting", "Duration of the pull", "Angle", "Largest force", "Drop"],
                [[speed, f"{test['duration']:.1f} s", f"{test['angle']:.0f}°", f"{test['force']:.1f} N", f"**{test['drop']:.1f} %**"]
                 for speed, test in speed_tests.iterrows()])
    print(f"\nSpeed tests: {slope_per_decade(speed_tests):+.1f} points when the pull takes 10 times longer")
    print(f"Rigid part: {rigid['force']:.1f} N, drop of {rigid['drop']:.1f} % in {rigid['hold']:.1f} s, "
          f"{rigid['last_second']:.0f} % of the force built in the last second")


def draw_figure(pulls, speed_tests, path):
    plt.rcParams["axes.titlesize"] = 13
    dot, short_pull, speed = "#9fb4cc", "#d9730d", "#dc3c3d"
    fig, (left, right) = plt.subplots(1, 2, figsize=(10, 4), dpi=200, sharey=True)

    left.plot(pulls["duration"], pulls["drop"], "o", ms=4.5, mew=0, color=dot, label="One pull")
    mean = pulls.groupby("position")[["duration", "drop"]].mean()
    left.plot(mean["duration"], mean["drop"], "-", color=TEXT_COLOR, lw=2, label="Mean of the 12 joints")
    left.plot(speed_tests["duration"], speed_tests["drop"], "D", ms=8, color=speed, mec="white", mew=1,
              label="L10_R20 at 5 speeds, same angle and force")
    left.set(xlabel="Duration of the pull (s)", ylabel="Force drop in the hold (%)", title="Effect of the pull duration",
             xlim=(0, 20), xticks=range(0, 21, 5))

    short = pulls["position"] <= 3
    right.plot(pulls["force"][~short], pulls["drop"][~short], "o", ms=4.5, mew=0, color=dot, label="Position 4 to 19")
    right.plot(pulls["force"][short], pulls["drop"][short], "o", ms=5.5, mec="white", mew=0.6, color=short_pull, label="Position 1 to 3")
    right.set_xscale("log")
    right.xaxis.set_major_locator(FixedLocator([0.1, 0.3, 1, 3, 10, 30]))
    right.xaxis.set_minor_locator(NullLocator())
    right.xaxis.set_major_formatter(FuncFormatter(lambda value, _: f"{value:g}"))
    right.set(xlabel="Largest force of the pull (N)", title="Effect of the force")

    for ax in (left, right):
        ax.set_ylim(0, 42)
        ax.grid(axis="y", color=GRID_COLOR, lw=0.8)
        ax.set_axisbelow(True)
        ax.tick_params(color=AXIS_COLOR, labelcolor=AXIS_COLOR, labelleft=True)
        ax.spines[["top", "right"]].set_visible(False)
        ax.spines[["left", "bottom"]].set_color(AXIS_COLOR)
        ax.legend(frameon=False, fontsize=11, loc="upper right", borderaxespad=0, labelcolor=TEXT_COLOR)
    fig.tight_layout(pad=0.6, w_pad=2)
    fig.savefig(path)
    plt.close(fig)


def main():
    every_pull = load_joints()
    used = [pull not in NOT_USED for pull in zip(every_pull["joint"], every_pull["position"])]
    pulls = every_pull[used]
    print_joints(every_pull, pulls)
    if not GENERAL_TESTS_DIR.is_dir():
        print(f"\n{GENERAL_TESTS_DIR} not found: no speed tests, no rigid part, and the figure is not drawn again.")
        return
    speed_tests = pd.DataFrame({speed: load_general_test(name) for speed, name in SPEED_TESTS.items()}).T
    print_general_tests(speed_tests, load_general_test(RIGID_PART_TEST))
    draw_figure(pulls, speed_tests, HERE / "force_drop_during_hold.png")


if __name__ == "__main__":
    main()
