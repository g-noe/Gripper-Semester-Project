"""
Out-of-plane angle in the videos of the 2nd Dof tests (camera in front of the joint), while the string of the 1st direction pulls.

    python "analysis/mathematical_models/non linear comparison/out_of_plane_videos.py"
    (needs numpy, pandas and opencv-python, and the videos of joint_tests, which are not in git)

The moving part bends towards the camera, so this angle cannot be read directly in the image. It is found with the outline of the part:
1. Side videos (tests of the 1st direction of the same joint): the outline is followed, which gives the position of the part for
   each angle.
2. Front videos: the outline expected for an angle is calculated with the shape of the part, its position for this angle and the
   perspective of the camera. The angle whose outline is the closest to the image is kept, image by image.
As in the tests of the 1st direction, the angle is counted from the start of each video.

Written: out_of_plane_videos.csv, one row per image during the pull of the 1st direction. It is read by non_linear_comparison.py.
         out_of_plane_videos.png, the outlines found at the end of the pull.
"""
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import numpy as np
import pandas as pd

from non_linear_comparison import JOINTS, fm, load_run, plt     # same folder

# ============================ SETTINGS TO EDIT ============================
SIDE_PULLS = [2, 4, 6, 8, 9, 10]                # pulls of the tests of the 1st direction used for the position of the part
AFTER_THE_PULL_S = 0.4                          # the front videos are read until this time after the end of the pull
DARK = 95                                       # the moving part is darker than this value (0 to 255), the background is brighter
FAR = 3                                         # distances to the outline larger than this (pixels) count as this value
# Section of the moving part in the side videos (pixels, the same for the three joints): x towards the back, z upwards
SECTION = {"slanted side": (70, -94.5), "front bottom": (0, -24.5), "front top": (0, 0), "back top": (120.8, 0), "back": (120.8, -55)}
SIDE_START = (1.8, 272, 195.5)                  # first image: inclination of the top (deg), column and row of the front top corner
# Camera of the front videos. The scale comes from the size of the lattice cells in the front and side videos (21.5 and 20.7 pixels),
# the focal length from the perspective in the front videos and the size of these cells at several distances
FOCAL_PX = 590
SCALE = 1.07                                    # front pixels for one side pixel, at the front edge of the part at rest
WIDTH = 142.7 / SCALE                           # width of the part (side pixels): 142.7 pixels in the front videos at rest
IMAGE_CENTER = (320, 240)
REST_INCLINATION = dict(zip(JOINTS, (2, 0.5, 2)))              # inclination of the top at rest (deg): the one that fits the images best
# ==========================================================================

HERE = Path(__file__).resolve().parent
VIDEOS = fm.ANALYSIS_DIR.parent / "joint_tests"


# --------------------------------- Outline ---------------------------------
def turn(angle_deg):
    """points @ turn(angle) = points after a rotation. In the section, a positive angle lowers the front of the part."""
    c, s = np.cos(np.radians(angle_deg)), np.sin(np.radians(angle_deg))
    return np.array([[c, s], [-s, c]])


def samples(outline):
    """Points along an outline (corners in clockwise order), direction towards the inside, and weight (length of outline per point)."""
    starts, sides = outline[:-1], np.diff(outline, axis=0)
    lengths = np.linalg.norm(sides, axis=1)
    fractions = np.linspace(0.1, 0.9, 20)
    points = (starts[:, None] + fractions[None, :, None] * sides[:, None]).reshape(-1, 2)
    inside = np.column_stack([-sides[:, 1], sides[:, 0]]) / np.maximum(lengths, 1e-9)[:, None]
    return points, np.repeat(inside, len(fractions), axis=0), np.repeat(lengths / len(fractions), len(fractions))


def distance_to_part(image, points, inside):
    """Distance from each point to the edge of the dark part, towards the inside (pixels). NaN = no edge within 8 pixels."""
    steps = np.arange(-8, 8.01, 0.5)
    x, y = (points[:, [i]] + steps * inside[:, [i]] for i in (0, 1))
    profile = cv2.remap(image, x.astype(np.float32), y.astype(np.float32), cv2.INTER_LINEAR).astype(float)
    first, row = (profile < DARK).argmax(axis=1), np.arange(len(points))
    found = (first > 0) & (profile[row, first] < DARK)
    bright, dark = profile[row, first - 1], profile[row, first]
    return np.where(found, steps[first - 1] + 0.5 * (bright - DARK) / np.where(found, bright - dark, 1), np.nan)


def follow(image, outline, start):
    """Parameters of the outline that is the closest to the edge of the part, near the start values, and RMS distance (pixels)."""
    parameters, small = np.array(start, dtype=float), 0.01
    for _ in range(12):
        points, inside, weight = samples(outline(parameters, parameters))
        distance = distance_to_part(image, points, inside)
        slopes = np.column_stack([((samples(outline(parameters + move, parameters))[0] - points) * inside).sum(axis=1) / small
                                  for move in small * np.eye(len(parameters))])
        used = np.isfinite(distance) & (weight > 0)
        a, b, importance = slopes[used], distance[used], weight[used]
        for _ in range(4):                                     # the points far from the outline count less (shadows, string, print defects)
            w = np.sqrt(importance)
            step = np.linalg.lstsq(a * w[:, None], b * w, rcond=None)[0]
            importance = weight[used] / (1 + 2 * (b - a @ step) ** 2)
        parameters = parameters + step
        if np.abs(step).max() < 0.005:
            break
    points, inside, weight = samples(outline(parameters, parameters))
    distance = np.nan_to_num(distance_to_part(image, points, inside), nan=FAR)
    return parameters, np.sqrt(np.average(np.clip(distance, -FAR, FAR) ** 2, weights=weight))


# --------------------------------- Side videos ---------------------------------
def side_outline(parameters, _):
    """Front, top and back of the part. parameters: inclination (deg), column and row of the front top corner."""
    corners = np.array([SECTION[name] for name in ("front bottom", "front top", "back top", "back")])
    return parameters[1:] + corners @ turn(parameters[0]) * (1, -1)


def follow_side_video(task):
    """[(angle, displacement towards the back, displacement upwards)] of the front top corner from the start of the video (deg, side pixels)."""
    joint, pull = task
    video = cv2.VideoCapture(str(VIDEOS / "2Dof_1stDof" / f"{joint}_1stDof" / f"video_{pull}.mp4"))
    parameters, found = SIDE_START, []
    while True:
        read, image = video.read()
        if not read:
            break
        parameters, _ = follow(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), side_outline, parameters)
        found.append(parameters)
    return (np.array(found) - np.mean(found[:10], axis=0)) * (1, 1, -1)


def powers(angle_deg):
    return np.array([angle_deg, angle_deg ** 2, angle_deg ** 3])


# --------------------------------- Front videos ---------------------------------
def front_outline(joint, path, rest=None):
    """Function that gives the outline in the front videos. Its parameters are the angle (deg), the inclination in the image (deg) and
    the sideways position. rest = height and turn of the part found at rest. Without it, the part is at rest and the parameters are the
    height, the inclination in the image, the sideways position and the turn around the vertical axis (deg)."""
    corners = np.array([SECTION[name] for name in ("slanted side", "front bottom", "front top", "back top")]) @ turn(REST_INCLINATION[joint])

    def split(parameters):
        """angle, height, turn"""
        return (0, parameters[0], parameters[3]) if rest is None else (parameters[0], *rest)

    def lines(angle, height):
        """(depth, height) of the four lines of the part that can be in the outline, from the camera (side pixels)."""
        return (FOCAL_PX / SCALE, height) + path @ powers(angle) + corners @ turn(angle)

    def outline(parameters, seen):
        angle, height, turned = split(parameters)
        slope = np.divide(*lines(*split(seen)[:2])[2:].T[::-1])                # front top and back top, seen from the camera
        half = lines(angle, height)[:4 if slope[1] > slope[0] else 3]          # the back is visible only if it is above the front
        front = lines(angle, height)[2]
        depth, up = (np.vstack([half, half[::-1]]) - front).T
        side = np.repeat([-WIDTH / 2, WIDTH / 2], len(half))
        across, depth = (np.column_stack([side, depth]) @ turn(turned)).T
        across, up = (np.column_stack([across, up]) @ turn(-parameters[1])).T
        depth = front[0] + depth
        return np.column_stack([IMAGE_CENTER[0] + FOCAL_PX * (parameters[2] + across) / depth, IMAGE_CENTER[1] - FOCAL_PX * (front[1] + up) / depth])
    return outline


def read_front_video(joint, position, last_s):
    """Images (in color) until a time of the video, and images per second."""
    video = cv2.VideoCapture(str(VIDEOS / "2Dof_2ndDof" / f"{joint}_2ndDof" / f"video_{position}.mp4"))
    fps, images = video.get(cv2.CAP_PROP_FPS), []
    while len(images) < last_s * fps:
        read, image = video.read()
        if not read:
            break
        images.append(image)
    return images, fps


def follow_front_video(task):
    """Out-of-plane angle in each image during the pull of the 1st direction, then image and outline at the start and at the end."""
    joint, position, first_s, last_s, path = task
    pictures, fps = read_front_video(joint, position, last_s)
    images = [cv2.cvtColor(picture, cv2.COLOR_BGR2GRAY) for picture in pictures]
    rest, _ = follow(np.mean(images[:8], axis=0).astype(np.float32), front_outline(joint, path), (50, 3, 30, 0))
    outline = front_outline(joint, path, rest[[0, 3]])
    parameters, rows = np.array([0, *rest[1:3]]), []
    for i in range(int(first_s * fps), len(images)):
        # when the top of the part becomes visible, its back edge replaces the front edge in the outline: the search also starts further
        starts = [parameters + (further, 0, 0) for further in ((0, 3, 6) if parameters[0] < 8 else (0,))]
        parameters, distance = min([follow(images[i], outline, start) for start in starts], key=lambda found: found[1])
        rows.append({"joint": joint, "position_number": position, "frame_index": i, "video_time_s": i / fps,
                     "out_of_plane_angle_deg": parameters[0], "distance_to_outline_px": distance})
    return pd.DataFrame(rows), [(pictures[0], front_outline(joint, path)(rest, rest)), (pictures[-1], outline(parameters, parameters))]


def draw_outlines(found):
    """Outlines of the pulls without the 2nd Dof. found: {(joint, 1st Dof position): (image, outline, angle)}"""
    fig, axes = plt.subplots(len(JOINTS), 5, figsize=(17, 8.4), layout="constrained")
    for row, joint in zip(axes, JOINTS):
        for position, ax in enumerate(row, start=1):
            image, outline, angle = found[joint, position]
            ax.imshow(np.sqrt(image[:, :, ::-1] / 255))            # brighter, to see the dark part
            ax.plot(*outline.T, color="tab:orange", lw=1.6)
            ax.set(xlim=(262, 452), ylim=(310, 165), xticks=[], yticks=[])
            ax.annotate(f"{angle:.1f} deg", (0.03, 0.05), xycoords="axes fraction", fontsize=11, bbox={"fc": "white", "ec": "none", "alpha": 0.8})
            if joint == JOINTS[0]:
                ax.set_title(f"1st Dof position {position}", fontsize=11)
        row[0].set_ylabel(joint.removeprefix("2Dof_"), fontsize=11)
    fig.suptitle("Out-of-plane angle in the videos - outline found at the end of the pull", fontsize=12)
    fig.savefig(HERE / "out_of_plane_videos.png", dpi=fm.FIGURE_DPI)
    plt.close(fig)


# ----------------------------------- Main -----------------------------------
def side_paths(pool):
    """Displacement of the front edge of the part (back, up) against the angle, for each joint: polynomials without constant term."""
    tasks = [(joint, pull) for joint in JOINTS for pull in SIDE_PULLS]
    followed, paths = list(pool.map(follow_side_video, tasks)), {}
    for joint in JOINTS:
        angle, back, up = np.vstack([f for (name, _), f in zip(tasks, followed) if name == joint]).T
        paths[joint] = np.linalg.lstsq(powers(angle).T, np.column_stack([back, up]), rcond=None)[0].T
        error = np.column_stack([back, up]) - (paths[joint] @ powers(angle)).T
        print(joint, "front edge of the part at 5, 10, 15, 20 deg: lower by", " ".join(f"{-(paths[joint] @ powers(a))[1]:.1f}" for a in (5, 10, 15, 20)),
              f"side pixels (RMS error {np.sqrt(np.mean(error ** 2)):.1f})")
    return paths


def main():
    with ProcessPoolExecutor(max_workers=4, initializer=cv2.setNumThreads, initargs=(1,)) as pool:
        paths, tasks, only_first = side_paths(pool), [], {}
        for joint in JOINTS:
            for position, pull in load_run(f"{joint}_2ndDof").items():
                if pull["first_position"] > 1:
                    tasks.append((joint, position, pull["offset_s"] - 0.2, pull["start_s"] + pull["offset_s"] + AFTER_THE_PULL_S, paths[joint]))
                    if not pull["side"]:                       # the 2nd Dof is not pulled
                        only_first[len(tasks) - 1] = joint, pull["first_position"]
        results = list(pool.map(follow_front_video, tasks))
    table = pd.concat([rows for rows, _ in results])
    table.round(4).to_csv(HERE / "out_of_plane_videos.csv", index=False)
    print(f"{len(tasks)} front videos, distance to the outline: median {table['distance_to_outline_px'].median():.2f} px")

    found = {}
    for i, (joint, position) in only_first.items():
        rows, (start, end) = results[i]
        found[joint, position] = *end, rows["out_of_plane_angle_deg"].iloc[-1]
        if position == 2:
            found[joint, 1] = *start, 0
    draw_outlines(found)


if __name__ == "__main__":
    main()
