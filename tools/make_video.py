#!/usr/bin/env python3
"""Turn a recorded run into an MP4 and a GIF: the overhead camera with the swept floor painted on,
the robot's trail, a live coverage counter and the three-quarter camera inset.

    python3 tools/make_video.py ~/aspirante_ws/runs family_house --out docs/media

Needs the run's <house>.json, <house>_truth.csv (or <house>_trail.csv) and <house>_frames/ from
`ros2 launch aspirante coverage_sim.launch.py house:=<house> record:=true`, plus ffmpeg on PATH (with libx264) and Pillow.
"""

import argparse
import csv
import glob
import json
import math
import os
import subprocess
import sys

import cv2
import numpy as np
import yaml

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "src"))
from aspirante.sweep import disc, paint, reachable_floor  # noqa: E402

PAINT = (96, 140, 70)  # BGR moss green
TRAIL = (40, 75, 120)  # BGR brown
INK = (40, 48, 52)


def projector(pose, hfov, w, h):
    """Floor point (x, y, z) in the world -> pixel, for a Gazebo camera at pose 'x y z roll pitch yaw'."""
    x, y, z, roll, pitch, yaw = map(float, pose.split())
    cr, sr, cp, sp, cy, sy = (
        math.cos(roll),
        math.sin(roll),
        math.cos(pitch),
        math.sin(pitch),
        math.cos(yaw),
        math.sin(yaw),
    )
    rot = np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )
    f = (w / 2) / math.tan(hfov / 2)

    def project(pts):
        pc = (np.asarray(pts, float) - (x, y, z)) @ rot  # world -> camera (x forward, y left, z up)
        return np.stack([w / 2 - f * pc[:, 1] / pc[:, 0], h / 2 - f * pc[:, 2] / pc[:, 0]], 1)

    return project


def load_map(yaml_path):
    meta = yaml.safe_load(open(yaml_path))
    img = cv2.imread(os.path.join(os.path.dirname(yaml_path), meta["image"]), cv2.IMREAD_GRAYSCALE)
    return np.flipud(img) == 254, meta["resolution"], meta["origin"][:2]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs")
    ap.add_argument("house")
    ap.add_argument("--out", default="docs/media")
    ap.add_argument("--speed", type=float, default=16.0, help="sim seconds per video second")
    ap.add_argument("--gif-width", type=int, default=560)
    a = ap.parse_args()

    houses = yaml.safe_load(open(os.path.join(REPO, "config", "houses.yaml")))
    info = houses[a.house]
    result = json.load(open(os.path.join(a.runs, a.house + ".json")))
    # the true pose when the monitor recorded it (<house>_truth.csv), else the localized one
    truth = os.path.join(a.runs, a.house + "_truth.csv")
    trail_file = truth if os.path.exists(truth) else os.path.join(a.runs, a.house + "_trail.csv")
    trail = np.array(
        [[float(v) for v in r] for r in list(csv.reader(open(trail_file)))[1:]]
    )
    free, res, (ox, oy) = load_map(os.path.join(REPO, "maps", a.house + ".yaml"))
    brush = disc(result["clean_width_m"] / 2 / res)
    to_cell = lambda x, y: (int((y - oy) / res), int((x - ox) / res))  # noqa: E731
    reach = reachable_floor(
        free, to_cell(*trail[0, 1:]), math.ceil(result["robot_radius_m"] / res), result["clean_width_m"] / 2 / res
    )

    frames = {
        c: sorted(glob.glob(os.path.join(a.runs, a.house + "_frames", c, "*.jpg")))
        for c in ("overhead_cam", "hero_cam")
    }
    stamp = lambda p: float(os.path.basename(p)[:-4])  # noqa: E731
    over = frames["overhead_cam"]
    t0, t1 = trail[0, 0], trail[-1, 0]
    h, w = cv2.imread(over[0]).shape[:2]
    project = projector(info["overhead_cam"]["pose"], info["overhead_cam"]["hfov"], w, h)
    # Floor cells -> overhead pixels, once.
    cells = np.argwhere(free)
    px = (
        project(np.c_[ox + (cells[:, 1] + 0.5) * res, oy + (cells[:, 0] + 0.5) * res, np.zeros(len(cells))])
        .round()
        .astype(int)
    )
    ok = (px[:, 0] >= 0) & (px[:, 0] < w) & (px[:, 1] >= 0) & (px[:, 1] < h)
    cells, px = cells[ok], px[ok]
    dot = max(1, int(math.ceil(abs(project([[0, 0, 0]])[0, 0] - project([[res, 0, 0]])[0, 0]))))

    swept = np.zeros_like(free)
    i = 0
    hero_i = 0
    fps = 25
    out_frames = []
    times = np.arange(t0, t1 + 1e-6, a.speed / fps)
    over_i = 0
    for t in times:
        while i < len(trail) and trail[i, 0] <= t:
            paint(swept, *to_cell(*trail[i, 1:]), brush)
            i += 1
        while over_i + 1 < len(over) and stamp(over[over_i + 1]) <= t:
            over_i += 1
        img = cv2.imread(over[over_i])
        mask = np.zeros((h, w), np.uint8)
        hit = swept[cells[:, 0], cells[:, 1]]
        for u, v in px[hit]:
            mask[v : v + dot, u : u + dot] = 255
        mask = cv2.dilate(mask, np.ones((3, 3), np.uint8))
        layer = img.copy()
        layer[mask > 0] = PAINT
        img = cv2.addWeighted(layer, 0.45, img, 0.55, 0)
        j = max(0, i - int(30 / np.diff(trail[:, 0]).mean()))  # trail of the last 30 s
        path = project(np.c_[trail[j:i, 1:], np.zeros(i - j)]).round().astype(np.int32)
        if len(path) > 1:
            cv2.polylines(img, [path], False, TRAIL, 2, cv2.LINE_AA)
            cv2.circle(img, tuple(path[-1]), 7, (255, 255, 255), -1, cv2.LINE_AA)
            cv2.circle(img, tuple(path[-1]), 7, TRAIL, 2, cv2.LINE_AA)
        if frames["hero_cam"]:
            while hero_i + 1 < len(frames["hero_cam"]) and stamp(frames["hero_cam"][hero_i + 1]) <= t:
                hero_i += 1
            hero = cv2.resize(cv2.imread(frames["hero_cam"][hero_i]), (w // 4, h // 4), interpolation=cv2.INTER_AREA)
            y0, x0 = h - hero.shape[0] - 16, w - hero.shape[1] - 16
            cv2.rectangle(img, (x0 - 3, y0 - 3), (x0 + hero.shape[1] + 2, y0 + hero.shape[0] + 2), (255, 255, 255), -1)
            img[y0 : y0 + hero.shape[0], x0 : x0 + hero.shape[1]] = hero
        cov = (swept & reach).sum() / reach.sum()
        img = np.vstack([np.full((54, w, 3), (235, 240, 238), np.uint8), img])  # header above the picture
        cv2.putText(img, info["title"].replace("·", "-"), (18, 36), cv2.FONT_HERSHEY_DUPLEX, 0.9, INK, 1, cv2.LINE_AA)
        label = f"swept {cov:5.1%} of reachable floor   t = {t - t0:4.0f} s (sim)"
        size = cv2.getTextSize(label, cv2.FONT_HERSHEY_DUPLEX, 0.75, 1)[0]
        cv2.putText(img, label, (w - size[0] - 18, 35), cv2.FONT_HERSHEY_DUPLEX, 0.75, INK, 1, cv2.LINE_AA)
        out_frames.append(img)
    end = out_frames[-1].copy()
    lines = [
        f"{result['swept_floor_m2']:.1f} m2 swept",
        f"{result['coverage_of_reachable']:.1%} of reachable floor",
        f"{result['sim_time_s'] / 60:.0f} min, {result['path_length_m']:.0f} m driven",
    ]
    h = end.shape[0]
    box = (w // 2 - 230, h // 2 - 95, w // 2 + 230, h // 2 + 95)
    shade = end.copy()
    cv2.rectangle(shade, box[:2], box[2:], (235, 240, 238), -1)
    end = cv2.addWeighted(shade, 0.85, end, 0.15, 0)
    for k, text in enumerate(lines):
        size = cv2.getTextSize(text, cv2.FONT_HERSHEY_DUPLEX, 1.0, 1)[0]
        cv2.putText(end, text, (w // 2 - size[0] // 2, h // 2 - 40 + 50 * k), cv2.FONT_HERSHEY_DUPLEX, 1.0, INK, 1, cv2.LINE_AA)
    out_frames += [out_frames[-1]] * fps + [end] * fps * 3  # hold the last frame, then the totals

    os.makedirs(a.out, exist_ok=True)
    mp4 = os.path.join(a.out, a.house + ".mp4")
    ffmpeg = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", "960x580", "-r", str(fps),
         "-i", "-", "-c:v", "libx264", "-crf", "28", "-preset", "slow", "-pix_fmt", "yuv420p", "-movflags", "+faststart", mp4],
        stdin=subprocess.PIPE,
    )  # fmt: skip
    for f in out_frames:
        ffmpeg.stdin.write(cv2.resize(f, (960, 580), interpolation=cv2.INTER_AREA).tobytes())
    ffmpeg.stdin.close()
    if ffmpeg.wait():
        raise RuntimeError("ffmpeg failed")
    gw = a.gif_width
    gh = int(round(h * gw / w))
    gif_frames = [
        cv2.cvtColor(cv2.resize(f, (gw, gh), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB) for f in out_frames[::5]
    ]
    gif = os.path.join(a.out, a.house + ".gif")
    from PIL import Image

    pics = [Image.fromarray(f).convert("P", palette=Image.ADAPTIVE, colors=128) for f in gif_frames]
    pics[0].save(gif, save_all=True, append_images=pics[1:], duration=200, loop=0, optimize=True)
    final = out_frames[-1 - 3 * fps]  # last frame before the totals card
    cv2.imwrite(os.path.join(a.out, a.house + "_final.jpg"), final, [cv2.IMWRITE_JPEG_QUALITY, 88])
    print(
        f"{mp4} ({os.path.getsize(mp4) / 1e6:.1f} MB), {gif} ({os.path.getsize(gif) / 1e6:.1f} MB), coverage {cov:.1%}"
    )


if __name__ == "__main__":
    main()
