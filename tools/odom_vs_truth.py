"""Compare wheel odometry and AMCL with Gazebo's true pose in a bag recorded during a run.

    python3 tools/odom_vs_truth.py ~/aspirante_ws/runs/probe/family_house --start 6.0 4.4

Prints, per wall-clock second of the run, how far the robot really moved and turned against what odometry
reported (slip shows as odometry moving or turning while the true pose does not), and AMCL's error.
Needs a ROS 2 environment (rosbag2_py). The start is the spawn pose, where odometry begins at 0.
"""

import argparse
import math

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    out = {"truth": [], "odom": [], "amcl": []}
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        t = stamp * 1e-9  # receive time: the bridged true poses carry no stamp
        if topic not in ("/ground_truth/poses", "/odom", "/amcl_pose"):
            continue
        m = deserialize_message(data, types[topic])
        if topic == "/ground_truth/poses":
            # shortcut: the bridge drops entity names; the robot is the only moving model, so entry 0
            tf = m.transforms[0]
            out["truth"].append((t, tf.transform.translation.x, tf.transform.translation.y, yaw(tf.transform.rotation)))
        else:
            p = m.pose.pose
            out["odom" if topic == "/odom" else "amcl"].append((t, p.position.x, p.position.y, yaw(p.orientation)))
    return {k: np.array(v) for k, v in out.items()}


def at(series, t):
    """Pose of a series at times t (nearest earlier sample)."""
    i = np.clip(np.searchsorted(series[:, 0], t) - 1, 0, len(series) - 1)
    return series[i, 1:]


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--start", type=float, nargs=2, required=True)
    ap.add_argument("--step", type=float, default=1.0)
    a = ap.parse_args()
    s = read(a.bag)
    truth, odom, amcl = s["truth"], s["odom"], s["amcl"]
    t = np.arange(max(truth[0, 0], odom[0, 0]), min(truth[-1, 0], odom[-1, 0]), a.step)
    tr, od = at(truth, t), at(odom, t)
    od_world = od + [a.start[0], a.start[1], 0.0]
    dtr, dod = np.diff(tr, axis=0), np.diff(od, axis=0)
    moved_true, moved_odom = np.hypot(dtr[:, 0], dtr[:, 1]), np.hypot(dod[:, 0], dod[:, 1])
    turn_true, turn_odom = np.degrees(wrap(dtr[:, 2])), np.degrees(wrap(dod[:, 2]))
    odom_err = np.hypot(*(od_world[:, :2] - tr[:, :2]).T)
    yaw_err = np.degrees(wrap(od[:, 2] - tr[:, 2]))
    amcl_err = np.hypot(*(at(amcl, t)[:, :2] - tr[:, :2]).T) if len(amcl) else np.full(len(t), np.nan)
    slip = (np.abs(moved_odom - moved_true) > 0.05) | (np.abs(turn_odom - turn_true) > 5)
    t0 = t[0]
    print(f"{len(t)} samples (wall-clock seconds); odometry error at the end {odom_err[-1]:.2f} m, "
          f"yaw {yaw_err[-1]:.1f} deg; AMCL error median {np.nanmedian(amcl_err):.2f} m, "
          f"max {np.nanmax(amcl_err):.2f} m")
    print(f"seconds where odometry and the true pose disagree (>5 cm or >5 deg): {int(slip.sum())}")
    print("   t  true x,y         moved true/odom  turned true/odom  odom err  yaw err  AMCL err")
    for i in np.flatnonzero(slip):
        j = i + 1
        print(f"{t[j] - t0:5.0f}  ({tr[j, 0]:5.2f}, {tr[j, 1]:5.2f})  {moved_true[i]:5.2f} / {moved_odom[i]:5.2f}"
              f"     {turn_true[i]:6.1f} / {turn_odom[i]:6.1f}    {odom_err[j]:5.2f}  {yaw_err[j]:6.1f}"
              f"   {amcl_err[j]:5.2f}")


if __name__ == "__main__":
    main()
