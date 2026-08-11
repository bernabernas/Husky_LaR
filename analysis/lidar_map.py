"""
Build a top-down LiDAR floor-plan map for each ROS1 run by transforming
every Velodyne scan into the OptiTrack "world" frame using the mocap pose
(ground truth) at that scan's timestamp, then accumulating all points into a
2D occupancy histogram.

Mapping uses mocap directly (not /odometry/filtered), so map quality doesn't
depend on odometry drift at all - see sync_mocap_odom.py, whose alignment
step exists only because odometry's own frame needed reconciling with
mocap's. That's why this still produces a clean map for the 2024-08-19 run
even though its odometry diverged badly.

Simplifying assumption: the Velodyne sensor frame is treated as coincident
with the mocap-tracked rigid body frame. No lidar<->body extrinsic is
available (no /tf recorded in these bags). For a room-scale map this shows
up as a constant few-cm blur, not drift (unlike odometry, whose error
compounds over time).

Run:
    conda activate husky_bag
    python lidar_map.py
"""
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import LogNorm
from rosbags.highlevel import AnyReader
from scipy.spatial.transform import Rotation, Slerp

from husky_bags import load_mocap_pose_csv, pointcloud2_to_array

ROOT = Path(__file__).resolve().parent.parent  # .../Husky_LaR

# (run folder, mocap rigid-body name) - the OptiTrack rigid body was renamed
# "Husky2" for the third recording, see project memory.
RUNS = [
    ("2024-08-19-17-38-00", "Husky"),
    ("2024-08-22-14-21-19", "Husky"),
    ("2024-08-23-11-45-39", "Husky2"),
]

MIN_RANGE_M = 0.3   # drop points hitting the robot itself
MAX_RANGE_M = 6.0   # drop far/noisy multipath returns (these are room-scale runs)
BIN_SIZE_M = 0.03


def build_pose_lookup(mocap):
    """Return (t_min, t_max, pose_at) where pose_at(t) linearly interpolates
    position and slerps orientation from the mocap trajectory at time t."""
    t = mocap["t"].to_numpy()
    pos = mocap[["position_x", "position_y", "position_z"]].to_numpy()
    quat = mocap[["orientation_x", "orientation_y", "orientation_z", "orientation_w"]].to_numpy()
    slerp = Slerp(t, Rotation.from_quat(quat))

    def pose_at(query_t: float):
        xyz = np.array([np.interp(query_t, t, pos[:, i]) for i in range(3)])
        rot = slerp([query_t])[0]
        return xyz, rot

    return t[0], t[-1], pose_at


def map_run(run_dir: str, rigid_body: str) -> dict:
    base = ROOT / run_dir
    mocap = load_mocap_pose_csv(base / f"_slash_natnet_ros_slash_{rigid_body}_slash_pose.csv")
    t_min, t_max, pose_at = build_pose_lookup(mocap)

    bag_path = base / f"{run_dir}.bag"
    xs_parts, ys_parts = [], []
    n_scans = n_skipped = 0

    with AnyReader([bag_path]) as reader:
        conns = [c for c in reader.connections if c.topic == "/velodyne_points"]
        for conn, _, rawdata in reader.messages(connections=conns):
            msg = reader.deserialize(rawdata, conn.msgtype)
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if t < t_min or t > t_max:
                n_skipped += 1
                continue

            pos, rot = pose_at(t)
            pc = pointcloud2_to_array(msg)
            pts = np.column_stack([pc["x"], pc["y"], pc["z"]]).astype(np.float64)
            pts = pts[np.isfinite(pts).all(axis=1)]
            r = np.linalg.norm(pts, axis=1)
            pts = pts[(r > MIN_RANGE_M) & (r < MAX_RANGE_M)]

            world_pts = rot.apply(pts) + pos
            xs_parts.append(world_pts[:, 0])
            ys_parts.append(world_pts[:, 1])
            n_scans += 1

    xs = np.concatenate(xs_parts)
    ys = np.concatenate(ys_parts)
    print(f"  {n_scans} scans mapped, {n_skipped} skipped (outside mocap time range), {len(xs):,} points")

    return dict(
        run_dir=run_dir,
        xs=xs,
        ys=ys,
        traj_x=mocap["position_x"].to_numpy(),
        traj_y=mocap["position_y"].to_numpy(),
    )


def plot_map(result: dict, out_dir: Path) -> None:
    run_dir = result["run_dir"]
    xs, ys = result["xs"], result["ys"]

    margin = 1.0
    x_range = (xs.min() - margin, xs.max() + margin)
    y_range = (ys.min() - margin, ys.max() + margin)
    n_bins_x = max(1, int((x_range[1] - x_range[0]) / BIN_SIZE_M))
    n_bins_y = max(1, int((y_range[1] - y_range[0]) / BIN_SIZE_M))

    hist, _, _ = np.histogram2d(xs, ys, bins=[n_bins_x, n_bins_y], range=[x_range, y_range])
    hist = np.ma.masked_equal(hist.T, 0)  # imshow wants [row=y, col=x]; hide empty cells

    cmap = plt.get_cmap("inferno").copy()
    cmap.set_bad("white")

    fig, ax = plt.subplots(figsize=(8, 7))
    im = ax.imshow(hist, origin="lower", extent=[*x_range, *y_range], cmap=cmap, norm=LogNorm())
    fig.colorbar(im, ax=ax, label="lidar hits per cell (log)")
    ax.plot(result["traj_x"], result["traj_y"], color="cyan", linewidth=0.8, alpha=0.8, label="robot path (mocap)")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title(f"LiDAR floor-plan map: {run_dir}")
    ax.axis("equal")
    ax.legend(loc="upper right", fontsize=8)

    out_png = out_dir / f"lidar_map_{run_dir}.png"
    fig.tight_layout()
    fig.savefig(out_png, dpi=180)
    plt.close(fig)
    print(f"  saved {out_png.name}")


def main():
    out_dir = Path(__file__).parent
    for run_dir, rigid_body in RUNS:
        print(f"=== {run_dir} (rigid body: {rigid_body}) ===")
        result = map_run(run_dir, rigid_body)
        plot_map(result, out_dir)
        print()


if __name__ == "__main__":
    main()
