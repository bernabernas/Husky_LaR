"""
Sync the OptiTrack/NatNet mocap pose (ground truth) with the /odometry/filtered
estimate for each ROS1 run, and measure how far the filtered odometry drifts
from ground truth over time.

Why this isn't just "plot both and compare x/y directly":
- Mocap poses live in the OptiTrack "world" frame (origin = wherever the
  cameras were calibrated).
- /odometry/filtered lives in the "odom" frame, whose origin robot_localization
  always resets to identity (0,0,0, no rotation) at the first message of a run.
So before comparing, the mocap trajectory is rigidly aligned (rotation +
translation only, no scale - both are metric) so its first pose lands at the
same origin/heading as odometry's first pose. After that, distances between
the two trajectories are meaningful.

Steps per run:
  1. Load mocap pose CSV and odometry/filtered CSV, build a real timestamp
     (secs + nsecs) and extract position + orientation (quaternion xyzw).
  2. Interpolate mocap onto the odometry timestamps (mocap is higher rate):
     linear interpolation for position, spherical (slerp) for orientation.
  3. Align: apply the rigid transform that maps mocap's first interpolated
     pose onto odometry's first pose (both are ~identity/origin by
     construction, but we compute it explicitly rather than assume it).
  4. Compute per-timestamp position error (Euclidean distance) and heading
     error (from orientation quaternions).
  5. Save an overlay trajectory plot + an error-over-time plot, and print
     summary stats (mean/RMSE/max position error).

Run:
    conda activate husky_bag
    python sync_mocap_odom.py
"""
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation, Slerp

ROOT = Path(__file__).resolve().parent.parent  # .../Husky_LaR

# (run folder, mocap rigid-body name) - the OptiTrack rigid body was renamed
# "Husky2" for the third recording, see project memory.
RUNS = [
    ("2024-08-19-17-38-00", "Husky"),
    ("2024-08-22-14-21-19", "Husky"),
    ("2024-08-23-11-45-39", "Husky2"),
]


def load_pose_csv(path: Path) -> pd.DataFrame:
    """Load a pose/odometry CSV exported from a ROS bag into a DataFrame with
    a `t` column (float seconds) and position/orientation columns."""
    df = pd.read_csv(path)
    df["t"] = df["secs"] + df["nsecs"] * 1e-9
    return df.sort_values("t").reset_index(drop=True)


def rigid_align(mocap_xyz: np.ndarray, mocap_quat: np.ndarray,
                 odom_xyz0: np.ndarray, odom_quat0: np.ndarray):
    """Return (R, t) such that R @ mocap_xyz[0] + t == odom_xyz0 and
    R composed with mocap_quat[0]'s rotation == odom_quat0's rotation.
    Applies that same transform to every row of mocap_xyz / mocap_quat.
    """
    R_mocap0 = Rotation.from_quat(mocap_quat[0])
    R_odom0 = Rotation.from_quat(odom_quat0)
    R_align = R_odom0 * R_mocap0.inv()

    aligned_xyz = R_align.apply(mocap_xyz - mocap_xyz[0]) + odom_xyz0
    aligned_rot = R_align * Rotation.from_quat(mocap_quat)
    return aligned_xyz, aligned_rot


def interpolate_mocap_to_odom_times(mocap: pd.DataFrame, odom_t: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Linearly interpolate mocap position and slerp mocap orientation onto
    the given odometry timestamps. Drops odom timestamps outside the mocap
    time range (can't extrapolate a rigid-body pose sensibly)."""
    m_t = mocap["t"].to_numpy()
    in_range = (odom_t >= m_t[0]) & (odom_t <= m_t[-1])
    odom_t = odom_t[in_range]

    pos_cols = ["position_x", "position_y", "position_z"]
    xyz = np.column_stack([np.interp(odom_t, m_t, mocap[c].to_numpy()) for c in pos_cols])

    quat_cols = ["orientation_x", "orientation_y", "orientation_z", "orientation_w"]
    slerp = Slerp(m_t, Rotation.from_quat(mocap[quat_cols].to_numpy()))
    quat = slerp(odom_t).as_quat()

    return odom_t, xyz, quat, in_range


def process_run(run_dir: str, rigid_body: str) -> dict:
    base = ROOT / run_dir
    mocap_path = base / f"_slash_natnet_ros_slash_{rigid_body}_slash_pose.csv"
    odom_path = base / "_slash_odometry_slash_filtered.csv"

    mocap_raw = load_pose_csv(mocap_path)
    odom_raw = load_pose_csv(odom_path)

    # pandas read the doubled "pose"/"position"/"orientation" header groups as
    # position.1/position.2-style or plain x/y/z depending on the file; the
    # mocap CSV has single position/orientation blocks so columns are just
    # x, y, z (position) then x, y, z, w (orientation), both literally named
    # "x","y","z" twice - disambiguate by column position instead of name.
    mocap = pd.DataFrame({
        "t": mocap_raw["t"],
        "position_x": mocap_raw.iloc[:, 9],
        "position_y": mocap_raw.iloc[:, 10],
        "position_z": mocap_raw.iloc[:, 11],
        "orientation_x": mocap_raw.iloc[:, 13],
        "orientation_y": mocap_raw.iloc[:, 14],
        "orientation_z": mocap_raw.iloc[:, 15],
        "orientation_w": mocap_raw.iloc[:, 16],
    })

    odom = pd.DataFrame({
        "t": odom_raw["t"],
        "position_x": odom_raw.iloc[:, 11],
        "position_y": odom_raw.iloc[:, 12],
        "position_z": odom_raw.iloc[:, 13],
        "orientation_x": odom_raw.iloc[:, 15],
        "orientation_y": odom_raw.iloc[:, 16],
        "orientation_z": odom_raw.iloc[:, 17],
        "orientation_w": odom_raw.iloc[:, 18],
    })

    odom_t_all = odom["t"].to_numpy()
    odom_t, mocap_xyz, mocap_quat, in_range = interpolate_mocap_to_odom_times(mocap, odom_t_all)
    odom_aligned_view = odom[in_range].reset_index(drop=True)

    odom_xyz = odom_aligned_view[["position_x", "position_y", "position_z"]].to_numpy()
    odom_quat = odom_aligned_view[["orientation_x", "orientation_y", "orientation_z", "orientation_w"]].to_numpy()

    mocap_xyz_aligned, mocap_rot_aligned = rigid_align(mocap_xyz, mocap_quat, odom_xyz[0], odom_quat[0])

    pos_error = np.linalg.norm(mocap_xyz_aligned - odom_xyz, axis=1)
    heading_error_deg = np.degrees(
        (mocap_rot_aligned.inv() * Rotation.from_quat(odom_quat)).magnitude()
    )
    t_rel = odom_t - odom_t[0]

    return dict(
        run_dir=run_dir,
        t=t_rel,
        mocap_xyz=mocap_xyz_aligned,
        odom_xyz=odom_xyz,
        pos_error=pos_error,
        heading_error_deg=heading_error_deg,
    )


def plot_run(result: dict, out_dir: Path) -> None:
    run_dir = result["run_dir"]

    fig, axes = plt.subplots(1, 2, figsize=(12, 5))
    ax = axes[0]
    ax.plot(result["mocap_xyz"][:, 0], result["mocap_xyz"][:, 1], label="mocap (aligned, ground truth)")
    ax.plot(result["odom_xyz"][:, 0], result["odom_xyz"][:, 1], label="/odometry/filtered", linestyle="--")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title(f"Trajectory: {run_dir}")
    ax.axis("equal")
    ax.legend()

    ax = axes[1]
    ax.plot(result["t"], result["pos_error"], color="tab:red")
    ax.set_xlabel("time [s]")
    ax.set_ylabel("position error [m]")
    ax.set_title("Mocap vs. filtered odometry error")

    fig.tight_layout()
    out_png = out_dir / f"mocap_vs_odom_{run_dir}.png"
    fig.savefig(out_png, dpi=150)
    plt.close(fig)
    print(f"  saved {out_png.name}")


def main():
    out_dir = Path(__file__).parent
    summary_rows = []
    for run_dir, rigid_body in RUNS:
        print(f"=== {run_dir} (rigid body: {rigid_body}) ===")
        result = process_run(run_dir, rigid_body)
        plot_run(result, out_dir)

        err = result["pos_error"]
        head_err = result["heading_error_deg"]
        summary_rows.append(dict(
            run=run_dir,
            n_samples=len(err),
            duration_s=result["t"][-1],
            mean_pos_err_m=err.mean(),
            rmse_pos_err_m=np.sqrt((err ** 2).mean()),
            max_pos_err_m=err.max(),
            mean_heading_err_deg=head_err.mean(),
            max_heading_err_deg=head_err.max(),
        ))
        print(f"  mean pos error: {err.mean():.3f} m  |  RMSE: {np.sqrt((err**2).mean()):.3f} m  |  max: {err.max():.3f} m")
        print(f"  mean heading error: {head_err.mean():.2f} deg  |  max: {head_err.max():.2f} deg")
        print()

    summary = pd.DataFrame(summary_rows)
    summary_path = out_dir / "mocap_vs_odom_summary.csv"
    summary.to_csv(summary_path, index=False)
    print(f"Summary saved -> {summary_path.name}")
    print(summary.to_string(index=False))


if __name__ == "__main__":
    main()
