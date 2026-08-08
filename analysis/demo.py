"""
Demo: summarize every bag on the drive, plot a trajectory from a ROS1 bag,
and decode one lidar point cloud frame from each format (ROS1 + ROS2 mcap).

Run:
    conda activate husky_bag
    python demo.py
"""
from pathlib import Path

import matplotlib.pyplot as plt

from husky_bags import discover_bags, summarize, topic_to_dataframe, first_message, pointcloud2_to_array

ROOT = Path(__file__).resolve().parent.parent  # .../Husky_LaR

# 1. Summarize every bag found on the drive (both formats)
print("=== Bags found ===")
bags = discover_bags(ROOT)
for bag in bags:
    summarize(bag)
    print()

# 2. Plot a trajectory from one ROS1 run using filtered odometry
ros1_bag = ROOT / "2024-08-22-14-21-19" / "2024-08-22-14-21-19.bag"
df = topic_to_dataframe(ros1_bag, "/odometry/filtered")
fig, ax = plt.subplots()
ax.plot(df["pose.pose.position.x"], df["pose.pose.position.y"])
ax.set_xlabel("x [m]")
ax.set_ylabel("y [m]")
ax.set_title(f"Trajectory: {ros1_bag.parent.name}")
ax.axis("equal")
out_png = Path(__file__).parent / "trajectory_2024-08-22.png"
fig.savefig(out_png, dpi=150)
print(f"Saved trajectory plot -> {out_png}")

# 3. Decode one Velodyne point cloud frame (ROS1)
pc_msg = first_message(ros1_bag, "/velodyne_points")
pc = pointcloud2_to_array(pc_msg)
print(f"\nROS1 Velodyne frame: {pc.shape[0]} points, fields={pc.dtype.names}")
print(pc[:3])

# 4. Decode one lidar3d frame from the recovered ROS2 mcap bag
ros2_bag = ROOT / "husky_run"
pc2_msg = first_message(ros2_bag, "/a200_0000/sensors/lidar3d_0/points")
pc2 = pointcloud2_to_array(pc2_msg)
print(f"\nROS2 mcap lidar3d frame: {pc2.shape[0]} points, fields={pc2.dtype.names}")
print(pc2[:3])
