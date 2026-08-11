# Husky Bag Data — 101 Guide

A plain-language recap of what's on this drive, what we did to it, and where to go next.

## 1. What is this data?

This drive holds sensor recordings from a **Husky robot** (a wheeled research
robot made by Clearpath Robotics). When a robot like this runs, all its
sensors — LiDAR, camera, IMU (motion sensor), GPS, wheel odometry, motion
capture — get recorded into a single file called a **bag**. A bag is just a
timestamped log of every message every sensor published during the run, so
you can "replay" or analyze the run later without needing the robot.

There are two bag formats on this drive, from two different robot setups:

- **ROS 1 `.bag` files** — the older, classic format. One file per run.
  - `2024-08-19-17-38-00/`
  - `2024-08-22-14-21-19/`
  - `2024-08-23-11-45-39/`

  Each of these folders also has some topics already exported to `.csv`
  (IMU, mocap pose, filtered odometry, and the raw Velodyne LiDAR points).

- **ROS 2 `mcap` bag** — the newer format, used by a different Husky
  ("a200_0000") with a full sensor suite (camera color+depth, 3D LiDAR, GPS,
  IMU, odometry).
  - `husky_run/husky_run_0.mcap` + `metadata.yaml`

A "topic" is just a named channel of messages, e.g. `/velodyne_points` is
every LiDAR scan, `/odometry/filtered` is the robot's estimated position over
time, etc.

## 2. What we found and fixed

The `husky_run_0.mcap` file was **corrupted**: it was exactly 4,294,967,295
bytes, which is the maximum file size allowed on a FAT32-formatted disk. That's
not a coincidence — it means the file got cut off at some point when it
passed through a FAT32 drive, even though it now lives on this APFS
(Mac-native) drive.

The good news: a complete, untruncated copy was sitting compressed in
`husky_run.tar.xz` (the original was ~11.9 GB, compressed down to ~930 MB).
We extracted it, which replaced the broken file with the real one. It now
reads correctly and matches its own metadata (17.8 seconds, 5,639 messages).

## 3. Environment we set up

We created a dedicated **conda environment** called `husky_bag` so this
work doesn't interfere with your other Python projects. It has:

- [`rosbags`](https://pypi.org/project/rosbags/) — reads *both* ROS1 `.bag`
  and ROS2 `mcap` files in pure Python, no ROS installation required
- `mcap` — low-level mcap file support
- `pandas`, `numpy`, `matplotlib` — for turning sensor data into tables and
  plots
- `jupyter` — for interactive, notebook-style exploration

To use it in a terminal:

```bash
conda activate husky_bag
```

## 4. What's in `analysis/`

- **`husky_bags.py`** — reusable helper functions:
  - `discover_bags(root)` — find every bag on the drive
  - `summarize(bag_path)` — print a bag's duration, topics, and message counts
  - `topic_to_dataframe(bag_path, topic)` — turn a topic (e.g. odometry) into
    a pandas table
  - `pointcloud2_to_array(msg)` — turn one LiDAR scan into a numpy array of
    x/y/z points
  - `first_message(bag_path, topic)` — grab just one message from a topic,
    useful for a quick peek

- **`demo.py`** — a runnable example that uses all of the above: it
  summarizes every bag, plots a trajectory from the Aug 22 run, and decodes
  one LiDAR frame from both bag formats.

- **`trajectory_2024-08-22.png`** — output of `demo.py`: the robot's path
  (x/y position over time) during that run, from the filtered odometry.

- **`sync_mocap_odom.py`** — aligns the OptiTrack mocap pose (ground truth)
  with `/odometry/filtered` for all three ROS1 runs and measures drift. Mocap
  lives in the OptiTrack "world" frame and odometry lives in the "odom" frame
  (which `robot_localization` always resets to the origin at the start of a
  run), so the script rigidly aligns mocap's first pose onto odometry's first
  pose before comparing — otherwise the two trajectories aren't even in the
  same coordinate frame. It interpolates mocap (higher rate) onto the
  odometry timestamps (linear for position, slerp for orientation), then
  computes position/heading error per timestamp. Outputs, per run, an overlay
  trajectory + error-over-time plot (`mocap_vs_odom_<run>.png`) and a summary
  table (`mocap_vs_odom_summary.csv`).

  **Results:** odometry tracks mocap well on 2024-08-22 (mean error 0.19 m,
  RMSE 0.21 m over a 70 s run) and reasonably on 2024-08-23 (mean 0.46 m,
  RMSE 0.52 m over 78 s, `Husky2` rigid body). The 2024-08-19 run is a clear
  outlier: error grows unbounded to ~26 m and heading error swings past 90°,
  while mocap shows the robot looped tightly in a ~2×2 m area the whole time
  — i.e. the wheels were turning (and odometry integrating that as motion)
  without the robot actually translating that much, consistent with wheel
  slip or the robot being partially stuck/lifted during that recording.
  Worth checking notes from that session if you want to know what was
  physically happening.

- **`lidar_map.py`** — builds a top-down LiDAR floor-plan map per run by
  transforming every `/velodyne_points` scan into the mocap "world" frame
  (using the mocap pose interpolated to each scan's timestamp) and
  accumulating all points into a 2D log-scaled hit-count histogram. Unlike
  `sync_mocap_odom.py`, this maps straight onto mocap's own frame - no
  odometry involved at all - so it produces a clean map even for the
  2024-08-19 run despite that run's odometry diverging badly. It assumes the
  Velodyne sensor frame is coincident with the mocap-tracked body frame (no
  `/tf` was recorded to get the real extrinsic), which shows up as a
  constant few-cm blur rather than drift. Outputs `lidar_map_<run>.png` per
  run - walls and furniture show up as sharp bright edges; the small white
  gap around the robot path is the near-field cutoff (points closer than
  0.3 m are dropped as robot self-hits).

To re-run the demo:

```bash
conda activate husky_bag
cd "/Volumes/BERNA DRIVE/Husky_LaR/analysis"
python3 demo.py
```

## 5. How to see results

- **Static plots** (like `trajectory_2024-08-22.png`): open with `open <file.png>`
  or double-click in Finder.
- **Interactive exploration**: run `jupyter lab` from inside the `husky_bag`
  env and `import husky_bags` in a notebook — lets you re-run things and see
  tables/plots inline without re-saving files each time.

## 6. Possible next steps

- **Visual 3D playback** — the Python tools above are great for extracting
  numbers, but they don't give you a real 3D scene. For that,
  [Foxglove Studio](https://foxglove.dev/) (a free desktop app) can open
  `.bag`/`mcap` files directly and let you scrub through time watching the
  point cloud, camera feed, and trajectory together. No extra setup beyond
  installing the app.
- **Export more topics to CSV** — only a few topics were pre-exported; the
  `topic_to_dataframe()` helper can pull out anything else you need (e.g.
  camera info, GPS fixes, tf transforms).
- **Investigate the 2024-08-19 odometry anomaly** — position error there
  grows unbounded to ~26 m while mocap shows the robot barely translating,
  consistent with wheel slip or the robot being stuck/lifted. Worth
  cross-checking `/husky_velocity_controller/odom` (raw wheel odometry,
  pre-EKF) or IMU angular velocity against commanded velocity for that run.
- **3D (not just top-down) mapping** — `lidar_map.py` currently histograms
  x/y only; extending to a voxel grid or coloring by z would show vertical
  structure (tables, shelves) instead of flattening everything to 2D.
- **Housekeeping** — now that `husky_run_0.mcap` is fixed and verified, the
  931 MB `husky_run.tar.xz` archive is redundant (it's just the same data,
  compressed). You could delete it to reclaim space, but there's no rush
  since the drive has plenty of free room.
- **Full ROS stack** (only if you end up needing it) — if a future task
  requires actually publishing this data onto live ROS topics (e.g. for
  `rviz2` or your own ROS nodes), that needs a real ROS install, which is
  usually done via Docker on macOS. Not needed for anything we've done so far.
