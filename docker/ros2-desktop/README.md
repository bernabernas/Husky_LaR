# ROS2 + RViz2 desktop, in Docker, for macOS

A full ROS2 Humble desktop (rviz2 included) running in a container, viewed from
a normal browser tab via noVNC — no ROS install on the Mac itself, no XQuartz.
Built 2026-08-12 while setting this up for the first time; keep this folder as
the starting point next time rather than rediscovering the same gotchas.

## Why this shape

- **Docker, not RoboStack/conda**: chose to learn Docker+ROS properly rather
  than sidestep it with a conda-based ROS2 install.
- **noVNC (full virtual desktop in the container), not XQuartz X11
  forwarding**: RViz needs OpenGL *direct* rendering. XQuartz's X server only
  supports *indirect* GL, so rviz2 fails there with GLX/context-creation
  errors. Running a real desktop inside the container and streaming it as a
  video feed (noVNC) sidesteps the whole problem — rendering happens where
  OpenGL actually works.
- **ROS2, not ROS1**: ROS1 is EOL. Existing ROS1 `.bag` runs get converted to
  ROS2 `.mcap` with `rosbags-convert` (from the `husky_bag` conda env, see
  `../../analysis/`) rather than installing ROS1 as well.

## One-time host setup (macOS + Colima)

Docker here runs through **Colima** (`docker context` = `colima`), not Docker
Desktop. Colima only mounts `$HOME` into its VM by default — external drives
need an explicit mount, and it has to be the *parent* directory if any
component of the real path has a space in it:

```
colima stop
colima start --mount "$HOME:w" --mount "/Volumes:w"
```

(`/Volumes/BERNA DRIVE` directly does **not** work — Colima writes mounts into
the guest's `/etc/fstab`, and the space in "BERNA DRIVE" breaks fstab's
whitespace-delimited line parsing, so the mount silently no-ops. Mounting the
space-free parent `/Volumes` avoids the issue entirely.) This is saved in
`~/.colima/default/colima.yaml` and persists across `colima start`/`stop`, but
not if the VM is deleted.

## Running it

```
cd docker/ros2-desktop
docker compose up -d
```

Open **http://localhost:6080/vnc.html**, click Connect. Your data is at
`/home/ubuntu/husky_lar` inside the container.

Stop for the day (keeps everything installed) / resume:
```
docker compose stop
docker compose start   # or: docker start husky_ros2
```

## Gotchas, if this breaks again

- **Host directories with `700` permissions are unreadable by the container's
  `ubuntu` user** (uid 1000 ≠ your Mac user's uid). Fix once per directory:
  `sudo chmod -R o+rX <dir>` run *inside* the container (the mount is
  writable, so it propagates back to the real files on the drive).
- **Converted mcap bags fail to load** (`yaml-cpp: bad conversion` from
  `ros2 bag info`/`play`): run `fix_bag_metadata.py` on the converted bag
  directory after `rosbags-convert`. See that script's docstring for why.
- **rviz2 launches but renders nothing, no error**: almost always run it and
  `ros2 bag play` as the *same* container user. ROS2's default shared-memory
  transport is permission-isolated per Unix user — a publisher started as
  `root` (e.g. via `docker exec` without `-u ubuntu`) is invisible to a
  subscriber running as `ubuntu`, and vice versa. No error on either side,
  topics just carry zero messages. Looks identical to a QoS
  reliability/durability mismatch (check that too, but check *this* first —
  it's cheaper to rule out).
- **`ros2 bag info`/`play` only lists `sqlite3` as a valid storage id**: the
  `mcap` plugin isn't in the base image. Already baked into this folder's
  `Dockerfile`; if starting from the bare `tiryoh/ros2-desktop-vnc` image
  instead, `apt-get install ros-humble-rosbag2-storage-mcap`.
- **No `/tf` in this project's ROS1-derived data**: it was never recorded.
  Set RViz's Fixed Frame directly to a topic's `frame_id` (e.g. `velodyne` for
  `/velodyne_points`) instead of expecting a transform tree to connect frames.

## Reusing this for a different project

Copy this folder, then in `docker-compose.yml` change the `volumes:` host
path and the `container_name`. Everything else (Dockerfile, env vars,
security-opt, the gotchas above) is project-agnostic.
