"""
Reusable helpers for reading Husky ROS1 (.bag) and ROS2 (mcap) recordings
with the `rosbags` library. AnyReader handles both formats transparently -
you just point it at a .bag file or a directory containing metadata.yaml.

Env: conda activate husky_bag
"""
from pathlib import Path

import numpy as np
import pandas as pd
from rosbags.highlevel import AnyReader

# datatype codes from sensor_msgs/PointField -> numpy dtype
_POINTFIELD_DTYPES = {
    1: np.int8, 2: np.uint8, 3: np.int16, 4: np.uint16,
    5: np.int32, 6: np.uint32, 7: np.float32, 8: np.float64,
}


def discover_bags(root: Path) -> list[Path]:
    """Find ROS1 .bag files and ROS2 mcap bag directories under root."""
    bags = []
    for p in sorted(root.iterdir()):
        if p.is_file() and p.suffix == ".bag":
            bags.append(p)
        elif p.is_dir() and (p / "metadata.yaml").exists():
            bags.append(p)
        elif p.is_dir():
            bags.extend(sorted(p.glob("*.bag")))
    return bags


def summarize(bag_path: Path) -> None:
    """Print duration, message count, and per-topic counts for one bag."""
    with AnyReader([bag_path]) as reader:
        print(f"{bag_path.name}  ({reader.duration / 1e9:.1f}s, {reader.message_count} msgs)")
        for conn in sorted(reader.connections, key=lambda c: c.topic):
            print(f"    {conn.topic:45s} {conn.msgtype:35s} n={conn.msgcount}")


def flatten_msg(msg, prefix: str = "") -> dict:
    """Recursively flatten a deserialized ROS message into a flat dict,
    e.g. Odometry -> {'pose.pose.position.x': ..., 'twist.twist.linear.x': ...}.
    Leaf values (numbers, strings, arrays) are kept as-is.
    """
    out = {}
    fields = getattr(type(msg), "__dataclass_fields__", None)
    if not fields:
        return {prefix.rstrip("."): msg}
    for name in fields:
        if name == "__msgtype__":
            continue
        key = f"{prefix}{name}"
        val = getattr(msg, name)
        if getattr(type(val), "__dataclass_fields__", None):
            out.update(flatten_msg(val, key + "."))
        else:
            out[key] = val
    return out


def topic_to_dataframe(bag_path: Path, topic: str) -> pd.DataFrame:
    """Decode every message on `topic` into one row of a DataFrame."""
    rows = []
    with AnyReader([bag_path]) as reader:
        conns = [c for c in reader.connections if c.topic == topic]
        if not conns:
            available = sorted(c.topic for c in reader.connections)
            raise ValueError(f"topic {topic!r} not in {bag_path.name}. Available: {available}")
        for conn, timestamp, rawdata in reader.messages(connections=conns):
            msg = reader.deserialize(rawdata, conn.msgtype)
            row = flatten_msg(msg)
            row["bag_timestamp_ns"] = timestamp
            rows.append(row)
    return pd.DataFrame(rows)


def pointcloud2_to_array(msg) -> np.ndarray:
    """Decode a sensor_msgs/PointCloud2 message into a numpy structured
    array with one field per channel (x, y, z, intensity, ...)."""
    names, formats, offsets = [], [], []
    for f in msg.fields:
        dtype = _POINTFIELD_DTYPES[f.datatype]
        itemsize = np.dtype(dtype).itemsize
        for i in range(f.count):
            names.append(f.name if f.count == 1 else f"{f.name}_{i}")
            formats.append(dtype)
            offsets.append(f.offset + i * itemsize)
    struct_dtype = np.dtype({"names": names, "formats": formats,
                              "offsets": offsets, "itemsize": msg.point_step})
    n_points = msg.width * msg.height
    return np.frombuffer(msg.data, dtype=struct_dtype, count=n_points)


def load_mocap_pose_csv(path: Path) -> pd.DataFrame:
    """Load a geometry_msgs/PoseStamped CSV export (e.g. NatNet mocap pose)
    into a tidy DataFrame with `t` (float seconds) + position/orientation
    columns. The raw CSV header has colliding names (x/y/z appear twice, for
    position then orientation), so columns are picked by position."""
    raw = pd.read_csv(path)
    df = pd.DataFrame({
        "t": raw["secs"] + raw["nsecs"] * 1e-9,
        "position_x": raw.iloc[:, 9],
        "position_y": raw.iloc[:, 10],
        "position_z": raw.iloc[:, 11],
        "orientation_x": raw.iloc[:, 13],
        "orientation_y": raw.iloc[:, 14],
        "orientation_z": raw.iloc[:, 15],
        "orientation_w": raw.iloc[:, 16],
    })
    return df.sort_values("t").reset_index(drop=True)


def load_odometry_csv(path: Path) -> pd.DataFrame:
    """Load a nav_msgs/Odometry CSV export (e.g. /odometry/filtered) into
    the same tidy shape as load_mocap_pose_csv (position picked by column
    index for the same reason)."""
    raw = pd.read_csv(path)
    df = pd.DataFrame({
        "t": raw["secs"] + raw["nsecs"] * 1e-9,
        "position_x": raw.iloc[:, 11],
        "position_y": raw.iloc[:, 12],
        "position_z": raw.iloc[:, 13],
        "orientation_x": raw.iloc[:, 15],
        "orientation_y": raw.iloc[:, 16],
        "orientation_z": raw.iloc[:, 17],
        "orientation_w": raw.iloc[:, 18],
    })
    return df.sort_values("t").reset_index(drop=True)


def first_message(bag_path: Path, topic: str):
    """Grab just the first deserialized message on a topic (e.g. to peek
    at a single PointCloud2/Image frame without loading the whole topic)."""
    with AnyReader([bag_path]) as reader:
        conns = [c for c in reader.connections if c.topic == topic]
        for conn, timestamp, rawdata in reader.messages(connections=conns):
            return reader.deserialize(rawdata, conn.msgtype)
    raise ValueError(f"no messages on {topic!r} in {bag_path.name}")
