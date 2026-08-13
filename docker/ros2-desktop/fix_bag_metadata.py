#!/usr/bin/env python3
"""Patch metadata.yaml files written by `rosbags-convert` so this Humble
build's `ros2 bag info`/`play` can parse them.

rosbags-convert writes `offered_qos_profiles: []` (a YAML list), but this
Humble build's C++ metadata reader expects that field as a plain string and
throws `yaml-cpp: error ...: bad conversion` on the list form. There's no
flag on rosbags-convert to control this — patch after the fact instead.

Usage: fix_bag_metadata.py <bag_dir_or_metadata.yaml> [more...]
"""
import sys
from pathlib import Path


def patch(path: Path) -> bool:
    if path.is_dir():
        path = path / "metadata.yaml"
    if not path.is_file():
        print(f"skip (not found): {path}")
        return False
    text = path.read_text()
    fixed = text.replace("offered_qos_profiles: []", "offered_qos_profiles: ''")
    if fixed != text:
        path.write_text(fixed)
        print(f"patched: {path}")
        return True
    print(f"already ok: {path}")
    return False


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    for arg in sys.argv[1:]:
        patch(Path(arg))
