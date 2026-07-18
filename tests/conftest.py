from __future__ import annotations

import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "src"
ROS_SRC = ROOT / "ros2_ws" / "src" / "sn15_bringup"
PATROL_SRC = ROOT / "ros2_ws" / "src" / "sn15_patrol"

for path in (SRC, ROS_SRC, PATROL_SRC):
    path_text = str(path)
    if path_text not in sys.path:
        sys.path.insert(0, path_text)
