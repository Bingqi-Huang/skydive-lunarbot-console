"""Phase 2 Drop-in Adapter: AgileX Ranger Mini + Official Navigation ROS Bridge.

When connecting to the physical Ubuntu onboard PC, implement this adapter inside the
existing ROS 1 (Noetic) or ROS 2 (Humble) environment so ``robot_portal`` stays the sole
process touching ROS and zero ROS dependencies ever leak onto the Mac.

Expected ROS topics to verify after SSH'ing into the robot:
- Base velocity cmd : /cmd_vel (geometry_msgs/Twist) — verify 4WIS holonomic linear.y support
- SLAM pose         : TF map -> base_link (and /odom fallback)
- Occupancy map     : /map (nav_msgs/OccupancyGrid)
- LiDAR scan/cloud  : /scan (sensor_msgs/LaserScan) or /velodyne_points / /livox/lidar (PointCloud2)
- Nav goal          : /goal_pose (ROS 2 Nav2) or /move_base_simple/goal (ROS 1 move_base)
- Cameras           : /camera_scene/color/image_raw, /camera_left/..., /camera_right/... (+ depth)
"""

from __future__ import annotations

from typing import Any


class RosNavAdapter:
    """Placeholder skeleton for Phase 2 real-robot ROS integration."""

    def __init__(self, config: dict[str, Any]) -> None:
        self.config = config
        self.ros_distro = config.get("backend", {}).get("ros_distro", "humble")

    def connect(self) -> None:
        raise NotImplementedError(
            "Phase 2 real ROS adapter is a stub until robot topic names & ROS distro are confirmed."
        )
