#!/usr/bin/env python3
"""Record waypoints from RViz2 into a CSV (module 3 workflow).

Two RViz tools can be used:

* ``Publish Point``  -> publishes ``/clicked_point`` (position only)
* ``2D Goal Pose``   -> publishes ``/goal_pose`` (position + heading)

Pick one with the ``source`` parameter::

    # Publish Point (default, same as the module 3 notes)
    ros2 run tb3_astar_nav record_waypoints --ros-args \
        -p output_file:=$HOME/multi_goal_02/waypoints.csv -p target_count:=4

    # 2D Goal Pose (position + final heading)
    ros2 run tb3_astar_nav record_waypoints --ros-args \
        -p source:=goal_pose -p target_count:=4

When ``source:=goal_pose`` and the navigator is also running, disable its
goal handling with ``accept_goals:=false`` so clicks are only recorded::

    ros2 launch tb3_astar_nav astar_nav.launch.py sim:=true accept_goals:=false

The default ``source:=both`` accepts either tool; a click from the tool that
does not match ``source`` is reported with a warning instead of being dropped
silently.
"""

from __future__ import annotations

import csv
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node


def _yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class WaypointRecorder(Node):
    def __init__(self) -> None:
        super().__init__('waypoint_recorder')
        self.declare_parameter(
            'output_file', str(Path.home() / 'multi_goal_02' / 'waypoints.csv'))
        self.declare_parameter('target_count', 4)
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('source', 'both')
        self.declare_parameter('yaw_mode', 'toward_next')
        self.declare_parameter('min_distance', 0.02)

        self.output_file = Path(
            str(self.get_parameter('output_file').value)).expanduser()
        self.target_count = int(self.get_parameter('target_count').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.source = str(self.get_parameter('source').value).lower()
        self.yaw_mode = str(self.get_parameter('yaw_mode').value)
        self.min_distance = float(self.get_parameter('min_distance').value)

        if self.source not in ('both', 'clicked_point', 'goal_pose'):
            raise ValueError(
                "source must be 'both', 'clicked_point' or 'goal_pose'")

        self.points: list[list] = []
        self.yaw_known: list[bool] = []
        self.saved = False
        self._last_warn = {'clicked_point': 0.0, 'goal_pose': 0.0}

        # Subscribe to both tools so we can tell the user which one to use
        # instead of silently ignoring clicks.
        self.create_subscription(
            PointStamped, 'clicked_point', self._on_click, 10)
        self.create_subscription(
            PoseStamped, 'goal_pose', self._on_pose, 10)

        active = {
            'both': 'Publish Point dan 2D Goal Pose',
            'clicked_point': 'Publish Point',
            'goal_pose': '2D Goal Pose',
        }[self.source]
        self.get_logger().info(f'Tool yang dipakai: {active}')

        self.get_logger().info(
            f'Fixed Frame must be "{self.frame_id}". '
            f'Record {self.target_count} point(s) to {self.output_file}')

    # ------------------------------------------------------------- callbacks
    def _warn_wrong_tool(self, kind: str, tool: str) -> None:
        now = time.monotonic()
        if now - self._last_warn[kind] < 5.0:
            return
        self._last_warn[kind] = now
        self.get_logger().warning(
            f'Klik dari "{tool}" diabaikan karena source:={self.source}. '
            f'Pakai tool yang benar, atau jalankan dengan source:=both.')

    def _on_click(self, msg: PointStamped) -> None:
        if self.source == 'goal_pose':
            self._warn_wrong_tool('clicked_point', 'Publish Point')
            return
        if msg.header.frame_id and msg.header.frame_id != self.frame_id:
            self.get_logger().warning(
                f'Ignored click in frame "{msg.header.frame_id}" '
                f'(expected "{self.frame_id}")')
            return
        self._add_point(msg.point.x, msg.point.y, None)

    def _on_pose(self, msg: PoseStamped) -> None:
        if self.source == 'clicked_point':
            self._warn_wrong_tool('goal_pose', '2D Goal Pose')
            return
        if msg.header.frame_id and msg.header.frame_id != self.frame_id:
            self.get_logger().warning(
                f'Ignored goal in frame "{msg.header.frame_id}" '
                f'(expected "{self.frame_id}")')
            return
        self._add_point(msg.pose.position.x, msg.pose.position.y,
                        _yaw_from_quaternion(msg.pose.orientation))

    def _add_point(self, x: float, y: float, yaw: float | None) -> None:
        if self.saved or len(self.points) >= self.target_count:
            return
        for other in self.points:
            if math.hypot(x - other[1], y - other[2]) < self.min_distance:
                self.get_logger().warning(
                    f'Ignored ({x:.2f}, {y:.2f}): too close to {other[0]}')
                return
        name = f'P{len(self.points) + 1}'
        self.points.append([name, round(x, 3), round(y, 3),
                            0.0 if yaw is None else round(yaw, 4)])
        self.yaw_known.append(yaw is not None)
        yaw_text = '' if yaw is None else f', yaw={yaw:+.2f} rad'
        self.get_logger().info(
            f'Saved {name} = ({x:.3f}, {y:.3f}) m{yaw_text}')
        if len(self.points) >= self.target_count:
            self._save()

    # ------------------------------------------------------------------ save
    def _fill_missing_yaws(self) -> None:
        count = len(self.points)
        for index, row in enumerate(self.points):
            if self.yaw_known[index]:
                continue
            if self.yaw_mode == 'zero' or count < 2:
                row[3] = 0.0
                continue
            # Prefer the heading towards the next unknown-yaw-free point.
            target = self.points[index + 1] if index + 1 < count \
                else self.points[index - 1]
            dx = target[1] - row[1]
            dy = target[2] - row[2]
            if index + 1 >= count:
                dx, dy = -dx, -dy
            row[3] = round(math.atan2(dy, dx), 4)

    def _save(self) -> None:
        if self.saved:
            return
        if not self.points:
            self.get_logger().warning('No waypoint recorded, nothing to save')
            return
        self._fill_missing_yaws()
        self.output_file.parent.mkdir(parents=True, exist_ok=True)
        with self.output_file.open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['name', 'x', 'y', 'yaw_rad'])
            writer.writerows(self.points)
        self.saved = True
        self.get_logger().info(
            f'{len(self.points)} waypoint(s) written to {self.output_file}')
        self.get_logger().info(
            'Run the mission with: ros2 launch tb3_astar_nav '
            f'astar_nav.launch.py autostart:=true '
            f'waypoints_file:={self.output_file}')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WaypointRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node._save()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
