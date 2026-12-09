#!/usr/bin/env python3
"""A* navigation node for TurtleBot3.

Combines module 2 (autonomous point-to-point navigation) and module 3
(multi-goal missions) using A* as the global planner and a pure-pursuit
controller that publishes ``geometry_msgs/Twist`` on ``/cmd_vel``.

Goals can come from:
  * RViz "2D Goal Pose"  -> ``/goal_pose``
  * a waypoint CSV       -> ``--ros-args -p waypoints_file:=...``
  * ``waypoints.csv`` recorded with ``record_waypoints`` (module 3)
"""

from __future__ import annotations

import csv
import json
import math
import time
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid, Path as PathMsg
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy)
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .astar import (PlannerConfig, astar_path, build_cost_grid, resample_path,
                    smooth_path)
from .grid_map import GridMap


@dataclass
class Goal:
    name: str
    x: float
    y: float
    yaw: float | None = None


def _wrap(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _quaternion_from_yaw(yaw: float) -> tuple[float, float, float, float]:
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def _distance(a: tuple[float, float], b: tuple[float, float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _path_length(points: list[tuple[float, float]]) -> float:
    return sum(_distance(p, q) for p, q in zip(points, points[1:]))


class AStarNavigator(Node):
    """Global A* planner + pure-pursuit local controller."""

    IDLE = 'IDLE'
    WAIT_POSE = 'WAIT_POSE'
    FOLLOWING = 'FOLLOWING'
    ALIGNING = 'ALIGNING'
    PAUSED = 'PAUSED'
    DONE = 'DONE'

    def __init__(self) -> None:
        super().__init__('astar_navigator')

        # ---------------------------------------------------------- parameters
        self.declare_parameter('map_yaml', '')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('robot_radius', 0.105)
        self.declare_parameter('safety_margin', 0.02)
        self.declare_parameter('inflation_radius', 0.32)
        self.declare_parameter('obstacle_penalty', 8.0)
        self.declare_parameter('allow_unknown', False)
        self.declare_parameter('allow_diagonal', True)
        self.declare_parameter('max_linear_speed', 0.15)
        self.declare_parameter('max_angular_speed', 1.2)
        self.declare_parameter('lookahead', 0.35)
        self.declare_parameter('goal_tolerance', 0.08)
        self.declare_parameter('yaw_tolerance', 0.12)
        self.declare_parameter('slow_radius', 0.60)
        self.declare_parameter('rotate_in_place_angle', 0.90)
        self.declare_parameter('goal_timeout', 180.0)
        self.declare_parameter('progress_timeout', 15.0)
        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('waypoints_file', '')
        self.declare_parameter('autostart', False)
        self.declare_parameter('loop', False)
        self.declare_parameter('enforce_goal_yaw', True)
        self.declare_parameter('pause_between_goals', 1.0)
        self.declare_parameter('max_replans', 3)
        self.declare_parameter('publish_debug_grid', False)
        self.declare_parameter('publish_map_cloud', True)
        self.declare_parameter('map_cloud_stride', 1)
        self.declare_parameter('publish_cmd_vel_stamped', True)
        self.declare_parameter('accept_goals', True)
        self.declare_parameter('log_dir', '')

        self.map_yaml = str(self.get_parameter('map_yaml').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.goal_tolerance = float(self.get_parameter('goal_tolerance').value)
        self.yaw_tolerance = float(self.get_parameter('yaw_tolerance').value)
        self.max_v = float(self.get_parameter('max_linear_speed').value)
        self.max_w = float(self.get_parameter('max_angular_speed').value)
        self.lookahead = float(self.get_parameter('lookahead').value)
        self.slow_radius = float(self.get_parameter('slow_radius').value)
        self.rotate_angle = float(
            self.get_parameter('rotate_in_place_angle').value)
        self.goal_timeout = float(self.get_parameter('goal_timeout').value)
        self.progress_timeout = float(
            self.get_parameter('progress_timeout').value)
        self.enforce_goal_yaw = bool(
            self.get_parameter('enforce_goal_yaw').value)
        self.accept_goals = bool(self.get_parameter('accept_goals').value)
        self.pause_between = float(
            self.get_parameter('pause_between_goals').value)
        self.max_replans = int(self.get_parameter('max_replans').value)

        self.config = PlannerConfig(
            robot_radius=float(self.get_parameter('robot_radius').value),
            safety_margin=float(self.get_parameter('safety_margin').value),
            inflation_radius=float(
                self.get_parameter('inflation_radius').value),
            obstacle_penalty=float(
                self.get_parameter('obstacle_penalty').value),
            allow_unknown=bool(self.get_parameter('allow_unknown').value),
            allow_diagonal=bool(self.get_parameter('allow_diagonal').value),
        )

        # ---------------------------------------------------------------- state
        self.map: GridMap | None = None
        self.cost: np.ndarray | None = None
        self.blocked: np.ndarray | None = None

        self.state = self.IDLE
        self.queue: deque[Goal] = deque()
        self.current_goal: Goal | None = None
        self.path: list[tuple[float, float]] = []
        self.path_index = 0
        self.results: list[list] = []
        self.replans = 0
        self.goal_start_time = 0.0
        self.pause_until = 0.0
        self.align_start_time = 0.0
        self.best_remaining = math.inf
        self.last_progress_time = 0.0
        self._last_status_time = 0.0

        # ------------------------------------------------------------ ROS I/O
        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.map_pub = self.create_publisher(
            OccupancyGrid, 'map', map_qos)
        self.path_pub = self.create_publisher(
            PathMsg, 'astar_path', map_qos)
        self.cost_pub = self.create_publisher(
            OccupancyGrid, 'astar_costmap', map_qos)
        self.cloud_pub = self.create_publisher(
            PointCloud2, 'astar_map_cloud', map_qos)
        self.status_pub = self.create_publisher(
            String, 'astar_status', 10)
        self.stamped_cmd = bool(
            self.get_parameter('publish_cmd_vel_stamped').value)
        cmd_type = TwistStamped if self.stamped_cmd else Twist
        self.cmd_pub = self.create_publisher(cmd_type, 'cmd_vel', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(
            PoseStamped, 'goal_pose', self._on_goal_pose, 10)
        self.create_subscription(
            PoseStamped, 'move_base_simple/goal', self._on_goal_pose, 10)

        # ------------------------------------------------------------- start-up
        self._deferred_start = math.inf
        self._deferred_goals: list[Goal] = []
        self._load_map(self.map_yaml)
        rate = float(self.get_parameter('control_rate').value)
        self.create_timer(1.0 / max(rate, 1.0), self._on_timer)

        waypoints_file = str(self.get_parameter('waypoints_file').value)
        autostart = bool(self.get_parameter('autostart').value)
        self.loop = bool(self.get_parameter('loop').value)
        self._mission_source = ''
        if waypoints_file:
            self._mission_source = waypoints_file
            if autostart:
                self._deferred_start = self._now() + 3.0
                self._deferred_goals = self._load_waypoints(waypoints_file)
            else:
                self.get_logger().info(
                    f'Waypoints ready in {waypoints_file}; '
                    'send RViz goal or set autostart:=true')
        else:
            self._deferred_start = math.inf
            self._deferred_goals = []

        self.get_logger().info(
            'A* navigator ready. Waiting for goals '
            '(RViz 2D Goal Pose or waypoints CSV).')

    # ---------------------------------------------------------------- helpers
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish_status(self, detail: str = '') -> None:
        remaining = math.inf
        if self.current_goal is not None and self.path:
            pose = self._lookup_pose()
            if pose is not None:
                remaining = _distance(
                    (pose[0], pose[1]),
                    (self.current_goal.x, self.current_goal.y))
        message = {
            'state': self.state,
            'goal': self.current_goal.name if self.current_goal else '',
            'x': self.current_goal.x if self.current_goal else None,
            'y': self.current_goal.y if self.current_goal else None,
            'remaining_m': None if math.isinf(remaining) else round(remaining, 3),
            'queue': len(self.queue),
            'replans': self.replans,
            'detail': detail,
        }
        self.status_pub.publish(String(data=json.dumps(message)))

    def _lookup_pose(self) -> tuple[float, float, float] | None:
        try:
            transform = self.tf_buffer.lookup_transform(
                self.frame_id, self.base_frame, Time())
        except TransformException:
            return None
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        return (translation.x, translation.y, _yaw_from_quaternion(rotation))

    # ------------------------------------------------------------------- map
    def _resolve_map(self, value: str) -> Path:
        if value:
            return Path(value).expanduser()
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory('tb3_astar_nav'))
        return share / 'maps' / 'turtlebot3_world.yaml'

    def _load_map(self, value: str) -> None:
        try:
            path = self._resolve_map(value)
            self.map = GridMap.from_yaml(path, frame_id=self.frame_id)
        except Exception as exc:  # noqa: BLE001 - surface any load problem
            self.get_logger().error(f'Cannot load map: {exc}')
            return

        self.cost, self.blocked = build_cost_grid(self.map, self.config)
        self.get_logger().info(
            f'Map {path} loaded: {self.map.width}x{self.map.height} cells, '
            f'{self.map.resolution:.3f} m/cell, origin '
            f'({self.map.origin[0]:.2f}, {self.map.origin[1]:.2f}, '
            f'{self.map.origin[2]:.2f})')
        self._publish_map()
        if bool(self.get_parameter('publish_map_cloud').value):
            self._publish_map_cloud()
        if bool(self.get_parameter('publish_debug_grid').value):
            self._publish_costmap()

    def _publish_map(self) -> None:
        if self.map is None:
            return
        msg = OccupancyGrid()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = self.map.resolution
        msg.info.width = self.map.width
        msg.info.height = self.map.height
        msg.info.origin.position.x = self.map.origin[0]
        msg.info.origin.position.y = self.map.origin[1]
        qx, qy, qz, qw = _quaternion_from_yaw(self.map.origin[2])
        msg.info.origin.orientation.x = qx
        msg.info.origin.orientation.y = qy
        msg.info.origin.orientation.z = qz
        msg.info.origin.orientation.w = qw
        # OccupancyGrid rows go bottom-up; the image is stored top-down.
        msg.data = np.flipud(self.map.occupancy).flatten().tolist()
        self.map_pub.publish(msg)

    def _publish_costmap(self) -> None:
        if self.map is None or self.cost is None:
            return
        msg = OccupancyGrid()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = self.map.resolution
        msg.info.width = self.map.width
        msg.info.height = self.map.height
        msg.info.origin.position.x = self.map.origin[0]
        msg.info.origin.position.y = self.map.origin[1]
        qx, qy, qz, qw = _quaternion_from_yaw(self.map.origin[2])
        msg.info.origin.orientation.z = qz
        msg.info.origin.orientation.w = qw
        debug = np.where(np.isfinite(self.cost),
                         (self.cost - 1.0) * 100.0 / max(
                             self.config.obstacle_penalty, 1e-6), 100)
        debug = np.clip(debug, 0, 100).astype(np.int8)
        msg.data = np.flipud(debug).flatten().tolist()
        self.cost_pub.publish(msg)

    def _publish_map_cloud(self) -> None:
        """Colored map point cloud for RViz (stable on all Mesa drivers)."""
        if self.map is None or self.cost is None:
            return
        stride = max(1, int(self.get_parameter('map_cloud_stride').value))
        rows, cols = np.nonzero(self.map.occupancy != -1)
        if stride > 1:
            keep = ((rows % stride) == 0) & ((cols % stride) == 0)
            rows, cols = rows[keep], cols[keep]
        if rows.size == 0:
            return

        resolution = self.map.resolution
        mx = (cols + 0.5) * resolution
        my = (self.map.height - rows - 0.5) * resolution
        cos_a = math.cos(self.map.origin[2])
        sin_a = math.sin(self.map.origin[2])
        xs = self.map.origin[0] + cos_a * mx - sin_a * my
        ys = self.map.origin[1] + sin_a * mx + cos_a * my

        values = self.map.occupancy[rows, cols]
        costs = self.cost[rows, cols]
        colors = np.full((rows.size, 3), 230, dtype=np.uint32)
        occupied = values >= 65
        colors[occupied] = (25, 25, 25)
        inflated = (~occupied) & np.isfinite(costs) & (costs > 1.001)
        colors[inflated] = (255, 170, 70)
        rgb = (colors[:, 0] << 16) | (colors[:, 1] << 8) | colors[:, 2]

        cloud = np.zeros(rows.size, dtype=[
            ('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<f4')])
        cloud['x'] = xs
        cloud['y'] = ys
        cloud['z'] = 0.01
        cloud['rgb'] = rgb.astype(np.uint32).view(np.float32)

        message = PointCloud2()
        message.header.frame_id = self.frame_id
        message.header.stamp = self.get_clock().now().to_msg()
        message.height = 1
        message.width = int(rows.size)
        message.fields = [
            PointField(name='x', offset=0,
                       datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4,
                       datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8,
                       datatype=PointField.FLOAT32, count=1),
            PointField(name='rgb', offset=12,
                       datatype=PointField.FLOAT32, count=1),
        ]
        message.is_bigendian = False
        message.point_step = 16
        message.row_step = 16 * int(rows.size)
        message.data = cloud.tobytes()
        message.is_dense = True
        self.cloud_pub.publish(message)

    # ------------------------------------------------------------- waypoints
    def _load_waypoints(self, path: str) -> list[Goal]:
        file_path = Path(path).expanduser()
        if not file_path.exists():
            self.get_logger().error(f'Waypoint file not found: {file_path}')
            return []
        goals: list[Goal] = []
        with file_path.open(newline='') as stream:
            for row in csv.DictReader(stream):
                if not row.get('x') or not row.get('y'):
                    continue
                yaw = row.get('yaw_rad')
                goals.append(Goal(
                    name=(row.get('name') or f'P{len(goals) + 1}').strip(),
                    x=float(row['x']),
                    y=float(row['y']),
                    yaw=float(yaw) if yaw not in (None, '') else None,
                ))
        self.get_logger().info(
            f'Loaded {len(goals)} waypoint(s) from {file_path}')
        return goals

    # ---------------------------------------------------------------- goals
    def _on_goal_pose(self, msg: PoseStamped) -> None:
        if not self.accept_goals:
            self.get_logger().info(
                'Goal ignored (accept_goals:=false, recording mode)')
            return
        goal = Goal(
            name='RViz',
            x=msg.pose.position.x,
            y=msg.pose.position.y,
            yaw=_yaw_from_quaternion(msg.pose.orientation),
        )
        self.get_logger().info(
            f'New RViz goal: x={goal.x:.2f}, y={goal.y:.2f}')
        self._abort_mission('replaced by a new RViz goal')
        self.start_mission([goal], source='goal_pose')

    def start_mission(self, goals: list[Goal], source: str = '') -> None:
        if not goals:
            self.get_logger().warning('Mission ignored: no goals')
            return
        self.queue = deque(goals)
        self.results = []
        self._mission_source = source
        self.get_logger().info(
            f'Mission started ({len(goals)} goal(s), source={source})')
        self._begin_next_goal()

    def _begin_next_goal(self) -> None:
        if not self.queue:
            self._end_mission()
            return
        self.current_goal = self.queue.popleft()
        self.replans = 0
        self.best_remaining = math.inf
        self.state = self.WAIT_POSE
        self._publish_status('waiting for TF')

    def _end_mission(self, aborted: str = '') -> None:
        self._stop()
        self.state = self.DONE
        self._publish_status('mission finished ' + aborted)
        self._write_log()
        success = bool(self.results) and all(
            row[4] == 'SUCCEEDED' for row in self.results)
        if (self.loop and success
                and Path(self._mission_source).is_file()):
            goals = self._load_waypoints(self._mission_source)
            if goals:
                self.start_mission(goals, source=self._mission_source)
                return
        self.get_logger().info('Mission finished')
        self.current_goal = None
        self.path = []
        self.state = self.IDLE

    def _abort_mission(self, reason: str) -> None:
        if self.state in (self.IDLE, self.DONE) and not self.results:
            self._stop()
            return
        self.get_logger().warning(f'Aborting mission: {reason}')
        self._end_mission(aborted=f'({reason})')

    def _finish_goal(self, status: str, message: str = '') -> None:
        self._stop()
        if self.current_goal is None:
            return
        duration = max(0.0, self._now() - self.goal_start_time)
        straight = _distance(
            (self.path[0][0], self.path[0][1]),
            (self.current_goal.x, self.current_goal.y)) if self.path else 0.0
        self.results.append([
            self.current_goal.name, self.current_goal.x, self.current_goal.y,
            self.current_goal.yaw if self.current_goal.yaw is not None else 0.0,
            status, round(duration, 2), round(_path_length(self.path), 2),
            round(straight, 2), message,
        ])
        self.get_logger().info(
            f'{self.current_goal.name}: {status} in {duration:.1f} s '
            f'({message})')
        self._publish_status(message)

        if status == 'SUCCEEDED' and self.queue:
            self.current_goal = None
            self.path = []
            self.state = self.PAUSED
            self.pause_until = self._now() + self.pause_between
            return
        if status != 'SUCCEEDED':
            self.get_logger().warning(
                'Mission stopped at first failed goal (module 3 rule)')
        self.current_goal = None
        self.path = []
        self._end_mission()

    # ------------------------------------------------------------- planning
    def _nearest_free_cell(self, row: int, col: int,
                           radius_m: float = 0.35) -> tuple[int, int] | None:
        assert self.cost is not None and self.map is not None
        radius = int(math.ceil(radius_m / self.map.resolution))
        best = None
        best_dist = math.inf
        for dr in range(-radius, radius + 1):
            for dc in range(-radius, radius + 1):
                nr, nc = row + dr, col + dc
                if not self.map.in_bounds(nr, nc):
                    continue
                if not np.isfinite(self.cost[nr, nc]):
                    continue
                dist = math.hypot(dr, dc)
                if dist < best_dist:
                    best, best_dist = (nr, nc), dist
        return best

    def _plan(self, goal: Goal,
              pose: tuple[float, float, float]) -> list[tuple[float, float]] | None:
        assert self.map is not None and self.cost is not None
        start_rc = self.map.world_to_grid(pose[0], pose[1])
        goal_rc = self.map.world_to_grid(goal.x, goal.y)

        if not self.map.in_bounds(*goal_rc):
            self.get_logger().error(
                f'{goal.name}: goal ({goal.x:.2f}, {goal.y:.2f}) is outside '
                'the map')
            return None
        if not np.isfinite(self.cost[goal_rc[0], goal_rc[1]]):
            snapped = self._nearest_free_cell(*goal_rc)
            if snapped is None:
                self.get_logger().error(
                    f'{goal.name}: goal is inside an obstacle and no free '
                    'cell is close enough')
                return None
            self.get_logger().warning(
                f'{goal.name}: goal cell blocked, snapped to nearest free cell')
            goal_rc = snapped

        if not np.isfinite(self.cost[start_rc[0], start_rc[1]]):
            snapped = self._nearest_free_cell(*start_rc)
            if snapped is None:
                self.get_logger().error(
                    'Robot pose is inside an obstacle; cannot plan')
                return None
            start_rc = snapped

        cells = astar_path(self.cost, start_rc, goal_rc, self.config)
        if cells is None:
            self.get_logger().error(f'{goal.name}: A* found no path')
            return None

        points = [self.map.grid_to_world(r, c) for r, c in cells]
        points[0] = (pose[0], pose[1])
        points[-1] = (goal.x, goal.y)
        smoothed = smooth_path(points, ~np.isfinite(self.cost), self.map)
        path = resample_path(smoothed, spacing=0.05)
        # Guarantee the controller starts exactly at the robot pose.
        path[0] = (pose[0], pose[1])
        return path

    def _begin_following(self, path: list[tuple[float, float]]) -> None:
        self.path = path
        self.path_index = 0
        self.state = self.FOLLOWING
        self.goal_start_time = self._now()
        self.best_remaining = math.inf
        self.last_progress_time = self.goal_start_time
        self._publish_path()
        self._publish_status('following A* path')
        self.get_logger().info(
            f'Plan for {self.current_goal.name}: {len(path)} points, '
            f'{_path_length(path):.2f} m')

    def _replan(self) -> bool:
        pose = self._lookup_pose()
        if pose is None or self.current_goal is None:
            return False
        self.replans += 1
        self.get_logger().warning(
            f'Replanning {self.current_goal.name} '
            f'({self.replans}/{self.max_replans})')
        path = self._plan(self.current_goal, pose)
        if path is None:
            return False
        self._begin_following(path)
        return True

    def _publish_path(self) -> None:
        msg = PathMsg()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in self.path:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.path_pub.publish(msg)

    # ------------------------------------------------------------- control
    def _send_velocity(self, linear: float, angular: float) -> None:
        if self.stamped_cmd:
            message = TwistStamped()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = self.base_frame
            message.twist.linear.x = linear
            message.twist.angular.z = angular
        else:
            message = Twist()
            message.linear.x = linear
            message.angular.z = angular
        self.cmd_pub.publish(message)

    def _stop(self) -> None:
        self._send_velocity(0.0, 0.0)

    def _nearest_index(self, x: float, y: float) -> int:
        best_index = self.path_index
        best_distance = math.inf
        last = min(len(self.path), self.path_index + 80)
        for index in range(self.path_index, last):
            dist = _distance(self.path[index], (x, y))
            if dist < best_distance:
                best_distance, best_index = dist, index
        if best_distance > 1.0:
            # The robot may have been pushed away; search the whole path.
            for index in range(len(self.path)):
                dist = _distance(self.path[index], (x, y))
                if dist < best_distance:
                    best_distance, best_index = dist, index
        return best_index

    def _lookahead_point(self, start: int) -> tuple[float, float]:
        accumulated = 0.0
        point = self.path[start]
        for index in range(start + 1, len(self.path)):
            segment = _distance(self.path[index], point)
            accumulated += segment
            point = self.path[index]
            if accumulated >= self.lookahead:
                break
        return point

    def _follow(self, x: float, y: float, yaw: float) -> None:
        if self.current_goal is None:
            return
        goal = self.current_goal
        dist_goal = math.hypot(goal.x - x, goal.y - y)

        if self._now() - self.goal_start_time > self.goal_timeout:
            self._finish_goal('TIMEOUT',
                              f'exceeded {self.goal_timeout:.0f} s')
            return

        if dist_goal < self.best_remaining - 0.05:
            self.best_remaining = dist_goal
            self.last_progress_time = self._now()
        elif self._now() - self.last_progress_time > self.progress_timeout:
            if self.replans < self.max_replans and self._replan():
                return
            self._finish_goal('STUCK',
                              f'no progress for {self.progress_timeout:.0f} s')
            return

        if dist_goal <= self.goal_tolerance:
            self._arrive(dist_goal)
            return

        index = self._nearest_index(x, y)
        self.path_index = index
        nearest = self.path[index]
        if _distance(nearest, (x, y)) > 0.75 and self.replans < self.max_replans:
            if self._replan():
                return

        target = self._lookahead_point(index)
        dx, dy = target[0] - x, target[1] - y
        cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
        local_x = cos_yaw * dx + sin_yaw * dy
        local_y = -sin_yaw * dx + cos_yaw * dy
        distance_lookahead = max(math.hypot(local_x, local_y), 1e-6)
        alpha = math.atan2(local_y, local_x)

        if abs(alpha) > self.rotate_angle and dist_goal > 0.30:
            linear = 0.0
            angular = _clamp(1.8 * alpha, -self.max_w, self.max_w)
        else:
            linear = self.max_v * max(0.20, 1.0 - abs(alpha) / 1.2)
            if dist_goal < self.slow_radius:
                linear *= max(0.25, dist_goal / self.slow_radius)
            angular = 2.0 * linear * math.sin(alpha) / distance_lookahead
            linear = _clamp(linear, 0.0, self.max_v)
            angular = _clamp(angular, -self.max_w, self.max_w)
        self._send_velocity(linear, angular)

    def _arrive(self, dist_goal: float) -> None:
        self._stop()
        if (self.enforce_goal_yaw and self.current_goal is not None
                and self.current_goal.yaw is not None):
            self.state = self.ALIGNING
            self.align_start_time = self._now()
            self._publish_status('final yaw alignment')
            return
        self._finish_goal('SUCCEEDED',
                          f'reached ({dist_goal * 100:.1f} cm)')

    def _align(self, yaw: float) -> None:
        if self.current_goal is None or self.current_goal.yaw is None:
            self._finish_goal('SUCCEEDED', 'reached')
            return
        error = _wrap(self.current_goal.yaw - yaw)
        if abs(error) < self.yaw_tolerance:
            self._stop()
            self._finish_goal('SUCCEEDED', 'reached with final yaw')
            return
        if self._now() - self.align_start_time > 12.0:
            self._stop()
            self._finish_goal('SUCCEEDED', 'reached, yaw alignment timed out')
            return
        self._send_velocity(0.0, _clamp(1.6 * error, -self.max_w, self.max_w))

    def _on_timer(self) -> None:
        if self.map is not None and self.state == self.IDLE:
            if self._now() >= self._deferred_start and self._deferred_goals:
                self._deferred_start = math.inf
                goals = self._deferred_goals
                self._deferred_goals = []
                self.start_mission(goals, source=self._mission_source)

        if self.state in (self.IDLE, self.DONE):
            return

        if self._now() - self._last_status_time >= 1.0:
            self._last_status_time = self._now()
            self._publish_status()

        if self.state == self.PAUSED:
            if self._now() >= self.pause_until:
                self._begin_next_goal()
            return

        pose = self._lookup_pose()
        if pose is None:
            self.state = self.WAIT_POSE
            self._publish_status('waiting for TF map->' + self.base_frame)
            return

        if self.state == self.WAIT_POSE:
            if self.current_goal is None:
                return
            path = self._plan(self.current_goal, pose)
            if path is None:
                self._finish_goal('NO_PATH', 'A* could not plan')
                return
            self._begin_following(path)
            return

        if self.state == self.FOLLOWING:
            self._follow(*pose)
        elif self.state == self.ALIGNING:
            self._align(pose[2])

    # ------------------------------------------------------------------ log
    def _write_log(self) -> None:
        if not self.results:
            return
        log_dir = str(self.get_parameter('log_dir').value).strip()
        if log_dir:
            directory = Path(log_dir).expanduser()
        else:
            base = Path(self._mission_source).expanduser()
            directory = base.parent if base.name else Path.cwd()
        if not directory.exists():
            directory = Path.cwd()
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        log_path = directory / f'astar_mission_log_{stamp}.csv'
        try:
            with log_path.open('w', newline='') as stream:
                writer = csv.writer(stream)
                writer.writerow([
                    'goal', 'x', 'y', 'yaw_rad', 'status', 'duration_s',
                    'path_length_m', 'straight_distance_m', 'message'])
                writer.writerows(self.results)
            self.get_logger().info(f'Mission log written to {log_path}')
        except OSError as exc:
            self.get_logger().error(f'Cannot write mission log: {exc}')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AStarNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node._stop()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
