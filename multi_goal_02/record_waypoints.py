#!/usr/bin/env python3
"""Record four clicked map points from RViz2 into waypoints.csv."""
import csv
from pathlib import Path

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node

OUT = Path.home() / 'multi_goal_02' / 'waypoints.csv'
TARGET_COUNT = 4


class WaypointRecorder(Node):
    def __init__(self):
        super().__init__('tb3_waypoint_recorder')
        self.points = []
        self.create_subscription(PointStamped, '/clicked_point', self.on_click, 10)
        print('RViz2: Fixed Frame = map, pilih tool Publish Point.')
        print('Klik 4 titik bebas: P1, P2, P3, P4 (berurutan).')

    def on_click(self, msg):
        if msg.header.frame_id != 'map':
            print('Abaikan klik: Fixed Frame harus map.')
            return
        if len(self.points) >= TARGET_COUNT:
            return
        name = f'P{len(self.points) + 1}'
        x, y = round(msg.point.x, 3), round(msg.point.y, 3)
        self.points.append([name, x, y, 0.0])
        print(f'Tersimpan: {name} = ({x:.3f}, {y:.3f}) m')

    def save(self):
        if not self.points:
            print('Tidak ada waypoint yang disimpan.')
            return
        OUT.parent.mkdir(parents=True, exist_ok=True)
        with OUT.open('w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['name', 'x', 'y', 'yaw_rad'])
            writer.writerows(self.points)
        print(f'Selesai: {OUT}')


def main():
    rclpy.init()
    node = WaypointRecorder()
    try:
        while rclpy.ok() and len(node.points) < TARGET_COUNT:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        print('Pengambilan titik dihentikan manual.')
    finally:
        node.save()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
