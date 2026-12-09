#!/usr/bin/env python3
"""Send sequential Nav2 goals and write one CSV row per goal."""
import argparse
import csv
import math
import time
from datetime import datetime
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.parameter import Parameter

BASE = Path.home() / 'multi_goal_02'
POINTS_FILE = BASE / 'waypoints.csv'


def load_points():
    with POINTS_FILE.open(newline='') as f:
        rows = list(csv.DictReader(f))
    return {
        row['name']: (float(row['x']), float(row['y']),
                      float(row['yaw_rad']))
        for row in rows
    }


def make_pose(nav, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--order', default='P1,P2,P3,P4')
    parser.add_argument('--timeout', type=float, default=180.0)
    args = parser.parse_args()
    points = load_points()
    order = [name.strip() for name in args.order.split(',')]
    if any(name not in points for name in order):
        raise ValueError('Nama titik tidak ditemukan di waypoints.csv')

    rclpy.init()
    nav = BasicNavigator()
    nav.set_parameters([Parameter('use_sim_time', value=True)])
    results = []
    print('Pastikan 2D Pose Estimate (AMCL) sudah benar di RViz2.')

    try:
        # Initial pose sudah diatur manual; jangan publish ulang.
        nav.waitUntilNav2Active(localizer='robot_localization')
        for name in order:
            x, y, yaw = points[name]
            print(f'GOAL {name}: x={x:.2f}, y={y:.2f}')
            t0 = time.monotonic()
            accepted = nav.goToPose(make_pose(nav, x, y, yaw))
            if not accepted:
                status = 'REJECTED'
            else:
                while not nav.isTaskComplete():
                    if time.monotonic() - t0 > args.timeout:
                        print('Timeout; membatalkan goal.')
                        nav.cancelTask()
                        break
                while not nav.isTaskComplete():
                    time.sleep(0.1)
                status = nav.getResult().name

            duration = round(time.monotonic() - t0, 2)
            results.append([name, x, y, yaw, status, duration])
            print(f'HASIL {name}: {status}; {duration:.2f} s')
            if status != TaskResult.SUCCEEDED.name:
                print('Misi dihentikan: periksa titik dan navigasi.')
                break
            time.sleep(2.0)  # Berhenti sejenak di setiap titik.
    except KeyboardInterrupt:
        print('Misi dihentikan pengguna.')
        nav.cancelTask()
    finally:
        BASE.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        log = BASE / f'mission_log_{stamp}.csv'
        with log.open('w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['goal', 'x', 'y', 'yaw_rad',
                             'status', 'duration_wall_s'])
            writer.writerows(results)
        print(f'Log misi: {log}')
        nav.destroyNode()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
