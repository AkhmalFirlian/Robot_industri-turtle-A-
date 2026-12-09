# Tugas Robot — Autonomous Navigation & Multi-Goal Navigation

> **Catatan:** dokumen ini adalah panduan praktikum asli (modul 2 & 3) berbasis
> Nav2. Implementasi tugas dengan algoritma **A\*** ada di [`README.md`](../README.md).

Panduan langkah demi langkah gabungan dari dua halaman Notion:

- **Praktikum 2 — Autonomous Navigation** (Nav2 dasar di TurtleBot3)
- **Praktikum 3 — Multi Goal Navigation** (rekam waypoint RViz2 + eksekusi otomatis)

Target lingkungan: **Ubuntu + ROS 2 Jazzy**, simulasi **Gazebo Sim Harmonic**, robot **TurtleBot3 Burger**, peta hasil SLAM di `$HOME/map.yaml`.

```text
tugas robot/
├── README.md                      <- dokumen ini (langkah lengkap)
└── multi_goal_02/
    ├── record_waypoints.py        <- Program 1: rekam 4 titik dari RViz2
    └── run_multi_goal.py          <- Program 2: eksekusi multi-goal
```

> Catatan: kedua skrip menyimpan/membaca data di `~/multi_goal_02/`. Jika memakai skrip yang ada di folder ini, jalankan dari mana pun (path-nya absolut ke `$HOME`), atau salin ke `~/multi_goal_02/` seperti di panduan aslinya.

---

# BAGIAN A — Praktikum 2: Autonomous Navigation

## A.1 Install Nav2

```bash
sudo apt update
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup
sudo apt install ros-jazzy-ros-gz python3-colcon-common-extensions
```

## A.2 Menyiapkan paket TurtleBot3

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/turtlebot3_ws/src
cd ~/turtlebot3_ws/src
```

**Hanya jika folder `turtlebot3_simulations` belum ada:**

```bash
git clone -b jazzy https://github.com/ROBOTIS-GIT/turtlebot3_simulations.git
cd ~/turtlebot3_ws
colcon build --symlink-install
source ~/turtlebot3_ws/install/setup.bash
```

## A.3 Pemeriksaan peta SLAM

Pastikan file peta hasil SLAM sudah ada dan formatnya benar:

```bash
ls -lh $HOME/map.yaml
grep -E '^(image|resolution|origin):' $HOME/map.yaml
ls -lh $HOME/map.*
```

Yang dicek:
- `image:` menunjuk ke file gambar peta (`.pgm`/`.png`) yang benar-benar ada.
- `resolution:` dan `origin:` terbaca (bukan kosong).
- Pasangan `map.yaml` + file gambar peta berada di folder yang sama.

## A.4 Jalankan simulasi

**Terminal 1 — Gazebo Sim Harmonic / TurtleBot3 World**

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

**Terminal 2 — jalankan Nav2**

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_navigation2 navigation2.launch.py \
  use_sim_time:=True map:=$HOME/map.yaml
```

Tunggu sampai RViz2 terbuka dan peta tampil.

## A.5 Mengirim navigation goal

1. Pastikan jendela Gazebo masih berjalan dan peta terlihat pada RViz2.
2. Klik **Nav2 Goal** / **Navigation2 Goal** (pada sebagian versi bernama **2D Goal Pose**).
3. Pilih area kosong pada peta sebagai target. Hindari area hitam (dinding), wilayah tidak diketahui, dan lokasi sangat dekat penghalang.
4. Klik dan tarik panah hijau untuk menentukan arah hadap saat robot tiba.
5. Lepaskan mouse; amati lintasan yang dihitung dan pergerakan robot di Gazebo.
6. Catat apakah robot sampai ke area tujuan, berhenti, dan tidak menabrak.

---

# BAGIAN B — Praktikum 3: Multi Goal Navigation

Tujuan: merekam 4 titik dari RViz2 ke `waypoints.csv`, lalu menjalankannya berurutan secara otomatis dan mencatat log hasil tiap goal.

> **Penting:** sebelum menjalankan Program 2, posisi awal robot harus sudah di-set manual dengan **2D Pose Estimate** di RViz2 (AMCL). Program tidak mem-publish ulang initial pose.

## B.1 Program 1 — merekam waypoint dari RViz2

```bash
mkdir -p ~/multi_goal_02
nano ~/multi_goal_02/record_waypoints.py
```

Isi file `record_waypoints.py`:

```python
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
```

Simpan di nano dengan **Ctrl+O**, **Enter**, lalu **Ctrl+X**.

## B.2 Program 2 — multi-goal otomatis

```bash
nano ~/multi_goal_02/run_multi_goal.py
```

Isi file `run_multi_goal.py`:

```python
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
```

Simpan dengan **Ctrl+O**, **Enter**, lalu **Ctrl+X**.

## B.3 Jalankan (4 terminal)

**Terminal 1 — Gazebo Sim Harmonic**

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

**Terminal 2 — Navigation2 + peta**

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True map:=$HOME/map.yaml
```

**Terminal 3 — merekam empat titik RViz2**

```bash
python3 ~/multi_goal_02/record_waypoints.py
```

Lalu di RViz2:
1. Set **Fixed Frame** ke `map`.
2. Set posisi awal robot dengan **2D Pose Estimate** (AMCL).
3. Pilih tool **Publish Point**, klik 4 titik bebas berurutan: P1, P2, P3, P4.
4. Script otomatis berhenti setelah 4 klik dan menulis `~/multi_goal_02/waypoints.csv`.
   (Ctrl+C juga akan menyimpan titik yang sudah terkumpul.)

## B.4 Pemeriksaan sebelum eksekusi

- Simulator, Nav2, dan RViz2 masih aktif; peta serta robot muncul tanpa error.
- Posisi awal robot di RViz2 telah cocok dengan lokasi robot pada Gazebo.
- Berkas `waypoints.csv` berisi empat tujuan valid P1–P4 di area bebas.
- Tidak ada node teleoperation yang aktif mempublikasikan perintah kecepatan.

Cek cepat isi file:

```bash
cat ~/multi_goal_02/waypoints.csv
```

## B.5 Terminal 4 — eksekusi navigasi

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
python3 ~/multi_goal_02/run_multi_goal.py
```

Opsi tambahan:

```bash
# urutan berbeda
python3 ~/multi_goal_02/run_multi_goal.py --order P2,P1,P4,P3

# batas waktu per goal (detik), default 180
python3 ~/multi_goal_02/run_multi_goal.py --timeout 120
```

## B.6 Output yang diharapkan

- Log terminal: `GOAL P1: x=..., y=...` lalu `HASIL P1: SUCCEEDED; <detik> s`, dst.
- Robot berhenti ~2 detik di tiap titik, lalu lanjut ke goal berikutnya.
- Jika satu goal gagal/timeout, misi dihentikan dan tidak lanjut ke titik berikutnya.
- Log CSV tersimpan di `~/multi_goal_02/mission_log_<YYYYmmdd_HHMMSS>.csv` dengan kolom:
  `goal, x, y, yaw_rad, status, duration_wall_s`

## B.7 Troubleshooting singkat

| Gejala | Penyebab umum | Solusi |
|---|---|---|
| Klik tidak tersimpan | `Fixed Frame` bukan `map` | Set Fixed Frame = `map`, ulangi klik |
| `waypoints.csv` tidak ada | Belum ada klik valid / dibatalkan sebelum ada titik | Pastikan minimal 1 titik tersimpan, atau jalankan ulang |
| `ValueError: Nama titik tidak ditemukan` | `--order` memakai nama selain P1–P4 | Cek `cat ~/multi_goal_02/waypoints.csv` |
| `waitUntilNav2Active` menggantung | Nav2 belum aktif / initial pose belum di-set | Tunggu Nav2 siap, set 2D Pose Estimate dulu |
| Robot tidak bergerak | Ada node teleop aktif, atau goal di area occupied/unknown | Matikan teleop, pilih titik di area bebas |
| Goal `REJECTED` | Titik di luar peta / di dinding | Rekam ulang waypoint di area kosong |
