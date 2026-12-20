# Navigasi Otonom TurtleBot3 dengan Algoritma A*

Tugas **Modul 2 (Autonomous Navigation)** dan **Modul 3 (Multi-Goal
Navigation)** diimplementasikan ulang dengan **A\*** sebagai global planner.
Tidak memakai NavFn/Smac/Nav2 planner — A* menghitung lintasan sendiri dari
occupancy grid, lalu robot mengikutinya dengan pengendali *pure pursuit*.

| Kemampuan | Status |
|---|---|
| Navigasi dari pose robot ke satu goal (Modul 2) | ✅ diuji di Gazebo |
| Multi-goal berurutan + log CSV (Modul 3) | ✅ 4/4 goal berhasil |
| Rekam waypoint lewat klik RViz | ✅ |
| Peta dari `map.yaml` hasil SLAM | ✅ |
| Berjalan tanpa GUI / headless | ✅ |
| Satu perintah untuk simulasi + misi | ✅ |

📖 **Panduan langkah demi langkah (buka peta → rekam → jalankan misi):**
[`LANGKAH_MENJALANKAN.md`](LANGKAH_MENJALANKAN.md)

![Pratinjau lintasan A*](docs/astar_path_preview.png)

---

## 1. Struktur folder

```text
tugas robot/
├── README.md                         # dokumen ini
├── env.sh                            # source ROS + workspace (terminal baru)
├── src/tb3_astar_nav/                # paket ROS 2 (ament_python)
│   ├── tb3_astar_nav/
│   │   ├── astar.py                  # inti algoritma A* + cost grid + smoothing
│   │   ├── grid_map.py               # baca map.yaml/pgm, konversi world <-> grid
│   │   ├── astar_navigator.py        # node utama: planner + controller + misi
│   │   └── record_waypoints.py       # node perekam waypoint dari RViz
│   ├── launch/astar_nav.launch.py    # simulasi + navigator + RViz
│   ├── launch/slam.launch.py         # simulasi + slam_toolbox (pemetaan)
│   ├── launch/sim_bringup.py         # helper bring-up Gazebo/TurtleBot3
│   ├── maps/turtlebot3_world.yaml    # peta standar dunia turtlebot3_world
│   ├── config/waypoints_demo.csv     # 4 waypoint demo yang sudah tervalidasi
│   ├── rviz/astar_nav.rviz           # layout RViz (peta, path, goal tool)
│   └── test/test_astar.py            # unit test A*
├── tools/
│   ├── plan_preview.py               # cek A* tanpa ROS + gambar pratinjau
│   ├── fix_map_yaml.py               # buat map.yaml dari file .pgm
│   ├── save_map.sh                   # simpan peta SLAM (map_saver_cli)
│   └── run_clean.sh                  # jalankan GUI dengan env bersih (VS Code/snap)
├── docs/
│   ├── astar.md                      # penjelasan algoritma & arsitektur
│   ├── panduan-modul-2-3.md          # panduan praktikum asli (Nav2)
│   └── evidence/                     # log CSV hasil pengujian
├── multi_goal_02/                    # skrip Modul 3 versi Nav2 (referensi)
└── build/ install/ log/              # hasil colcon (dibuat otomatis)
```

---

## 2. Prasyarat

Sudah terpasang di mesin ini: ROS 2 Jazzy, `turtlebot3*`, Gazebo Sim Harmonic,
`python3-numpy`, `python3-yaml`, `python3-opencv`.

Jika perlu memasang ulang:

```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
                 ros-jazzy-ros-gz python3-colcon-common-extensions
```

> Paket ini **tidak memerlukan Nav2 saat runtime**. Nav2 hanya dipakai bila
> kamu ingin memakai AMCL untuk lokalisasi di robot asli.

---

## 3. Build

```bash
cd "/home/akhmal/Documents/tugas robot"
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Untuk terminal baru, cukup:

```bash
cd "/home/akhmal/Documents/tugas robot"
source env.sh
```

`env.sh` memuat ROS 2 Jazzy + workspace TurtleBot3 + `install/` proyek ini,
lalu mencetak lokasi paket. Tanpa langkah ini, `ros2 run tb3_astar_nav ...`
akan gagal dengan `Package 'tb3_astar_nav' not found`.

---

## 4. Menjalankan di simulasi

### 4.1 Satu perintah (paling cepat)

```bash
cd "/home/akhmal/Documents/tugas robot"
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
source install/setup.bash

ros2 launch tb3_astar_nav astar_nav.launch.py \
  sim:=true \
  autostart:=true \
  waypoints_file:="$PWD/src/tb3_astar_nav/config/waypoints_demo.csv" \
  log_dir:="$PWD/docs/evidence"
```

Yang dijalankan:

1. Gazebo **headless** + dunia `turtlebot3_world` + robot burger di `(-2, -0.5)`
2. `map -> odom` statis sesuai pose awal robot
3. Node A* (peta `maps/turtlebot3_world.yaml`)
4. RViz2 dengan layout A* (`2D Goal Pose`, `Publish Point`, peta, path)

Mau melihat Gazebo 3D-nya juga? Tambahkan `gui:=true`.
Kalau RViz tidak perlu: `rviz:=false`.

> **Terminal VS Code / snap:** jika RViz atau Gazebo GUI gagal dengan pesan
> `symbol lookup error ... /snap/.../libpthread.so.0`, jalankan perintah yang
> sama lewat pembungkus environment bersih:
>
> ```bash
> ./tools/run_clean.sh ros2 launch tb3_astar_nav astar_nav.launch.py \
>   sim:=true gui:=true autostart:=true \
>   waypoints_file:="$PWD/src/tb3_astar_nav/config/waypoints_demo.csv"
> ```

### 4.2 Manual (3 terminal) — buka peta → rekam → jalankan misi

Alur ini sama persis dengan [`LANGKAH_MENJALANKAN.md`](LANGKAH_MENJALANKAN.md).
Di **setiap terminal baru**, jalankan `cd` + `source env.sh` lebih dulu.

**Terminal 1 — buka peta + simulasi + RViz**

```bash
cd ~/Documents/tugas\ robot
source env.sh

ros2 launch tb3_astar_nav astar_nav.launch.py sim:=true
```

Tunggu sampai peta, robot, dan laser tampil di RViz (`Fixed Frame = map`).

**Terminal 2 — rekam 4 waypoint**

```bash
cd ~/Documents/tugas\ robot
source env.sh

ros2 run tb3_astar_nav record_waypoints --ros-args \
  -p output_file:=$HOME/multi_goal_02/waypoints.csv \
  -p target_count:=4
```

Di RViz: pilih tool **Publish Point**, klik 4 titik di area putih peta
(P1..P4). Setelah klik ke-4, CSV otomatis tersimpan.

**Tutup Terminal 1 dan Terminal 2** dengan `Ctrl+C`.

**Terminal 3 — jalankan misi waypoint**

```bash
cd ~/Documents/tugas\ robot
source env.sh

ros2 launch tb3_astar_nav astar_nav.launch.py \
  sim:=true autostart:=true \
  waypoints_file:=$HOME/multi_goal_02/waypoints.csv
```

Robot otomatis menghitung lintasan A* dan bergerak P1 → P2 → P3 → P4.

| Terminal | Peran | Butuh | Menghasilkan |
|---|---|---|---|
| 1 | Dunia Gazebo + peta + TF + RViz | — | `/map`, `/scan`, `/odom`, tampilan RViz |
| 2 | Perekam klik RViz | Terminal 1 | `~/multi_goal_02/waypoints.csv` |
| 3 | Penjalan misi | CSV dari Terminal 2 | gerakan robot + `astar_mission_log_*.csv` |

> Jangan jalankan Terminal 1 dan Terminal 3 bersamaan — keduanya menyalakan
> Gazebo dan TF yang sama. Tutup Terminal 1 dulu sebelum membuka Terminal 3.

### 4.3 Kirim satu goal (Modul 2)

1. Di RViz, pilih tool **2D Goal Pose**.
2. Klik area bebas di peta, tarik panah hijau untuk arah hadap akhir.
3. Robot langsung merencanakan A* dan bergerak.

Alternatif tanpa RViz:

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
"{header: {frame_id: map},
  pose: {position: {x: 1.5, y: -1.5}, orientation: {z: 0.0, w: 1.0}}}"
```

### 4.4 Multi-goal (Modul 3)

**Cara A — rekam sendiri lewat RViz**

```bash
# Terminal 2
ros2 run tb3_astar_nav record_waypoints --ros-args \
  -p output_file:=$HOME/multi_goal_02/waypoints.csv \
  -p target_count:=4
```

Di RViz: **Fixed Frame = map**, pilih tool **Publish Point**, klik 4 titik
bebas (P1..P4). CSV langsung tersimpan. Arah hadap tiap titik otomatis diisi
menuju titik berikutnya (`yaw_mode:=toward_next`); pakai `-p yaw_mode:=zero`
bila ingin semua yaw 0 seperti panduan Modul 3.

**Cara B — pakai CSV yang sudah ada**

Format `waypoints.csv`:

```csv
name,x,y,yaw_rad
P1,2.0,0.5,2.5299
P2,0.0,1.9,-2.9901
P3,-1.0,1.75,-2.1795
P4,-2.25,-0.05,0.1288
```

Jalankan misi:

```bash
ros2 launch tb3_astar_nav astar_nav.launch.py \
  sim:=true autostart:=true \
  waypoints_file:=$HOME/multi_goal_02/waypoints.csv
```

> `yaw_rad` adalah arah hadap akhir di tiap titik. Set `0.0` jika tidak ingin
> rotasi akhir, atau nonaktifkan dengan `-p enforce_goal_yaw:=false`.

### 4.5 Mengubah koordinat goal / waypoint

Ada **dua cara**, pilih sesuai kebutuhan.

**Cara 1 — klik di peta (paling sesuai Modul 3)**

1. Jalankan simulasi + navigator + RViz.
2. Di RViz, pastikan **Fixed Frame = `map`** (panel kiri atas).
3. Rekam waypoint:

   ```bash
   ros2 run tb3_astar_nav record_waypoints --ros-args \
     -p output_file:=$HOME/multi_goal_02/waypoints.csv \
     -p target_count:=4
   ```

4. Klik tool **Publish Point**, lalu klik 4 titik di area putih peta.
   Setiap klik langsung tertulis sebagai P1..P4 di CSV.
5. Jalankan misi dengan `autostart:=true` dan `waypoints_file:=...` tadi.

Untuk **satu goal saja** tidak perlu CSV: klik tool **2D Goal Pose**, klik
titik tujuan, tarik panah hijau untuk arah hadap, lepas mouse — robot langsung
bergerak.

**Kalau tool Publish Point tidak muncul / tidak bisa dipilih**

1. Toolbar RViz bisa menyempit: klik tanda **`»`** di ujung kanan toolbar
   untuk membuka tool yang tersembunyi.
2. Pastikan RViz dibuka dari layout paket ini
   (`src/tb3_astar_nav/rviz/astar_nav.rviz`), bukan layout Nav2 lain.
3. Kalau tetap tidak ada, **pakai tool 2D Goal Pose** (yang sudah berfungsi)
   untuk merekam. Jalankan navigator dalam mode rekam supaya klik tidak
   langsung menggerakkan robot, dan biarkan `source` default (`both`) agar
   kedua tool diterima:

   ```bash
   # Terminal 1
   ros2 launch tb3_astar_nav astar_nav.launch.py sim:=true accept_goals:=false

   # Terminal 2
   ros2 run tb3_astar_nav record_waypoints --ros-args \
     -p output_file:=$HOME/multi_goal_02/waypoints.csv \
     -p target_count:=4
   ```

   Klik 4 titik dengan **2D Goal Pose** (arah panah ikut tersimpan sebagai
   `yaw_rad`) **atau** dengan **Publish Point**. Setelah CSV penuh, hentikan
   launch tadi dan jalankan misi normal dengan `autostart:=true`.

   Recorder akan menulis `Tool yang dipakai: ...` saat start. Kalau kamu
   memakai tool yang tidak sesuai dengan `source`, akan muncul peringatan
   `Klik dari "..." diabaikan`, bukan diam-diam tidak menyimpan.

**Cara 2 — edit CSV langsung**

```bash
nano ~/multi_goal_02/waypoints.csv
```

```csv
name,x,y,yaw_rad
P1,2.0,0.5,2.53
P2,0.0,1.9,-2.99
P3,-1.0,1.75,-2.18
P4,-2.25,-0.05,0.13
```

- `x`, `y` = koordinat di frame `map` (meter), bukan piksel.
- `yaw_rad` = arah hadap akhir (radian). `0` = menghadap sumbu +x.
- Nama bebas (`A`, `titik1`, ...), urutan eksekusi mengikuti isi file.
- Untuk koordinat yang tidak yakin, cek dulu dengan:

  ```bash
  python3 tools/plan_preview.py --map src/tb3_astar_nav/maps/turtlebot3_world.yaml \
    --goal 1.5 1.0
  ```

  Jika muncul `ERROR: goal cell is blocked`, titik itu ada di dinding/inflasi.

> Catatan: koordinat P1–P4 di `config/waypoints_demo.csv` adalah **contoh**
> buatan saya, bukan ketentuan tugas. Untuk laporan, gunakan titik yang kamu
> rekam sendiri.

---

## 5. Topik & status

| Topik | Tipe | Isi |
|---|---|---|
| `/map` | `nav_msgs/OccupancyGrid` | peta yang dipakai planner (transient local) |
| `/astar_path` | `nav_msgs/Path` | lintasan A* yang sedang diikuti |
| `/astar_costmap` | `nav_msgs/OccupancyGrid` | cost grid + inflasi (debug) |
| `/astar_status` | `std_msgs/String` (JSON) | state, goal, sisa jarak, replan |
| `/cmd_vel` | `TwistStamped` (default) / `Twist` | perintah ke robot |
| `/goal_pose` | `geometry_msgs/PoseStamped` | goal dari RViz |
| `/clicked_point` | `geometry_msgs/PointStamped` | waypoint dari RViz |

Contoh memantau misi:

```bash
ros2 topic echo /astar_status
```

```json
{"state": "FOLLOWING", "goal": "P2", "x": 0.0, "y": 1.9,
 "remaining_m": 1.24, "queue": 2, "replans": 0, "detail": ""}
```

---

## 6. Parameter penting

| Parameter | Default | Keterangan |
|---|---|---|
| `robot_radius` | `0.105` | radius footprint burger (m) |
| `safety_margin` | `0.02` | tambahan jarak aman (m) |
| `inflation_radius` | `0.32` | radius cost lunak di sekitar obstacle |
| `obstacle_penalty` | `8.0` | bobot biaya di zona inflasi |
| `allow_unknown` | `false` | `true` = area unknown boleh dilewati |
| `max_linear_speed` | `0.15` | kecepatan maju maksimum (m/s) |
| `max_angular_speed` | `1.2` | kecepatan putar maksimum (rad/s) |
| `lookahead` | `0.35` | jarak titik pandang pure pursuit (m) |
| `goal_tolerance` | `0.08` | toleransi posisi goal (m) |
| `yaw_tolerance` | `0.12` | toleransi yaw akhir (rad) |
| `goal_timeout` | `180` | batas waktu per goal (s) |
| `progress_timeout` | `15` | detik tanpa kemajuan sebelum replan |
| `max_replans` | `3` | jumlah replan maksimum per goal |
| `publish_cmd_vel_stamped` | `true` | `false` untuk `geometry_msgs/Twist` |
| `enforce_goal_yaw` | `true` | rotasi ke yaw pada CSV/goal |
| `accept_goals` | `true` | `false` = abaikan `/goal_pose` (mode rekam) |
| `source` (recorder) | `both` | `clicked_point`, `goal_pose`, atau `both` |
| `min_distance` (recorder) | `0.02` | jarak minimum antar waypoint (m) |
| `loop` | `false` | ulangi misi setelah sukses |
| `log_dir` | `''` | folder log (default: folder CSV) |

Ubah saat launch, misalnya:

```bash
ros2 launch tb3_astar_nav astar_nav.launch.py sim:=true \
  max_speed:=0.12 map:=$HOME/map.yaml
```

---

## 7. Cara kerja singkat

```text
map.yaml/pgm ──► cost grid (obstacle + inflasi) ──► A* ──► smoothing ──►
                                  │
RViz /goal_pose / CSV ──► goal ───┘
                                  │
TF map→base_footprint ──► pure pursuit ──► /cmd_vel ──► robot
```

1. **Peta** dibaca langsung dari `map.yaml` (tanpa map_server), lalu disimpan
   sebagai matriks occupancy.
2. **Inflasi**: sel yang lebih dekat dari `robot_radius + safety_margin` jadi
   lethal; sel di dalam `inflation_radius` diberi biaya ekstra.
3. **A\***: 8-neighbor, biaya diagonal √2, tanpa memotong sudut, heuristic
   *octile*, lalu lintasan dihaluskan (*string pulling*) dan di-resample 5 cm.
4. **Kontrol**: *pure pursuit* mencari titik pandang 0,35 m di depan,
   menghitung kurvatur, memperlambat saat mendekati goal, berhenti di
   toleransi 8 cm, lalu berputar ke yaw akhir.
5. **Multi-goal**: goal dijalankan berurutan; bila satu goal gagal, misi
   berhenti dan hasilnya dicatat ke CSV (mengikuti aturan Modul 3).

Detail algoritma, pseudocode, dan arsitektur node: [`docs/astar.md`](docs/astar.md).

---

## 8. Hasil pengujian

Pengujian dilakukan di Gazebo Sim Harmonic, dunia `turtlebot3_world`, peta
`maps/turtlebot3_world.yaml` (384×384, 0,05 m/sel), kecepatan maksimum
0,15 m/s.

**Multi-goal (4 waypoint, satu misi):**

| Goal | Koordinat | Status | Durasi | Panjang lintasan |
|---|---|---|---|---|
| P1 | (2.00, 0.50) | SUCCEEDED | 36,8 s | 4,31 m |
| P2 | (0.00, 1.90) | SUCCEEDED | 23,6 s | 2,53 m |
| P3 | (-1.00, 1.75) | SUCCEEDED | 11,9 s | 1,04 m |
| P4 | (-2.25, -0.05) | SUCCEEDED | 21,1 s | 2,24 m |

Total 10,18 m, seluruh goal tercapai tanpa tabrakan.
Log: [`docs/evidence/uji_multi_goal.csv`](docs/evidence/uji_multi_goal.csv)

![RViz saat misi A* berjalan](docs/evidence/rviz_astar_running.png)

*RViz: peta, laser scan (merah), lintasan A* (biru), robot di titik goal.*

**Single goal (Modul 2):**

| Goal | Status | Durasi | Panjang lintasan |
|---|---|---|---|
| (1.50, -1.50) | SUCCEEDED | 33,2 s | 4,11 m |

Log: [`docs/evidence/uji_single_goal.csv`](docs/evidence/uji_single_goal.csv)

Alur SLAM juga diuji: peta baru (86×103 sel) dibangun dengan
`slam.launch.py`, disimpan lewat `tools/save_map.sh`, lalu dipakai A* untuk
mencapai goal (−0.4, 0.7) dalam 15,2 s.

**Unit test A\*:**

```bash
colcon test --packages-select tb3_astar_nav
# atau tanpa ROS:
PYTHONPATH=src/tb3_astar_nav python3 -m pytest src/tb3_astar_nav/test -q
# 6 passed
```

---

## 9. Alur SLAM → simpan peta → navigasi A*

Ini alur yang dipakai kalau tugas mewajibkan peta hasil SLAM sendiri.

**Terminal 1 — Gazebo + slam_toolbox + RViz**

```bash
cd "/home/akhmal/Documents/tugas robot"
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
source install/setup.bash

ros2 launch tb3_astar_nav slam.launch.py sim:=true
```

Tunggu sampai peta mulai terbentuk di RViz (Fixed Frame = `map`).

**Terminal 2 — gerakkan robot (teleop)**

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
ros2 run turtlebot3_teleop turtlebot3_teleop_key
```

Jelajahi ruangan pelan-pelan sampai area yang dibutuhkan tertutup. Teleop
TurtleBot3 Jazzy sudah memakai `TwistStamped`, jadi cocok dengan simulator.

**Terminal 3 — simpan peta**

```bash
./tools/save_map.sh ~/map
```

Menghasilkan `~/map.yaml` + `~/map.pgm` (memakai `map_saver_cli`).

**Terminal 4 — hentikan SLAM, lalu navigasi dengan peta baru**

```bash
# hentikan slam.launch.py (Ctrl+C), lalu:
ros2 launch tb3_astar_nav astar_nav.launch.py \
  sim:=true \
  map:=$HOME/map.yaml \
  spawn_x:=-2.0 spawn_y:=-0.5 \
  initial_x:=0.0 initial_y:=0.0 initial_yaw:=0.0
```

### Penting: `spawn_x/y` vs `initial_x/y`

| Parameter | Arti |
|---|---|
| `spawn_x`, `spawn_y` | posisi robot di **dunia Gazebo** (tempat model muncul) |
| `initial_x`, `initial_y`, `initial_yaw` | posisi robot di **frame `map`** saat mulai, untuk transform `map -> odom` |

- Peta standar `turtlebot3_world` memakai frame yang sama dengan dunia Gazebo,
  jadi default `initial_x=-2.0, initial_y=-0.5` benar.
- Peta baru hasil SLAM biasanya berawal dari pose robot saat SLAM dimulai
  (`0,0`), sehingga pakai `initial_x:=0 initial_y:=0` **walaupun** robot tetap
  di-spawn di `(-2, -0.5)`.

Kalau tertukar, gejalanya: robot berputar di tempat atau menabrak karena
mengira dirinya di posisi lain.

### Kalau hanya ada `map.pgm` tanpa YAML

```bash
python3 tools/fix_map_yaml.py --image $HOME/map.pgm \
  --resolution 0.05 --origin -10 -10
```

Nilai `origin` tidak bisa ditebak; cara paling aman adalah menyimpan ulang
peta lewat `map_saver_cli` saat SLAM berjalan (lihat `tools/save_map.sh`).

---

## 10. Robot asli (opsional)

```bash
# Robot: jalankan bringup
ros2 launch turtlebot3_bringup robot.launch.py

# PC: lokalisasi (AMCL) memakai peta yang sama
ros2 launch nav2_bringup localization_launch.py \
  map:=$HOME/map.yaml use_sim_time:=false

# PC: navigator A* — jangan publish map->odom lagi
ros2 launch tb3_astar_nav astar_nav.launch.py \
  map:=$HOME/map.yaml publish_static_tf:=false \
  use_sim_time:=false stamped_cmd_vel:=false rviz:=true
```

Catatan: `turtlebot3_node` di robot asli memakai `geometry_msgs/Twist`,
sedangkan bridge Gazebo Jazzy memakai `TwistStamped` — karena itu ada
parameter `stamped_cmd_vel`/`publish_cmd_vel_stamped`.

---

## 11. Troubleshooting

| Gejala | Penyebab | Solusi |
|---|---|---|
| `Package 'tb3_astar_nav' not found` | `install/setup.bash` belum di-source di terminal itu | `source env.sh`, atau `source install/setup.bash` |
| `Waiting for TF map->base_footprint` terus | belum ada `map->odom` | jalankan dengan `publish_static_tf:=true`, atau AMCL |
| Robot diam tapi path muncul | tipe `/cmd_vel` tidak cocok | sim: `stamped_cmd_vel:=true`; robot asli: `false` |
| `A* found no path` | goal di dinding/unknown | klik area putih; atau `allow_unknown:=true` |
| Goal digeser sedikit | goal di sel terinflasi | normal: node menggeser ke sel bebas terdekat |
| Robot memutar di tempat terus | goal terlalu dekat / yaw jauh | pilih goal > 0,3 m; yaw wajar |
| Misi berhenti di goal pertama | satu goal gagal | cek `/astar_status`, perbaiki titik lalu ulangi |
| Robot berputar di tempat / menabrak setelah ganti peta | `initial_x/y` tertukar dengan `spawn_x/y` | peta SLAM baru: `initial_x:=0 initial_y:=0`, `spawn` tetap `-2/-0.5` |
| Peta SLAM tidak bertambah | robot belum bergerak / `/scan` tidak ada | jalankan teleop, cek `ros2 topic hz /scan` |
| Peta RViz bergaris / moiré | dua display `Map` aktif sekaligus (bug driver Mesa) | biarkan hanya satu `Map`, nonaktifkan `A* costmap`, atau aktifkan display `Map cloud` |
| Gazebo GUI error `/snap/...` | environment terminal VS Code | pakai `gui:=false`, atau jalankan lewat `./tools/run_clean.sh ...` |
| RViz tidak menampilkan peta | belum subscribe `/map` | buka layout `rviz/astar_nav.rviz` |
| Klik waypoint tidak tersimpan | `Fixed Frame` bukan `map` | ubah Fixed Frame ke `map` |
| Tool `Publish Point` tidak muncul | toolbar menyempit / layout RViz lain | klik `»` di toolbar, atau rekam via 2D Goal Pose (source default `both`) |
| `No waypoint recorded` padahal sudah klik | tool tidak cocok dengan `source` (Publish Point vs 2D Goal Pose) | jalankan tanpa `-p source` (default `both`), atau samakan tool-nya |
| Waypoint dobel | klik ganda / pesan berulang | otomatis diabaikan jika < `min_distance` (2 cm) |

---

## 12. Dokumentasi lain

- [`LANGKAH_MENJALANKAN.md`](LANGKAH_MENJALANKAN.md) — alur demo: buka peta → rekam → jalankan misi
- [`docs/astar.md`](docs/astar.md) — algoritma, pseudocode, arsitektur, parameter
- [`docs/panduan-modul-2-3.md`](docs/panduan-modul-2-3.md) — panduan praktikum asli (Nav2)
- [`docs/evidence/`](docs/evidence) — log hasil uji
- `multi_goal_02/` — skrip Modul 3 versi Nav2 sebagai pembanding
