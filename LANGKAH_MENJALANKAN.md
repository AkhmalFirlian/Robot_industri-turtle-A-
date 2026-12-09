# Cara Menjalankan — dari buka peta sampai misi waypoint

Panduan ini persis alur yang dipakai saat demo:

1. **Terminal 1** — buka simulasi + peta + RViz
2. **Terminal 2** — rekam 4 waypoint lewat klik di RViz
3. **Tutup kedua terminal**
4. **Terminal 3** — jalankan misi waypoint dengan A*

Semua perintah dijalankan dari folder proyek:

```bash
cd ~/Documents/tugas\ robot
```

---

## Persiapan (sekali saja)

Kalau folder `install/` belum ada atau setelah mengubah kode:

```bash
cd ~/Documents/tugas\ robot
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
colcon build --symlink-install
```

Di **setiap terminal baru**, cukup:

```bash
cd ~/Documents/tugas\ robot
source env.sh
```

Kalau muncul `[env.sh] siap: .../install/tb3_astar_nav`, environment sudah benar.

---

## Terminal 1 — buka peta / simulasi

```bash
cd ~/Documents/tugas\ robot
source env.sh

ros2 launch tb3_astar_nav astar_nav.launch.py sim:=true
```

Yang terjadi:

- Gazebo (headless) + dunia `turtlebot3_world` dijalankan.
- Robot TurtleBot3 Burger muncul di `(-2.0, -0.5)`.
- Peta `maps/turtlebot3_world.yaml` dimuat dan di-publish ke `/map`.
- RViz terbuka dengan peta, laser, robot, dan tool **2D Goal Pose** /
  **Publish Point**.

Tunggu sampai peta terlihat di RViz dan robot muncul. **Jangan tutup
terminal ini** selama perekaman.

> Kalau RViz/Gazebo gagal karena error `/snap/...`, jalankan perintah yang sama
> lewat `./tools/run_clean.sh`:
>
> ```bash
> ./tools/run_clean.sh ros2 launch tb3_astar_nav astar_nav.launch.py sim:=true
> ```

---

## Terminal 2 — rekam 4 waypoint

Buka terminal baru:

```bash
cd ~/Documents/tugas\ robot
source env.sh

ros2 run tb3_astar_nav record_waypoints --ros-args \
  -p output_file:=$HOME/multi_goal_02/waypoints.csv \
  -p target_count:=4
```

Di terminal akan muncul:

```text
Tool yang dipakai: Publish Point dan 2D Goal Pose
Fixed Frame must be "map". Record 4 point(s) to /home/akhmal/multi_goal_02/waypoints.csv
```

### Klik 4 titik di RViz

1. Panel kiri: **Fixed Frame = `map`**.
2. Pilih tool **Publish Point**.
3. Klik titik pertama → muncul `Saved P1 = (x, y) m`.
4. Klik titik kedua, ketiga, keempat → `Saved P2`, `P3`, `P4`.
5. Setelah klik ke-4, otomatis tersimpan:

```text
4 waypoint(s) written to /home/akhmal/multi_goal_02/waypoints.csv
```

Cek isi file di terminal lain (opsional):

```bash
cat ~/multi_goal_02/waypoints.csv
```

Contoh:

```csv
name,x,y,yaw_rad
P1,2.0,0.5,1.57
P2,0.0,1.9,-2.99
P3,-1.0,1.75,-2.18
P4,-2.25,-0.05,0.13
```

**Alternatif:** kalau memakai tool **2D Goal Pose**, klik dengan tool itu
(bukan Publish Point). Arah panah hijau ikut tersimpan sebagai `yaw_rad`.
Kalau tool-nya salah, recorder akan memberi peringatan
`Klik dari "..." diabaikan`, bukan diam-diam gagal.

---

## Tutup kedua terminal

Setelah CSV terisi 4 titik:

1. Terminal 2 (recorder): tekan **Ctrl+C**.
2. Terminal 1 (launch): tekan **Ctrl+C**.

Tunggu sampai Gazebo dan RViz tertutup.

> CSV tetap tersimpan di `~/multi_goal_02/waypoints.csv` (tidak hilang).

---

## Terminal 3 — jalankan misi waypoint

Buka terminal baru:

```bash
cd ~/Documents/tugas\ robot
source env.sh

ros2 launch tb3_astar_nav astar_nav.launch.py \
  sim:=true \
  autostart:=true \
  waypoints_file:=$HOME/multi_goal_02/waypoints.csv
```

Yang terjadi:

1. Gazebo + robot dijalankan ulang di posisi awal yang sama.
2. Peta dimuat, CSV 4 waypoint dibaca.
3. Untuk tiap titik, robot:
   - menghitung lintasan dengan **A\*** dari posisi sekarang,
   - mengikuti lintasan dengan pengendali *pure pursuit*,
   - berhenti di titik (toleransi 8 cm),
   - berputar ke arah `yaw_rad`,
   - jeda 1 detik, lalu lanjut ke titik berikutnya.

### Yang terlihat di terminal

```text
Loaded 4 waypoint(s) from /home/akhmal/multi_goal_02/waypoints.csv
Mission started (4 goal(s), ...)
Plan for P1: 88 points, 4.31 m
P1: SUCCEEDED in 36.8 s (reached with final yaw)
Plan for P2: 52 points, 2.53 m
P2: SUCCEEDED in 23.6 s (reached with final yaw)
Plan for P3: ...
P3: SUCCEEDED ...
Plan for P4: ...
P4: SUCCEEDED ...
Mission log written to /home/akhmal/multi_goal_02/astar_mission_log_<tanggal>.csv
Mission finished
```

### Yang terlihat di RViz

- Garis biru (`/astar_path`) = lintasan A* yang sedang diikuti.
- Robot bergerak dari titik ke titik.
- Panel status bisa dilihat dengan:

```bash
ros2 topic echo /astar_status
```

```json
{"state": "FOLLOWING", "goal": "P2", "x": 0.0, "y": 1.9,
 "remaining_m": 1.24, "queue": 2, "replans": 0, "detail": ""}
```

### Hasil akhir

Log misi per goal:

```bash
cat ~/multi_goal_02/astar_mission_log_*.csv
```

```csv
goal,x,y,yaw_rad,status,duration_s,path_length_m,straight_distance_m,message
P1,2.0,0.5,2.53,SUCCEEDED,36.8,4.31,4.12,reached with final yaw
...
```

---

## Kalau ada masalah

| Gejala | Penyebab | Solusi |
|---|---|---|
| `Package 'tb3_astar_nav' not found` | `env.sh` belum di-source | `source env.sh` |
| Klik tidak tersimpan | tool beda dengan `source` | pakai Publish Point, atau jalankan tanpa `-p source` |
| `Ignored click: frame is ...` | Fixed Frame bukan `map` | ubah ke `map` |
| `No waypoint recorded` | belum ada klik valid | ulangi klik, cek log `Saved P1` |
| Robot tidak bergerak saat misi | `/cmd_vel` tidak cocok / TF belum ada | pastikan `sim:=true` dan `stamped_cmd_vel:=true` |
| `A* found no path` | titik di dinding/area unknown | rekam ulang di area putih |
| Misi berhenti di tengah | satu goal gagal | cek `/astar_status`, perbaiki titik, ulangi |
| RViz/Gazebo error `/snap/...` | environment terminal VS Code | jalankan lewat `./tools/run_clean.sh ...` |

---

## Variasi singkat

**Satu goal saja (tanpa CSV):** jalankan Terminal 1, lalu klik tool
**2D Goal Pose** — robot langsung bergerak.

**Mengulang misi terus-menerus:** tambahkan `loop:=true`.

**Memakai peta SLAM sendiri:**

```bash
ros2 launch tb3_astar_nav astar_nav.launch.py \
  sim:=true map:=$HOME/map.yaml \
  spawn_x:=-2.0 spawn_y:=-0.5 \
  initial_x:=0.0 initial_y:=0.0 initial_yaw:=0.0
```

**Merekam dengan 2D Goal Pose tanpa robot bergerak:**

```bash
# Terminal 1
ros2 launch tb3_astar_nav astar_nav.launch.py sim:=true accept_goals:=false

# Terminal 2
ros2 run tb3_astar_nav record_waypoints --ros-args \
  -p output_file:=$HOME/multi_goal_02/waypoints.csv -p target_count:=4
```

Klik dengan **2D Goal Pose**, lalu tutup kedua terminal dan jalankan misi
seperti langkah Terminal 3 di atas.
