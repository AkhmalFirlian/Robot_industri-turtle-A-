# Algoritma & Arsitektur A* Navigator

Dokumen ini menjelaskan isi paket `tb3_astar_nav`: bagaimana peta diubah
menjadi graph, bagaimana A* memilih lintasan, dan bagaimana robot mengikuti
lintasan tersebut.

---

## 1. Pipeline

```text
map.yaml + image
       │  grid_map.GridMap.from_yaml()
       ▼
occupancy matrix  (int8: -1 unknown, 0 free, 100 occupied)
       │  astar.build_cost_grid()
       ▼
cost matrix (float32: 1.0 .. 1+penalty, ∞ = lethal)
       │  astar.astar_path()
       ▼
cell path  [(row, col), ...]
       │  smooth_path() + resample_path()
       ▼
world path [(x, y), ...]  ──► /astar_path
       │
TF map→base_footprint ──► pure pursuit ──► /cmd_vel
```

Semua koordinat memakai frame `map`. Grid disimpan *top-down* seperti gambar
peta; konversi ke `OccupancyGrid` ROS dilakukan dengan `flipud` agar baris
pertama berada di bawah (sesuai spesifikasi ROS).

---

## 2. Cost grid (peta biaya)

Untuk setiap sel:

1. **Lethal** jika occupancy ≥ `occupied_threshold` (default 65).
   Jika `allow_unknown = false`, sel `unknown` juga lethal.
2. Hitung jarak Euclidean `d` ke obstacle terdekat (distance transform,
   `scipy.ndimage.distance_transform_edt`, fallback dilation manual).
3. `hard = robot_radius + safety_margin` (default 0,125 m).
   Sel dengan `d < hard` → ∞.
4. Sel dengan `hard ≤ d < inflation_radius`:

   ```text
   cost = 1 + obstacle_penalty · (inflation_radius − d) / (inflation_radius − hard)
   ```

   Semakin dekat dinding, semakin mahal. Ini membuat A* cenderung mengambil
   jalur tengah koridor, bukan menempel dinding.

5. Sel lain: `cost = 1`.

Konsekuensi: goal yang berada di zona inflasi akan digeser ke sel bebas
terdekat (`_nearest_free_cell`), dan goal di luar peta ditolak.

---

## 3. A*

**State**: sel `(row, col)`.
**Aksi**: 8 arah (4 orthogonal + 4 diagonal bila `allow_diagonal`).
**Biaya langkah**: `1` untuk orthogonal, `√2` untuk diagonal, dikalikan biaya
sel tujuan.
**Heuristik** (octile, admissible):

```text
h = (|Δrow| + |Δcol|) + (√2 − 2) · min(|Δrow|, |Δcol|)
```

**Pseudocode:**

```text
open   ← min-heap berisi (f, g, start)
g[start] ← 0
while open tidak kosong:
    f, g, u ← pop terkecil
    if u sudah closed: continue
    if u == goal: rekonstruksi parent → return path
    closed[u] ← true
    for v in neighbor(u):
        if v closed or cost[v] == ∞: continue
        if diagonal(u,v) and salah satu sel ortogonal ∞: continue  # no corner cutting
        tentative ← g + step(u,v) · cost[v]
        if tentative < g[v]:
            parent[v] ← u
            g[v] ← tentative
            push (tentative + h(v), tentative, v)
return None
```

Implementasi: `astar.py::astar_path`, memakai `heapq`, `dict` untuk `g` dan
`parent`, serta `numpy.ndarray[bool]` untuk `closed`. Batas ekspansi
`max_expansions` (400.000) mencegah pencarian tak berujung pada peta besar.

**Kelengkapan & optimalitas**: dengan heuristik admissible pada grid 8-arah
dan biaya sel ≥ 1, A* dijamin menemukan lintasan dengan biaya minimum bila
lintasan ada.

---

## 4. Penghalusan lintasan

Lintasan A* berbentuk tangga (mengikuti sel). Dua tahap:

1. **String pulling** (`smooth_path`): dari titik jangkar, cari titik terjauh
   yang masih memiliki *line of sight* bebas; ulangi. Pemeriksaan LOS
   mengambil sampel tiap 2 cm dan menolak sel lethal (termasuk inflasi),
   sehingga penghalusan tidak pernah memotong dinding.
2. **Resampling** (`resample_path`): sisipkan titik tiap 5 cm agar pengendali
   halus.

Titik pertama selalu pose robot saat ini, titik terakhir selalu koordinat goal
persis.

---

## 5. Pengendali pure pursuit

Untuk setiap tick (20 Hz):

1. Cari titik terdekat pada lintasan (jendela 80 titik, fallback seluruh
   lintasan bila robot terlempar > 1 m).
2. Ambil titik pandang pada jarak `lookahead = 0,35 m` di depan.
3. Transformasi ke frame robot:

   ```text
   x_local =  cos(yaw)·dx + sin(yaw)·dy
   y_local = −sin(yaw)·dx + cos(yaw)·dy
   α       = atan2(y_local, x_local)
   ```

4. Jika `|α| > 0,9 rad` dan goal masih > 0,3 m → **putar di tempat**
   (`v = 0`, `ω = 1,8·α`).
5. Selain itu:

   ```text
   v = v_max · max(0.2, 1 − |α| / 1.2)
   v = v · max(0.25, d_goal / slow_radius)      # perlambatan mendekati goal
   ω = 2·v·sin(α) / lookahead                   # kurvatur pure pursuit
   ```

6. Goal dianggap tercapai bila `d_goal < 0,08 m`. Bila `enforce_goal_yaw`,
   robot berhenti lalu berputar ke yaw akhir (`|error| < 0,12 rad`).

**Watchdog**:
- `goal_timeout` (180 s) → status `TIMEOUT`.
- Tidak ada kemajuan > 5 cm selama `progress_timeout` (15 s) → replan
  (maksimum 3×), lalu `STUCK`.
- Robot menyimpang > 0,75 m dari lintasan → replan.

---

## 6. State machine misi

```text
IDLE ──goal──► WAIT_POSE ──TF siap──► (plan) ──► FOLLOWING ──goal tercapai──► ALIGNING ──► PAUSED
                    │                                 │                                    │
                    └── plan gagal ──► DONE ◄─────────┴── TIMEOUT/STUCK ──────────────────┘
                                                            (goal berikutnya)
```

Aturan Modul 3 dipertahankan: **bila satu goal gagal, misi dihentikan** dan
hasil yang sudah ada tetap ditulis ke CSV.

Log CSV (`astar_mission_log_<timestamp>.csv`):

```text
goal, x, y, yaw_rad, status, duration_s, path_length_m,
straight_distance_m, message
```

`status` ∈ `SUCCEEDED`, `TIMEOUT`, `STUCK`, `NO_PATH`.

---

## 7. Arsitektur node

```text
                 ┌──────────────────────────────┐
 /map (publish)  │        AStarNavigator        │  /goal_pose
 ◄───────────────┤                              ◄────────────── RViz
 /astar_path     │  GridMap → cost → A*         │
 ◄───────────────┤  pure pursuit                │
 /astar_status   │  mission manager             │
 ◄───────────────┤                              │
 /astar_costmap  │                              │
 ◄───────────────┤                              │
                 └──────────────┬───────────────┘
                                │ /cmd_vel (TwistStamped/Twist)
                                ▼
                        TurtleBot3 (Gazebo / robot)
                                │ TF map→base_footprint
                                └──────────────►
```

| File | Tanggung jawab |
|---|---|
| `grid_map.py` | baca YAML/PGM/PNG, occupancy, konversi world↔grid, yaw origin |
| `astar.py` | cost grid, inflasi, A*, LOS smoothing, resampling |
| `astar_navigator.py` | node, misi, pure pursuit, log, TF, publikasi |
| `record_waypoints.py` | rekam klik RViz ke CSV |
| `launch/astar_nav.launch.py` | Gazebo (opsional), TF, node, RViz |
| `tools/plan_preview.py` | uji A* offline + gambar pratinjau |

---

## 8. Kompleksitas & kinerja

- Cost grid: `O(N)` untuk distance transform (N = jumlah sel).
- A*: `O(E log V)` dengan `V = H·W` sel dan `E ≤ 8V` sisi.
  Pada peta 384×384 (147.456 sel), perencanaan selesai < 100 ms di CPU biasa.
- Pure pursuit: `O(1)` per tick (pencarian titik terdekat dibatasi jendela).
- Memori: matriks `float32` 384×384 ≈ 590 KB.

---

## 9. Tips tuning

| Masalah | Ubah |
|---|---|
| Robot terlalu dekat dinding | naikkan `safety_margin` / `inflation_radius` |
| Tidak ada lintasan di koridor sempit | turunkan `robot_radius`/`inflation_radius` |
| Robot goyang saat lurus | naikkan `lookahead`, turunkan `max_angular_speed` |
| Robot memotong sudut | turunkan `lookahead`, naikkan `obstacle_penalty` |
| Berhenti terlalu jauh dari goal | turunkan `goal_tolerance` |
| Terlalu lambat | naikkan `max_linear_speed` (burger aman ≤ 0,22 m/s) |
| Area unknown menghalangi | `allow_unknown:=true` (risiko menabrak) |
