# Implementasi Path Planning RRT & RRT* pada Mobile Robot (ROS 2 Jazzy & Simulasi 2D)

Proyek ini merupakan implementasi algoritma **Rapidly-Exploring Random Tree (RRT)** dan **RRT\*** untuk perencanaan jalur (*path planning*) bebas tabrakan pada robot industri maupun *autonomous mobile robot* (**TurtleBot3 Burger**).

Disusun berdasarkan materi presentasi **Robot Industri — Kelompok 11**:
* **Hernandia Kafshoh A.M** (`23050874236`)
* **Romeo Heradhiningrat** (`23050874246`)
* **Nadya** (`23050874260`)

---

## 1. Gambaran Umum Konsep

**Path Planning** adalah proses mencari rangkaian titik atau rute dari posisi awal (*start*) menuju posisi tujuan (*goal*) tanpa menabrak penghalang (*obstacle*).

### Cara Kerja RRT & RRT*
Algoritma RRT membangun sebuah pohon pencarian di ruang bebas (*free space*) melalui empat tahapan utama:
1. **Random Sampling (+ Goal Bias):** Mengambil titik acak $x_{\text{rand}}$ di ruang pencarian, dengan sebagian probabilitas diarahkan langsung ke titik tujuan agar pertumbuhan pohon lebih terarah.
2. **Nearest Neighbor:** Mencari simpul pohon yang jarak Euclidean-nya paling dekat dengan $x_{\text{rand}}$, yaitu $x_{\text{near}} = \arg\min_{x \in T} d(x, x_{\text{rand}})$.
3. **Steering / Extension:** Menumbuhkan cabang baru $x_{\text{new}}$ dari $x_{\text{near}}$ ke arah $x_{\text{rand}}$ sejauh panjang langkah maksimum $\eta$.
4. **Collision Checking:** Memeriksa apakah segmen garis dari $x_{\text{near}}$ ke $x_{\text{new}}$ memotong rintangan. Jika aman, simpul ditambahkan ke pohon; jika menabrak, simpul dibuang.

### Peningkatan Kualitas Jalur
* **Path Query (Shortcut Pruning):** Menghapus simpul-simpul perantara yang tidak perlu apabila koneksi garis lurus antar dua simpul tidak bersebelahan bebas dari tabrakan, sehingga jalur menjadi lebih lurus dan pendek.
* **RRT\* (Asymptotic Optimality):** Menambahkan pemilihan induk (*best parent*) dengan biaya terkecil dalam radius tetangga serta penyambungan ulang (*rewiring*) cabang di sekitarnya agar jalur semakin mendekati optimal.

---

## 2. Struktur File Program

| Nama File | Deskripsi | Lingkungan Eksekusi |
| :--- | :--- | :--- |
| `rrt_path_planning.py` | Simulasi visual 2D ($100 \times 100$) yang membandingkan pohon RRT standar, *Path Query*, dan RRT* beserta grafik node diterima/ditolak. | Python 3 + `matplotlib` |
| `turtlebot3_rrt.py` | Node ROS 2 ringan (*single-node*) yang menghubungkan sensor LiDAR (`/scan`), odometri (`/odom`), dan `/goal_pose` RViz2 untuk menggerakkan TurtleBot3 Burger. | Ubuntu 24.04 + ROS 2 Jazzy + Gazebo |
| `turtlebot3_rrt_nav.py` | Versi modular lengkap dengan *Occupancy Grid Costmap 2D*, *Inflation Radius*, *Dynamic Window Approach (DWA)*, dan pencatatan metrik evaluasi otomatis. | Ubuntu 24.04 + ROS 2 Jazzy + Gazebo |

---

## 3. Prasyarat Sistem

### A. Untuk Simulasi Visual 2D (`rrt_path_planning.py`)
* Python 3.8 atau lebih baru
* Pustaka `matplotlib`:
  ```bash
  pip install matplotlib
  ```

### B. Untuk Simulasi Robot di ROS 2 (`turtlebot3_rrt.py`)
* **OS:** Ubuntu 24.04 LTS
* **Middleware:** ROS 2 Jazzy Jalisco
* **Paket Simulasi:** `turtlebot3`, `turtlebot3_simulations` (Gazebo), dan `rviz2`
  ```bash
  sudo apt update
  sudo apt install ros-jazzy-turtlebot3* ros-jazzy-rviz2
  ```

---

## 4. Cara Menjalankan Program

### Mode 1: Simulasi Visual 2D (Standalone)
Jalankan skrip untuk melihat perbandingan grafik pertumbuhan pohon RRT, hasil pelurusan jalur (*Path Query*), dan RRT*:
```bash
python3 rrt_path_planning.py
```
Hasil evaluasi (jumlah iterasi, node diterima/ditolak, panjang jalur, dan waktu komputasi) akan tercetak di terminal dan gambar grafik tersimpan sebagai `hasil_simulasi_rrt.png`.

---

### Mode 2: Simulasi Autonomous Navigation pada TurtleBot3 (ROS 2 Jazzy)

#### Langkah 0 — Bersihkan seluruh sisa proses Gazebo dan RViz2 yang masih menyangkut (Terminal 1)
```bash
pkill -9 -f "gz|ruby|rviz2|parameter_bridge|robot_state_publisher"
```

#### Langkah 1 — Jalankan Dunia Simulasi Gazebo (Terminal 1)
```bash
source /opt/ros/jazzy/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```
> **Catatan:** Pastikan tombol **Play (▶)** di pojok kiri bawah jendela Gazebo dalam keadaan aktif (tidak *Pause*).

#### Langkah 2 — Buka & Atur RViz2 (Terminal 2)
```bash
source /opt/ros/jazzy/setup.bash
rviz2
```
Konfigurasi tampilan pada panel kiri **RViz2**:
1. **Global Options $\rightarrow$ Fixed Frame:** Ubah dari `map` menjadi `odom`.
2. Klik **Add** $\rightarrow$ tab **By display type** $\rightarrow$ pilih **RobotModel** (atur *Description Topic* ke `/robot_description`).
3. Klik **Add** $\rightarrow$ tab **By topic** $\rightarrow$ pilih `/scan` (**LaserScan**). Jika titik pantulan laser belum muncul, ubah *Reliability Policy* pada `/scan` menjadi **Best Effort**.
4. Klik **Add** $\rightarrow$ tab **By topic** $\rightarrow$ pilih `/planned_path` (**Path**) untuk melihat garis rute RRT/RRT*.

#### Langkah 3 — Jalankan Node RRT / RRT* Navigator (Terminal 3)
* **Menjalankan dengan RRT\* (Default):**
  ```bash
  source /opt/ros/jazzy/setup.bash
  python3 ~/turtlebot3_ws/src/turtlebot3_rrt_simple.py
  ```
* **Menjalankan dengan RRT Standar:**
  ```bash
  source /opt/ros/jazzy/setup.bash
  python3 ~/turtlebot3_ws/src/turtlebot3_rrt_simple.py --ros-args -p use_rrt_star:=false
  ```

#### Langkah 4 — Memberi Titik Tujuan & Uji Obstacle Avoidance
1. Klik tombol **2D Goal Pose** pada *toolbar* atas RViz2.
2. Klik dan tarik panah di area kosong pada peta untuk menentukan posisi dan arah tujuan robot.
3. Garis jalur `/planned_path` akan muncul dan TurtleBot3 Burger di Gazebo akan bergerak mengikuti jalur menuju target.
4. Untuk menguji **replanning dinamis**, tambahkan rintangan baru (*box* atau *cylinder*) di depan jalur robot pada Gazebo; sistem akan otomatis menghitung ulang jalur RRT untuk menghindar.

---

## 5. Parameter Konfigurasi Node ROS 2

Parameter berikut dapat disesuaikan saat menjalankan node menggunakan argumen `--ros-args -p nama_parameter:=nilai`:

| Parameter | Default | Keterangan |
| :--- | :--- | :--- |
| `use_rrt_star` | `True` | `True` untuk mengaktifkan optimasi *best parent* & *rewiring* (RRT*), `False` untuk RRT standar. |
| `eta` | `0.30` | Panjang langkah maksimum tiap pertumbuhan cabang pohon (meter). |
| `goal_bias` | `0.15` | Probabilitas pengambilan sampel langsung ke titik tujuan ($0.0 - 1.0$). |
| `max_iter` | `500` | Jumlah iterasi maksimum dalam satu kali pencarian jalur. |
| `safe_radius` | `0.22` | Radius jarak aman minimum antara jalur dengan titik rintangan LiDAR (meter). |

---

## 6. Troubleshooting

* **Tampilan RViz2 hanya kotak abu-abu kosong:** Itu adalah tampilan bawaan RViz2 sebelum konfigurasi dimuat. Ikuti **Langkah 2** pada bagian *Mode 2* untuk mengatur `Fixed Frame` ke `odom` dan menambahkan `RobotModel`, `/scan`, serta `/planned_path`.
* **Robot tidak bergerak setelah klik `2D Goal Pose`:**
  * Periksa jendela Gazebo dan pastikan simulasi tidak dalam kondisi *Pause*.
  * Pastikan tipe pesan `/cmd_vel` sesuai dengan jembatan Gazebo ROS 2 Jazzy (`geometry_msgs/msg/TwistStamped`). Program sudah mendeteksi tipe ini secara otomatis.
* **Jalur gagal ditemukan di lorong sempit:** Perkecil nilai `safe_radius` atau `eta`, serta perbanyak `max_iter`:
  ```bash
  python3 ~/turtlebot3_ws/src/turtlebot3_rrt_simple.py --ros-args -p eta:=0.20 -p safe_radius:=0.18 -p max_iter:=1000
  ```
