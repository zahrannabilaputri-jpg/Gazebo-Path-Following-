# Robot Path Following di Gazebo: Hindari Rintangan dan Foto Box

Simulasi robot beroda dua (differential drive) di **Gazebo Harmonic** dengan **ROS 2 Jazzy**.
Robot mengikuti jalur **tanpa garis** (*path following*, bukan *line following*), menghindari bola yang
ditandai warna, berhenti untuk memotret dua box (biru lalu hijau), kemudian kembali ke garis finish.
Seluruh proses dapat dipantau di **RViz2**.

> Tugas **Project-1**

**Nama Kelompok**

| No | Nama | NIM |
|----|------|-----|
| 1 | Joel Mark Rodrigo | 4222401008 |
| 2 | Jonathan Adis Pratama | 4222401018 |
| 3 | Zahra Nabila Putri | 4222401028 |

---

## Daftar Isi

1. [Tujuan dan Fitur](#1-tujuan-dan-fitur)
2. [Lintasan dan Robot](#2-lintasan-dan-robot)
3. [Arsitektur Sistem](#3-arsitektur-sistem)
4. [Cara Kerja Algoritma](#4-cara-kerja-algoritma)
5. [Kebutuhan Sistem](#5-kebutuhan-sistem)
6. [Struktur Repository](#6-struktur-repository)
7. [Cara Menjalankan](#7-cara-menjalankan)
8. [Parameter yang Bisa Diatur](#8-parameter-yang-bisa-diatur)
9. [Hasil](#9-hasil)
10. [Pemecahan Masalah](#10-pemecahan-masalah)
11. [Pengembangan Selanjutnya](#11-pengembangan-selanjutnya)

---

## 1. Tujuan dan Fitur

Tujuan proyek ini adalah membuat robot yang mampu menyelesaikan satu putaran lintasan secara otomatis
di simulasi, dengan tugas berikut:

| No | Tugas | Keterangan |
|----|-------|------------|
| 1 | Mengikuti jalur | Robot bergerak mengikuti jalur referensi memakai metode *pure pursuit*, tanpa garis hitam |
| 2 | Menghindari bola | Jalur digeser otomatis agar badan robot tidak menyentuh bola hijau dan merah |
| 3 | Foto box biru | Robot berhenti di dekat box biru, menghadap box, lalu memotret dengan kamera robot |
| 4 | Foto box hijau | Robot melakukan hal yang sama pada box hijau |
| 5 | Finish | Robot kembali ke kotak start dan berhenti otomatis |
| 6 | Visualisasi | Jalur, rintangan, posisi robot, jejak, dan kamera ditampilkan di RViz2 |

## 2. Lintasan dan Robot

**Lintasan.** Bentuk lintasan didigitalkan dari gambar tugas (arena 30 x 30 satuan, 1 satuan = 1 meter
pada pengaturan bawaan). Isi arena:

- 10 bola **hijau** dan 10 bola **merah** (rintangan yang harus dihindari)
- 1 **box biru** dan 1 **box hijau** (objek yang harus difoto)
- Kotak **start/finish** di sisi kanan bawah

**Robot.** Robot berbentuk kotak dengan dua roda penggerak dan dua roda bebas (*caster*):

| Bagian | Ukuran (satuan = meter pada skala 1) |
|--------|--------------------------------------|
| Badan | 1,0 x 0,6 x 0,25 |
| Roda | jari-jari 0,2; lebar 0,12 |
| Jarak antar roda | 0,72 |
| Sensor | kamera depan 640 x 480, 10 fps |
| Penggerak | plugin `DiffDrive` (perintah `/cmd_vel`) |

## 3. Arsitektur Sistem

```
+----------------------+        +------------------+        +---------------------+
|       GAZEBO         |        |   ros_gz_bridge  |        |  path_follower.py   |
|  dunia + robot       | <----> |  /cmd_vel        | <----> |  (node ROS 2)       |
|  - odometri (/odom)  |        |  /odom           |        |  planner + pursuit  |
|  - kamera            |        |  /camera/image   |        |  + misi foto        |
+----------------------+        +------------------+        +----------+----------+
                                                                       |
                                                                       | /viz/*  (jalur, rintangan,
                                                                       v          robot, jejak)
                                                            +---------------------+
                                                            |        RViz2        |
                                                            +---------------------+
```

Alur data: Gazebo mengirim posisi robot (`/odom`) dan gambar kamera (`/camera/image`) ke ROS 2 lewat
`ros_gz_bridge`. Node `path_follower.py` menghitung kecepatan roda lalu mengirim `/cmd_vel` kembali ke
Gazebo. Node yang sama juga mengirim data tampilan ke RViz2 (`/viz/...`).

## 4. Cara Kerja Algoritma

### 4.1 Jalur referensi
Titik-titik tengah lintasan diambil dari gambar, kemudian dihaluskan dengan interpolasi **Catmull-Rom**
menjadi kurva. Jalur disimpan di `track_data.json` bersama posisi semua bola dan box. Jalur dimulai dari
kotak start, naik di sisi kanan, mengelilingi arena berlawanan arah jarum jam, dan berakhir di kotak start.

### 4.2 Planner jalur aman (penghindaran rintangan)
Jalur referensi tidak dipakai mentah. Planner menggeser tiap titik jalur ke samping (maksimal 1,3 satuan)
dengan **dynamic programming**. Untuk tiap titik ada 53 kandidat geseran, dan dipilih rangkaian geseran
dengan biaya terkecil dari tiga komponen:

1. **Penyimpangan**: semakin jauh dari jalur asli, semakin mahal.
2. **Jarak ke rintangan**: dikenai penalti jika jarak badan robot ke bola atau box kurang dari margin
   aman (0,4 satuan), dan penalti sangat besar jika bersentuhan.
3. **Kehalusan**: geseran antar titik yang berdekatan tidak boleh berubah tajam.

Awal dan akhir jalur dikunci agar robot tetap mulai dan berhenti di kotak start. Hasilnya adalah
**jalur aman** yang ditampilkan berwarna hijau di RViz2.

### 4.3 Pure pursuit (pengikut jalur)
Robot mengejar sebuah titik di depannya pada jalur aman (jarak pandang 1,3 satuan). Titik itu diubah ke
koordinat robot, lalu kelengkungan belokan dihitung:

```
kappa = 2 * y_lokal / (x_lokal^2 + y_lokal^2)
w     = v * kappa
```

Kecepatan maju `v` diturunkan otomatis di tikungan tajam dan menjelang titik berhenti.
Posisi robot diambil dari odometri `/odom`.

### 4.4 Misi foto (state machine)
Untuk tiap box (urutan mengikuti jalur: biru, lalu hijau), robot melewati lima keadaan:

```
FOLLOW  ->  TURN_BOX  ->  SETTLE  ->  (simpan foto)  ->  TURN_BACK  ->  FOLLOW
mengikuti   menghadap     menunggu                       kembali
jalur       box           gambar                         menghadap jalur
```

- Robot berhenti sekitar 2 satuan dari box, lalu berputar di tempat menghadap pusat box.
- Robot menunggu beberapa frame kamera baru, lalu menyimpan foto sebagai PNG di folder `foto/`.
- Robot berputar kembali ke arah jalur dan melanjutkan perjalanan sampai finish.

### 4.5 Penanganan reset simulasi
Jika simulasi di-reset (waktu mundur atau posisi robot melompat), controller otomatis mengulang misi dari
awal, sehingga tidak perlu dijalankan ulang.

## 5. Kebutuhan Sistem

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic
- Python 3 dengan NumPy

Instalasi paket:

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-rviz2 python3-numpy
```

## 6. Struktur Repository

```
.
├── generate_track.py   # membuat dunia Gazebo (lintasan.sdf) dan data jalur (track_data.json)
├── path_follower.py    # node ROS 2: planner, pure pursuit, misi foto, tampilan RViz2
├── simulasi.rviz       # konfigurasi RViz2 siap pakai
├── lintasan.sdf        # dunia Gazebo (dihasilkan oleh generate_track.py)
├── track_data.json     # jalur dan posisi rintangan (dihasilkan oleh generate_track.py)
├── foto/               # hasil foto box oleh robot
├── docs/               # gambar untuk dokumentasi
└── README.md
```

## 7. Cara Menjalankan

Buka **4 terminal**. Di setiap terminal, jalankan `export GZ_IP=127.0.0.1` terlebih dahulu, dan untuk
perintah ROS jalankan `source /opt/ros/jazzy/setup.bash` (pengguna zsh: `setup.zsh`).

**Terminal 1: Gazebo**

```bash
export GZ_IP=127.0.0.1
cd <folder repo ini>
python3 generate_track.py
gz sim -r lintasan.sdf
```

**Terminal 2: bridge Gazebo ke ROS 2**

```bash
export GZ_IP=127.0.0.1
source /opt/ros/jazzy/setup.bash
ros2 run ros_gz_bridge parameter_bridge '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry' '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image'
```

**Terminal 3: controller robot**

```bash
export GZ_IP=127.0.0.1
source /opt/ros/jazzy/setup.bash
cd <folder repo ini>
python3 path_follower.py
```

**Terminal 4: RViz2**

```bash
export GZ_IP=127.0.0.1
source /opt/ros/jazzy/setup.bash
rviz2 -d simulasi.rviz
```

Robot akan bergerak otomatis. Foto box tersimpan di folder `foto/`, dan log di Terminal 3 menampilkan
progres, jarak ke rintangan, serta pesan `FINISH` saat misi selesai.

**Yang terlihat di RViz2:**

| Tampilan | Arti |
|----------|------|
| Garis kuning | jalur referensi asli |
| Garis hijau | jalur aman hasil planner |
| Bola merah/hijau dan box biru/hijau | rintangan dan objek foto |
| Lingkaran kuning berlabel | titik berhenti untuk memotret |
| Kotak oranye berpanah putih | robot dan arah hadapnya |
| Garis biru | jejak yang sudah dilewati |
| Panel Kamera | gambar dari kamera robot |

## 8. Parameter yang Bisa Diatur

Tambahkan di akhir perintah controller: `python3 path_follower.py --ros-args -p NAMA:=NILAI`.
Gunakan titik desimal untuk angka, misalnya `2.0`.

| Parameter | Bawaan | Fungsi |
|-----------|--------|--------|
| `speed` | 1.0 | kecepatan maksimum (satuan per detik) |
| `lookahead` | 1.3 | jarak pandang pure pursuit |
| `margin` | 0.4 | jarak aman ke rintangan |
| `d_max` | 1.3 | geseran maksimum dari jalur asli |
| `avoid` | true | `false` mematikan penghindaran rintangan |
| `photo` | true | `false` melewati tugas foto |
| `stand_off` | 2.0 | jarak berhenti dari box saat memotret |
| `settle_time` | 1.0 | detik menunggu sebelum foto |
| `viz` | true | `false` mematikan tampilan RViz2 (lebih ringan) |

Pengaturan dunia (`SCALE`, `BALL_GAP`, `BOX_HEIGHT`, dan lain-lain) ada di bagian `KONFIGURASI`
pada `generate_track.py`. Setelah mengubahnya, jalankan ulang `python3 generate_track.py`.

## 9. Hasil

**Lintasan pada tugas**

![Lintasan](docs/lintasan.png)

**Robot di Gazebo**

![Gazebo](docs/gazebo.jpeg)

**Tampilan RViz2** (jalur, rintangan, dan posisi robot)

![RViz2](docs/rviz.jpeg)

**Foto box oleh robot**

| Box biru | Box hijau |
|----------|-----------|
| ![Foto box biru](foto/foto_box_biru.png) | ![Foto box hijau](foto/foto_box_hijau.png) |

## 10. Pemecahan Masalah

| Gejala | Penyebab dan solusi |
|--------|---------------------|
| `Exception sending a multicast message: No such device` | Gazebo tidak menemukan jaringan. Jalankan `export GZ_IP=127.0.0.1` di semua terminal |
| `source` gagal dan mencari `setup.sh` | Terminal memakai zsh. Gunakan `setup.zsh`, bukan `setup.bash` |
| Terminal bridge terlihat membeku | Bridge memang diam setelah tiga baris `Creating ... Bridge`. Pastikan perintah ditulis dalam satu baris dengan tanda kutip |
| Robot tidak bergerak | Cek `ros2 topic hz /odom` dan pastikan Gazebo tidak dalam keadaan *pause* |
| Foto dilewati dengan peringatan | Bridge belum menyertakan `/camera/image` |
| Robot menyentuh bola | Naikkan `margin` (misalnya `0.6`), atau matikan RViz dengan `-p viz:=false` agar lebih ringan |
| RViz2 kosong atau crash | Jalankan dengan `QT_QPA_PLATFORM=xcb rviz2 -d simulasi.rviz` |
| Topik `/viz/...` tidak muncul | Controller yang berjalan masih proses lama. Hentikan dengan Ctrl+C lalu jalankan lagi |

## 11. Pengembangan Selanjutnya

- Menambahkan sensor jarak (lidar) agar robot mendeteksi rintangan sendiri tanpa peta.
- Mendeteksi warna bola dan box langsung dari kamera.
- Membuka atau menggabungkan hasil foto secara otomatis untuk laporan.
- Menggunakan Nav2 untuk perencanaan jalur global.

---

