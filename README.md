# Pose Control: CoppeliaSim → Robot JetRacer

Robot bergerak ke **pose target `(x, y, θ)`**, yaitu posisi *dan* arah hadap,
lalu berhenti. Satu kontroler yang sama dipakai di dua tempat:

- **Simulasi:** Pioneer P3DX di CoppeliaSim (Windows, Python remote API)
- **Robot asli:** JetRacer mode P3-DX (Linux, ROS 2 Humble lewat `ros.sh`)

Robot asli adalah **mobil Ackermann**: tidak bisa berputar di tempat dan
radius beloknya terbatas. Karena itu kontroler dirancang untuk mobil sejak
awal, dan di simulasi P3DX dibatasi supaya bergerak seperti mobil juga.
Perilaku yang terlihat di simulasi = perilaku yang diharapkan di robot.

---

## 1. File

```
Sistem Kendaran/
├── README.md                              ← dokumen ini
├── jetracer-kit-mahasiswa-main/
│   └── tugas/
│       ├── pose_control.py                ← PROGRAM ROBOT SATU FILE (untuk dinilai)
│       ├── pose_controller.py             ← KONTROLER (dipakai sim & robot)
│       ├── pose_control_robot.py          ← program robot asli
│       └── pose_polar_robot.py            (versi lama, lihat bagian 8)
└── coppelia_mposeC-main/
    ├── pose_control_sim.py                ← program simulasi
    ├── pose_polar_sim.py                  (versi lama, lihat bagian 8)
    ├── pose_control.py                    (program asli dari tugas, P3DX diff-drive)
    ├── m_p3dx.py, sim.py, simConst.py, remoteApi.dll
    ├── simscene.ttt
    └── requirements.txt                   (numpy, keyboard)
```

**`tugas/pose_control.py`** adalah versi robot yang berdiri sendiri dalam satu
file (hanya butuh `p3dx` dari kit). Strateginya sama dengan `pose_controller.py`,
ditulis ulang tanpa class: mode `MASUK` = APPROACH, `ATUR` = REPOSITION.
Jalankan dengan `./ros.sh python3 /workspace/tugas/pose_control.py`. Cara
pakai dan input sama dengan bagian 6–7. Parameternya ada di bagian atas
file itu sendiri, jadi mengubah `pose_controller.py` **tidak** memengaruhinya.

`pose_control_sim.py` mengimpor `pose_controller.py` dari folder
`jetracer-kit-mahasiswa-main/tugas/`. **Kedua folder harus tetap
bersebelahan.** Kalau parameter atau kontroler diubah, cukup ubah satu file
itu, dan simulasi serta robot ikut berubah.

---

## 2. Arsitektur sistem

```
                    ┌────────────────────────────────────┐
                    │        pose_controller.py          │
   pose (x,y,θ) ──▶ │  PoseController.update(pose)       │ ──▶ (v, ω)
   target ────────▶ │  state machine + pure pursuit      │
                    └────────────────────────────────────┘
                                     │
               filter akselerasi + batas ω ≤ |v|/r_min
                                     │
                          wheels_from_twist(v, ω)
                                     │
                              (φ_kiri, φ_kanan) rad/s
             ┌───────────────────────┴───────────────────────┐
   pose_control_sim.py                              pose_control_robot.py
   baca_pose():  m_p3dx.getPosition                 baca_pose():  topik /odom
   kirim_roda(): m_p3dx.setWheelVel [kanan, kiri]   kirim_roda(): p3dx.setWheelVel [kiri, kanan]
             │                                               │
      CoppeliaSim (P3DX)                    PC ── ROS 2 /cmd_wheel_vel ──▶ JetRacer
                                                  firmware → kemudi Ackermann
```

Siklus kontrol berjalan **50 Hz**:
1. **Baca pose robot.** Di simulasi dari simulator, di robot dari odometri encoder `/odom`.
2. **Hitung `(v, ω)`** dengan kontroler.
3. **Haluskan:** `v = 0.85·v_lama + 0.15·v_baru` (dan ω sama), lalu potong `|ω| ≤ |v|/r_min`.
   Dengan begitu tidak pernah ada perintah "belok di tempat".
4. **Ubah ke kecepatan roda P3-DX** (r = 0.0975 m, jarak roda 0.331 m):
   `φ_R = (v + ω·L/2)/r`, `φ_L = (v − ω·L/2)/r`.
5. **Kirim.** Di robot, firmware mengubah kecepatan roda P3-DX itu menjadi
   kecepatan motor belakang + sudut kemudi. Parameter r dan L-nya sama dengan
   model Coppelia, jadi angka yang sama menghasilkan gerak yang sama.

> **Urutan roda berbeda.** `m_p3dx.setWheelVel` (Coppelia) menerima
> `[kanan, kiri]`, sedangkan `p3dx.setWheelVel` (kit robot) menerima
> `[kiri, kanan]`. Ini sudah ditangani di `kirim_roda()` masing-masing
> program. Jangan disamakan, atau arah belok akan terbalik.

---

## 3. Strategi kontrol

### Ide: "parkir di sepanjang garis target"

Semua dihitung di **frame target**: titik asal = posisi target, sumbu x =
arah hadap target. Garis target adalah sumbu x itu. Kalau robot tiba di
titik asal sambil **berjalan maju di sepanjang garis itu**, orientasinya
otomatis sudah benar. Mobil tidak perlu (dan tidak bisa) memutar badan di
tempat.

```
                      garis target (arah θ target)
   ──────────────●━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━▶●  TARGET
        titik tujuan     ◀── d_approach ──▶
        REPOSITION            APPROACH: pure pursuit ke titik
                              di garis, Ld di depan robot
```

### State machine

| State | Kapan | Yang dilakukan |
|---|---|---|
| **APPROACH** | Robot berada di belakang target dan cukup jauh, atau sudah kira-kira searah | **Pure pursuit maju** ke titik `(x_r + Ld, 0)` di garis target. Robot menyatu ke garis, lalu lurus masuk. Kecepatan melambat saat mendekat: `v = k_v · jarak`, dibatasi `[v_min, v_max]` |
| (cek di target) | Robot melewati target (`x_r ≥ 0`) | Galat posisi < 5 cm **dan** galat arah < 10° → **DONE**. Kalau tidak → **REPOSITION** (maksimal 3 kali coba ulang) |
| **REPOSITION** | Robot terlalu dekat, di depan target, atau salah arah | Pure pursuit ke titik di garis target **di belakang** robot. Arah maju atau mundur dipilih otomatis sesuai letak titik itu. Berlanjut sampai robot berada `d_approach` di belakang target, lalu kembali ke **APPROACH** |
| **DONE** | | `v = ω = 0` |

Batasan mobil selalu dijaga: `|v| ≥ v_min` selama bergerak (mobil tidak
bisa belok kalau diam), `|ω| ≤ |v|/r_min` (radius belok minimum), dan
`|ω| ≤ w_max`.

### Kenapa bukan kontroler polar biasa (`ρ, α, β`)?

Kontroler polar (Astolfi/Siegwart) meminta belokan **makin tajam** saat
robot makin dekat target. Mobil tidak bisa belok lebih tajam dari `r_min`,
jadi robot hanya **mengitari target tanpa pernah sampai**. Hasil uji offline
(model mobil, 44 kombinasi target, waktu maksimal 60 s):

| Kontroler | Posisi tercapai | Posisi + orientasi (< 15°) |
|---|---|---|
| Polar + batas radius belok (`pose_polar_*.py`) | 16 / 44 | 12 / 44 |
| Garis + reposisi (`pose_controller.py`) | **44 / 44** | **44 / 44** |

---

## 4. Parameter

Semua parameter ada di `PoseController.__init__` di
[`pose_controller.py`](jetracer-kit-mahasiswa-main/tugas/pose_controller.py).

| Parameter | Default | Arti |
|---|---|---|
| `v_max` | 0.25 m/s | kecepatan maksimum (batas driver robot 0.5) |
| `v_min` | 0.08 m/s | kecepatan minimum saat bergerak, supaya mobil tetap bisa belok |
| `k_v` | 0.5 | perlambatan mendekati target, `v = k_v · jarak` |
| `w_max` | 1.5 rad/s | batas ω (batas driver 2.0) |
| **`r_min`** | **0.5 m** | **radius belok minimum. Ukur di robot asli!** |
| `lookahead` | `max(0.3, 0.8·r_min)` = 0.4 m | jarak lookahead pure pursuit. Lebih besar = lebih halus tapi lebih lambat menyatu ke garis |
| `d_approach` | `2·r_min + lookahead` = 1.4 m | panjang lintasan lurus sebelum target |
| `pos_tol` | 0.05 m | toleransi posisi |
| `head_tol` | 10° | toleransi orientasi |
| `max_retry` | 3 | jumlah maksimal coba ulang REPOSITION |

### Mengukur `r_min` di robot (wajib sebelum uji di lantai)

1. Jalankan robot pelan dengan belokan penuh, misalnya:
   ```bash
   ./ros.sh ros2 topic pub -r 10 /cmd_vel geometry_msgs/Twist "{linear: {x: 0.15}, angular: {z: 2.0}}"
   ```
2. Ukur **diameter lingkaran** yang dilalui robot, lalu bagi dua.
3. Isi `r_min` **10–20% lebih besar** dari hasil ukur.

Kalau `r_min` di kode lebih kecil dari kemampuan robot, robot akan meleset
dari garis dan lebih sering REPOSITION. Kalau terlalu besar, robot hanya
butuh ruang lebih banyak.

**Ruang kerja:** robot bisa mundur atau memutar sejauh `d_approach` (± 1.4 m)
di belakang target. Siapkan area kosong sekitar 1.5 m di sekitar target dan
posisi awal.

---

## 5. Cara menggunakan: simulasi (Windows)

**Persiapan, sekali saja.** Venv sudah ada di `coppelia_mposeC-main/.venv`.
Kalau perlu dibuat ulang:
```powershell
cd coppelia_mposeC-main
py -3.13 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```
> Pakai `py -3.13`, bukan `python`. Di PC ini `python` mengarah ke Python
> bawaan Inkscape.

**Menjalankan:**
1. Buka `simscene.ttt` di CoppeliaSim. Scene harus berisi `/PioneerP3DX`
   dan menjalankan `simRemoteApi.start(1998)`. Objek `Disc` **tidak** diperlukan.
2. Tekan **Play**.
3. Di terminal:
   ```powershell
   cd coppelia_mposeC-main
   .\.venv\Scripts\python.exe pose_control_sim.py
   ```
4. Ketik target, lalu Enter (lihat bagian 7).

---

## 6. Cara menggunakan: robot asli (Linux)

**Prasyarat:** PC Linux yang sudah menjalankan `./setup.sh` (Docker Engine,
image ROS 2, firewall), satu jaringan dengan robot. Lihat
[README kit](jetracer-kit-mahasiswa-main/README.md).

1. Nyalakan robot. Tunggu sampai IP muncul di layar OLED.
2. Cek sambungan:
   ```bash
   cd jetracer-kit-mahasiswa-main
   export ROBOT_IP=10.17.36.90          # ganti dengan IP di OLED
   ./ros.sh ros2 topic list             # harus ada /odom dan /cmd_wheel_vel
   ```
3. **Uji pertama: angkat roda dari lantai.** Jalankan program, beri target
   kecil, dan pastikan arah roda dan kemudi masuk akal (target ke kiri →
   kemudi ke kiri).
   ```bash
   ./ros.sh python3 /workspace/tugas/pose_control_robot.py
   ```
4. Turunkan robot di area kosong, lalu jalankan lagi dan ketik target.

**Keamanan:**
- **Ctrl-C** saat robot bergerak membatalkan target dan robot berhenti.
- Kalau `/odom` berhenti datang lebih dari 0.5 s, robot dihentikan.
- Kalau program berhenti atau crash, `lib/p3dx.py` menghentikan robot.
- **Hanya satu PC** yang boleh mengendalikan robot pada satu waktu.

---

## 7. Input dan output

Target diketik sebagai `x y theta`, dalam meter, meter, dan **derajat**,
**relatif terhadap pose robot saat program dimulai**:

```
          +x (depan robot saat start)
           ▲
           │      theta + = berlawanan jarum jam
   +y ◀────●      theta 0 = menghadap arah awal robot
   (kiri)  robot saat start
```

| Input | Arti |
|---|---|
| `1.5 0 0` | 1.5 m lurus ke depan, menghadap depan |
| `1 0.5 90` | 1 m depan, 0.5 m kiri, menghadap kiri |
| `0 0 0` | kembali ke posisi dan arah awal |
| `-1 0 0` | 1 m di belakang, tetap menghadap depan (robot mundur) |
| `0.3 0 180` | 30 cm di depan, menghadap balik (robot memutar lewat REPOSITION) |
| `q` | keluar |

Selama bergerak, terminal menampilkan:
```
APPROACH   jarak 0.42 m | err theta  +12.3 deg | v +0.21 w +0.35
```
Saat selesai:
```
BERHASIL: err posisi 0.002 m, err theta +9.5 deg, coba ulang 0
```
- `BERHASIL` berarti galat masuk toleransi.
- `SELESAI` berarti batas coba ulang habis sebelum galat masuk toleransi.
- `coba ulang` adalah berapa kali REPOSITION terjadi.

Semua target selama satu sesi diukur dari pose awal yang sama. Jadi
`0 0 0` selalu berarti "kembali ke titik start".

---

## 8. Catatan penting

**Odometri robot asli melenceng (drift).** `/odom` dihitung dari encoder
roda, jadi galatnya menumpuk seiring jarak tempuh, terutama saat banyak
belok dan mundur. "BERHASIL" artinya robot *yakin* sudah sampai menurut
odometri. Posisi sebenarnya bisa meleset beberapa cm hingga puluhan cm
setelah beberapa target. Untuk akurasi lebih baik, pakai lokalisasi SLAM
dari kit (`nav/localization.launch.py`) dan ganti `baca_pose()` untuk
membaca TF `map → base_footprint` (contoh pembacaannya ada di
`nav/posisi_robot.py`). Ini **belum** diimplementasikan.

**Simulasi vs robot.** P3DX di Coppelia sebenarnya bisa berputar di tempat.
Di program simulasi kemampuan itu sengaja tidak dipakai. Respon motor, slip,
dan radius belok asli robot tetap berbeda, jadi uji di robot tetap perlu.

**Versi lama `pose_polar_sim.py` / `pose_polar_robot.py`.** Ini kontroler
polar dalam satu file. Kodenya sederhana dan mudah dibaca, tapi terkena
masalah mengitari target (bagian 3). Berhentinya hanya berdasarkan jarak
(tanpa cek orientasi), dan tidak ada batas waktu, jadi untuk target yang
tidak bisa dicapai robot berputar terus sampai Ctrl-C. Simpan sebagai
pembanding untuk laporan, dan pakai `pose_control_*.py` untuk percobaan.

---

## 9. Kalau ada masalah

| Gejala | Penyebab | Solusi |
|---|---|---|
| `Gagal tersambung ke CoppeliaSim` | Simulasi belum Play / remote API tidak di port 1998 | Play dulu; cek script `simRemoteApi.start(1998)` di scene |
| `pose_controller.py tidak ditemukan` | Folder `coppelia_mposeC-main` dipindah, tidak lagi bersebelahan dengan kit | Letakkan kedua folder dalam satu folder induk |
| `Tidak ada data /odom` | Robot belum menyala, IP salah, firewall | Cek `./ros.sh ros2 topic list`; README kit bagian 6 |
| Robot belok ke arah yang salah | Urutan roda tertukar | Jangan ubah `kirim_roda()`; Coppelia `[kanan, kiri]`, kit `[kiri, kanan]` |
| Robot sering REPOSITION / `SELESAI` | `r_min` di kode lebih kecil dari kemampuan robot, atau lantai licin | Ukur ulang `r_min` (bagian 4), naikkan sedikit |
| Robot keluar area | `d_approach` ± 1.4 m di belakang target | Beri ruang lebih, atau kecilkan `r_min`/`lookahead` kalau robot memang mampu |
| Robot diam padahal ada target | Ackermann: v = 0 → tidak bisa belok | Tidak terjadi di program ini (`v_min`); kalau terjadi, cek `/odom` masih datang |
| Posisi akhir meleset dari tanda di lantai | Drift odometri | Lihat bagian 8 (pakai SLAM) |

---

## 10. Status pengujian

| Uji | Status |
|---|---|
| Kontroler: 44 kombinasi target, model mobil (radius belok 0.45 m, tidak belok saat diam) | 44/44 berhasil (posisi + orientasi) |
| `pose_control_sim.py` dan `pose_control_robot.py` end-to-end dengan simulator/ROS diganti stub mobil, 5 target berurutan + input salah + `q` | Semua BERHASIL (galat ≤ 3 mm, ≤ 10°), 0 perintah melanggar radius belok, hasil kedua program identik |
| Di CoppeliaSim sungguhan | **Belum diuji** |
| Di robot JetRacer sungguhan | **Belum diuji**: ukur `r_min`, uji roda terangkat dulu |
