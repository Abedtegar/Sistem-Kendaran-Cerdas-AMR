"""Pose control robot JetRacer (mode P3-DX): robot menuju pose target (x, y, theta).

Jalankan:  ./ros.sh python3 /workspace/tugas/pose_control.py
Ketik target "x y theta" (meter, meter, derajat) relatif pose robot saat program mulai:
x = depan, y = kiri, theta + = berlawanan jarum jam.  Ctrl-C = batal, q = keluar.

Strategi (robot = mobil, tidak bisa berputar di tempat):
  - Dihitung di frame target: sumbu x = arah hadap target, titik asal = target.
  - MASUK : pure pursuit maju ke garis target (sumbu x), lalu lurus masuk ke target.
            Datang lurus searah garis -> orientasi akhir otomatis benar.
  - ATUR  : kalau robot terlalu dekat / di depan target / meleset, robot bergerak
            (maju atau mundur) ke titik di garis target sejauh D_ATUR di belakang
            target, lalu MASUK lagi.
!! Percobaan pertama: ANGKAT RODA dari lantai.
"""
import math
import sys
import time

import p3dx
from nav_msgs.msg import Odometry

# ---------------- Parameter ----------------
V_MAX = 0.25            # kecepatan maksimum [m/s]
V_MIN = 0.08            # kecepatan minimum, supaya mobil tetap bisa belok [m/s]
K_V = 0.5               # perlambatan dekat target: v = K_V * jarak
W_MAX = 1.5             # kecepatan sudut maksimum [rad/s]
R_MIN = 0.5             # radius belok minimum robot [m]  -> UKUR di robot!
LD = 0.4                # jarak lookahead pure pursuit [m]
D_ATUR = 2 * R_MIN + LD # jarak lurus sebelum target [m]
TOL_POS = 0.05          # toleransi posisi [m]
TOL_THETA = math.radians(10)
MAX_ULANG = 3           # coba ulang maksimal kalau meleset
r = 0.0975              # jari-jari roda P3-DX [m]
L = 0.331               # jarak antar roda P3-DX [m]


def wrap(a):
    """Batasi sudut ke [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def batas(x, lo, hi):
    return max(lo, min(hi, x))


def frame_target(pose, target):
    """Pose robot dilihat dari frame target -> (xr, yr, tr)."""
    dx, dy = pose[0] - target[0], pose[1] - target[1]
    c, s = math.cos(target[2]), math.sin(target[2])
    return c * dx + s * dy, -s * dx + c * dy, wrap(pose[2] - target[2])


def kejar(xr, yr, tr, tx, v, arah):
    """Pure pursuit ke titik (tx, 0) di garis target. arah: +1 maju, -1 mundur."""
    th = tr if arah > 0 else wrap(tr + math.pi)      # mundur = "depan" dibalik
    dx, dy = tx - xr, -yr
    lx = math.cos(th) * dx + math.sin(th) * dy       # titik tujuan di frame robot
    ly = -math.sin(th) * dx + math.cos(th) * dy
    k_max = 1.0 / R_MIN                              # kelengkungan maksimum
    if lx <= 0:                                      # titik di belakang: belok penuh
        k = k_max if ly >= 0 else -k_max
    else:
        k = batas(2 * ly / (lx * lx + ly * ly), -k_max, k_max)
    return arah * v, batas(v * k, -W_MAX, W_MAX)


def arah_atur(xr, yr, tr):
    """Maju (+1) atau mundur (-1) menuju titik di belakang robot pada garis target."""
    sudut = math.atan2(-yr, -LD)
    return 1 if abs(wrap(sudut - tr)) <= math.pi / 2 else -1


# ---------------- Robot ----------------
clientID = p3dx.connect()
motorHandle = p3dx.getMotorHandle(clientID)
odom = {"pose": None, "t": 0.0}


def on_odom(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    odom["pose"], odom["t"] = (p.x, p.y, yaw), time.monotonic()


clientID.node.create_subscription(Odometry, "/odom", on_odom, 10)
t = time.monotonic()
while odom["pose"] is None and time.monotonic() - t < 5.0:
    time.sleep(0.05)
if odom["pose"] is None:
    sys.exit("Tidak ada data /odom - robot menyala? ROBOT_IP benar?")


def kirim(v, w):
    """(v, w) -> kecepatan sudut roda P3-DX [kiri, kanan] (rad/s)."""
    p3dx.setWheelVel(clientID, motorHandle, [(v - w * L / 2) / r, (v + w * L / 2) / r])


# ---------------- Program utama ----------------
x0, y0, t0 = odom["pose"]
while True:
    kirim(0, 0)
    try:
        teks = input('\nTarget "x y theta(derajat)" relatif posisi awal, q = keluar: ').strip()
    except (KeyboardInterrupt, EOFError):
        break
    if teks.lower() == "q":
        break
    try:
        x, y, th = [float(s) for s in teks.split()]
    except ValueError:
        print("Format salah. Contoh: 1 0.5 90")
        continue

    # Target relatif posisi awal -> koordinat odom
    target = (x0 + math.cos(t0) * x - math.sin(t0) * y,
              y0 + math.sin(t0) * x + math.cos(t0) * y,
              wrap(t0 + math.radians(th)))

    xr, yr, tr = frame_target(odom["pose"], target)
    siap = -xr >= 1.2 * LD and abs(tr) < math.radians(45) and abs(yr) < 0.5 * -xr
    mode = "MASUK" if (xr <= -D_ATUR or siap) else "ATUR"
    arah = arah_atur(xr, yr, tr)
    ulang = 0
    v_h = w_h = 0.0
    try:
        while True:
            if time.monotonic() - odom["t"] > 0.5:
                print("\n!! /odom berhenti datang - robot dihentikan")
                break
            xr, yr, tr = frame_target(odom["pose"], target)

            if mode == "MASUK" and xr >= 0:          # sudah sampai / melewati target
                if (abs(yr) < TOL_POS and abs(tr) < TOL_THETA) or ulang >= MAX_ULANG:
                    break
                ulang += 1
                mode, arah = "ATUR", arah_atur(xr, yr, tr)
            if mode == "ATUR" and xr <= -D_ATUR:
                mode = "MASUK"

            if mode == "MASUK":
                v = batas(K_V * math.hypot(xr, yr), V_MIN, V_MAX)
                v, w = kejar(xr, yr, tr, xr + LD, v, +1)
            else:
                v, w = kejar(xr, yr, tr, xr - LD, 0.8 * V_MAX, arah)

            v_h = 0.85 * v_h + 0.15 * v                # akselerasi halus
            w_h = 0.85 * w_h + 0.15 * w
            w_h = batas(w_h, -abs(v_h) / R_MIN, abs(v_h) / R_MIN)   # mobil: tak belok saat diam
            kirim(v_h, w_h)
            print("\r%-5s jarak %.2f m | err theta %+6.1f deg | v %+.2f w %+.2f   "
                  % (mode, math.hypot(xr, yr), math.degrees(-tr), v_h, w_h), end="", flush=True)
            time.sleep(0.02)                          # 50 Hz
    except KeyboardInterrupt:
        print("\nDibatalkan.")

    kirim(0, 0)
    time.sleep(0.3)
    xr, yr, tr = frame_target(odom["pose"], target)
    ok = abs(yr) < TOL_POS and abs(tr) < TOL_THETA
    print("\n%s: err posisi %.3f m, err theta %+.1f deg, coba ulang %d"
          % ("BERHASIL" if ok else "SELESAI", math.hypot(xr, yr), math.degrees(-tr), ulang))

p3dx.disconnect(clientID)
print("Program selesai")
