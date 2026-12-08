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
V_MIN = 0.2             # kecepatan minimum, supaya mobil tetap bisa belok [m/s]
K_V = 0.5               # perlambatan dekat target: v = K_V * jarak
W_MAX = 1.5             # kecepatan sudut maksimum [rad/s]
R_MIN = 1             # radius belok minimum robot [m]  -> UKUR di robot!
LD = 0.5                # jarak lookahead pure pursuit [m]
D_ATUR = 0.8 * R_MIN + LD # jarak lurus sebelum target [m]
TOL_POS = 0.1          # toleransi posisi [m]
TOL_THETA = math.radians(20)
MAX_ULANG = 1           # coba ulang maksimal kalau meleset
LOG_SETIAP = 10         # cetak 1 baris log tiap N putaran (10 x 20 ms = 5x per detik)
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
    hitung = {"tx": tx, "lx": lx, "ly": ly, "k": k}  # untuk log
    return arah * v, batas(v * k, -W_MAX, W_MAX), hitung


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
    roda = [(v - w * L / 2) / r, (v + w * L / 2) / r]
    p3dx.setWheelVel(clientID, motorHandle, roda)
    return roda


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
    n = 0
    t_mulai = time.monotonic()
    px, py, pt = odom["pose"]
    print("\n=== TARGET BARU ===")
    print("Pose robot (odom) : x %+.3f  y %+.3f  theta %+7.1f deg" % (px, py, math.degrees(pt)))
    print("Target (odom)     : x %+.3f  y %+.3f  theta %+7.1f deg"
          % (target[0], target[1], math.degrees(target[2])))
    print("Robot di frame target: xr %+.3f  yr %+.3f  tr %+.1f deg  (jarak %.3f m)"
          % (xr, yr, math.degrees(tr), math.hypot(xr, yr)))
    print("Cek langsung MASUK: xr <= -D_ATUR (%.2f)? %s | siap (lurus & cukup jauh)? %s"
          % (-D_ATUR, xr <= -D_ATUR, siap))
    print("Mode awal: %s%s" % (mode, "" if mode == "MASUK" else
                                 " arah %s" % ("MAJU" if arah > 0 else "MUNDUR")))
    print("\n %6s %-5s | %7s %7s %7s | %7s %7s %7s | %6s %6s %6s %6s | %6s %6s | %6s %6s | %6s %6s"
          % ("t[s]", "mode", "x", "y", "th[deg]", "xr", "yr", "tr[deg]",
             "tx", "lx", "ly", "kappa", "v_cmd", "w_cmd", "v", "w", "phiL", "phiR"))
    try:
        while True:
            if time.monotonic() - odom["t"] > 0.5:
                print("\n!! /odom berhenti datang - robot dihentikan")
                break
            xr, yr, tr = frame_target(odom["pose"], target)

            t_now = time.monotonic() - t_mulai

            if mode == "MASUK" and xr >= 0:          # sudah sampai / melewati target
                ok_y, ok_t = abs(yr) < TOL_POS, abs(tr) < TOL_THETA
                print("\n>> [%.2f s] Melewati target (xr %+.3f >= 0): |yr| %.3f < %.2f? %s,"
                      " |tr| %.1f < %.0f deg? %s, ulang %d/%d"
                      % (t_now, xr, abs(yr), TOL_POS, ok_y, abs(math.degrees(tr)),
                         math.degrees(TOL_THETA), ok_t, ulang, MAX_ULANG))
                if (ok_y and ok_t) or ulang >= MAX_ULANG:
                    break
                ulang += 1
                mode, arah = "ATUR", arah_atur(xr, yr, tr)
                print(">> Meleset -> ATUR (coba ulang ke-%d), arah %s"
                      % (ulang, "MAJU" if arah > 0 else "MUNDUR"))
            if mode == "ATUR" and xr <= -D_ATUR:
                mode = "MASUK"
                print("\n>> [%.2f s] xr %+.3f <= -D_ATUR %.2f -> MASUK" % (t_now, xr, -D_ATUR))

            if mode == "MASUK":
                v = batas(K_V * math.hypot(xr, yr), V_MIN, V_MAX)
                v, w, h = kejar(xr, yr, tr, xr + LD, v, +1)
            else:
                v, w, h = kejar(xr, yr, tr, xr - LD, 0.8 * V_MAX, arah)

            v_h = 0.85 * v_h + 0.15 * v                # akselerasi halus
            w_h = 0.85 * w_h + 0.15 * w
            w_h = batas(w_h, -abs(v_h) / R_MIN, abs(v_h) / R_MIN)   # mobil: tak belok saat diam
            phiL, phiR = kirim(v_h, w_h)
            if n % LOG_SETIAP == 0:
                px, py, pt = odom["pose"]
                print(" %6.2f %-5s | %+7.3f %+7.3f %+7.1f | %+7.3f %+7.3f %+7.1f |"
                      " %+6.2f %+6.2f %+6.2f %+6.2f | %+6.2f %+6.2f | %+6.2f %+6.2f | %+6.2f %+6.2f"
                      % (t_now, mode, px, py, math.degrees(pt), xr, yr, math.degrees(tr),
                         h["tx"], h["lx"], h["ly"], h["k"], v, w, v_h, w_h, phiL, phiR),
                      flush=True)
            n += 1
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
