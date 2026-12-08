"""Pose control untuk robot JetRacer asli (mode P3-DX).

Kontrolnya ada di pose_controller.py (dipakai bersama dengan versi simulasi
coppelia_mposeC-main/pose_control_sim.py). File ini hanya berisi:
  baca_pose()  -> dari topik /odom
  kirim_roda() -> p3dx.setWheelVel (kit: urutan [kiri, kanan])

Jalankan (dari folder kit, di Linux):
    ./ros.sh python3 /workspace/tugas/pose_control_robot.py

Ketik target "x y theta" (meter, meter, derajat) RELATIF terhadap pose robot
saat program dimulai: x = depan, y = kiri, theta + = berlawanan jarum jam.
Ctrl-C saat robot bergerak = batalkan target.  q = keluar.

!! Percobaan pertama: ANGKAT RODA dari lantai.
!! Siapkan ruang kosong ~1.5 m di sekitar target (robot bisa mundur/memutar).
"""
import math
import sys
import time

import p3dx
from nav_msgs.msg import Odometry

from pose_controller import PoseController, compose, relative, wheels_from_twist, wrap

PERIODE = 0.02          # 50 Hz
HALUS = 0.15            # filter akselerasi: v = (1-HALUS)*v_lama + HALUS*v_baru
ODOM_BASI = 0.5         # [s] odom lebih tua dari ini -> robot dihentikan

# ---------------- Khusus robot asli ----------------
clientID = p3dx.connect()
motorHandle = p3dx.getMotorHandle(clientID)

odom = {"pose": None, "t": 0.0}


def on_odom(msg):
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    odom["pose"] = (p.x, p.y, yaw)
    odom["t"] = time.monotonic()


clientID.node.create_subscription(Odometry, "/odom", on_odom, 10)

t = time.monotonic()
while odom["pose"] is None and time.monotonic() - t < 5.0:
    time.sleep(0.05)
if odom["pose"] is None:
    sys.exit("Tidak ada data /odom — robot menyala? ROBOT_IP benar?")


def baca_pose():
    """(x, y, theta) di frame odom, atau None kalau data basi."""
    if time.monotonic() - odom["t"] > ODOM_BASI:
        return None
    return odom["pose"]


def kirim_roda(phi_kiri, phi_kanan):
    p3dx.setWheelVel(clientID, motorHandle, [phi_kiri, phi_kanan])   # kit: [kiri, kanan]


# ---------------- Program utama (sama dengan versi simulasi) ----------------
ctrl = PoseController()
pose_awal = baca_pose()
print("Pose awal (odom): x %.2f y %.2f theta %.0f deg"
      % (pose_awal[0], pose_awal[1], math.degrees(pose_awal[2])))

while True:
    kirim_roda(0.0, 0.0)
    try:
        teks = input('\nTarget "x y theta(derajat)" relatif pose awal, q = keluar: ').strip()
    except (KeyboardInterrupt, EOFError):
        break
    if teks.lower() == "q":
        break
    try:
        x, y, th = [float(s) for s in teks.split()]
    except ValueError:
        print("Format salah. Contoh: 1 0.5 90")
        continue

    target = compose(pose_awal, (x, y, math.radians(th)))
    ctrl.set_goal(target)
    v_h = w_h = 0.0
    try:
        while not ctrl.done:
            pose = baca_pose()
            if pose is None:
                kirim_roda(0.0, 0.0)
                print("\n!! /odom berhenti datang — robot dihentikan")
                break
            v, w = ctrl.update(pose)
            v_h = (1 - HALUS) * v_h + HALUS * v
            w_h = (1 - HALUS) * w_h + HALUS * w
            w_lim = abs(v_h) / ctrl.r_min                # mobil: tidak belok saat diam
            w_h = max(-w_lim, min(w_lim, w_h))
            kirim_roda(*wheels_from_twist(v_h, w_h))
            i = ctrl.info
            print("\r%-10s jarak %.2f m | err theta %+6.1f deg | v %+.2f w %+.2f   "
                  % (i.get("state"), i.get("dist", 0), math.degrees(-i.get("tr", 0)), v_h, w_h),
                  end="", flush=True)
            time.sleep(PERIODE)
    except KeyboardInterrupt:
        print("\nDibatalkan.")

    kirim_roda(0.0, 0.0)
    time.sleep(0.3)
    akhir = relative(target, odom["pose"])
    print("\n%s: err posisi %.3f m, err theta %+.1f deg, coba ulang %d"
          % ("BERHASIL" if ctrl.success else "SELESAI", math.hypot(akhir[0], akhir[1]),
             math.degrees(wrap(-akhir[2])), ctrl.retry))

p3dx.disconnect(clientID)
print("Program selesai")
