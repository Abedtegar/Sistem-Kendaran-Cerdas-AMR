"""Pose control untuk P3DX di CoppeliaSim, dengan batasan mobil (Ackermann).

Kontrolnya ada di jetracer-kit-mahasiswa-main/tugas/pose_controller.py, file
yang SAMA dengan yang dipakai robot asli (tugas/pose_control_robot.py).
File ini hanya berisi:
  baca_pose()  -> dari simulator (objek /PioneerP3DX)
  kirim_roda() -> m_p3dx.setWheelVel (Coppelia: urutan [kanan, kiri])

Jalankan (simulasi sudah Play, remote API port 1998):
    .venv\\Scripts\\python.exe pose_control_sim.py

Ketik target "x y theta" (meter, meter, derajat) RELATIF terhadap pose robot
saat program dimulai: x = depan, y = kiri, theta + = berlawanan jarum jam.
Ctrl-C saat robot bergerak = batalkan target.  q = keluar.
"""
import math
import os
import sys
import time

import sim
import m_p3dx as p3dx

_KIT = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                    "..", "jetracer-kit-mahasiswa-main", "tugas")
sys.path.insert(0, os.path.normpath(_KIT))
try:
    from pose_controller import PoseController, compose, relative, wheels_from_twist, wrap
except ImportError:
    sys.exit("pose_controller.py tidak ditemukan di %s" % os.path.normpath(_KIT))

PERIODE = 0.02          # 50 Hz
HALUS = 0.15            # filter akselerasi: v = (1-HALUS)*v_lama + HALUS*v_baru

# ---------------- Khusus CoppeliaSim ----------------
sim.simxFinish(-1)
clientID = sim.simxStart("127.0.0.1", 1998, True, True, 5000, 5)
if clientID == -1:
    sys.exit("Gagal tersambung ke CoppeliaSim (sudah Play? port 1998?)")
print("Tersambung ke CoppeliaSim")

robotHandle = p3dx.getPositionHandle(clientID)
motorHandle = p3dx.getMotorHandle(clientID)


def baca_pose():
    x, y, th = p3dx.getPosition(clientID, robotHandle)
    return (float(x), float(y), float(th))


def kirim_roda(phi_kiri, phi_kanan):
    p3dx.setWheelVel(clientID, motorHandle, [phi_kanan, phi_kiri])   # m_p3dx: [kanan, kiri]


# ---------------- Program utama (sama dengan versi robot) ----------------
ctrl = PoseController()
pose_awal = baca_pose()
print("Pose awal (dunia): x %.2f y %.2f theta %.0f deg"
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
    akhir = relative(target, baca_pose())
    print("\n%s: err posisi %.3f m, err theta %+.1f deg, coba ulang %d"
          % ("BERHASIL" if ctrl.success else "SELESAI", math.hypot(akhir[0], akhir[1]),
             math.degrees(wrap(-akhir[2])), ctrl.retry))

kirim_roda(0.0, 0.0)
sim.simxFinish(clientID)
print("Program selesai")
