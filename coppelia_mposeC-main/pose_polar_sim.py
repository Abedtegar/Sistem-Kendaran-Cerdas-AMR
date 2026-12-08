"""Pose control polar untuk P3DX di CoppeliaSim, dengan batasan mobil (Ackermann).
`
Bagian KONTROL di file ini sama persis dengan`
jetracer-kit-mahasiswa-main/tugas/pose_polar_robot.py (robot asli).
Yang berbeda hanya baca_pose() dan kirim_roda().

Jalankan:  .venv\\Scripts\\python.exe pose_polar_sim.py   (simulasi harus sudah Play)
Ketik target "x y theta" (meter, meter, derajat) relatif terhadap posisi awal robot.
Ctrl-C saat robot bergerak = batalkan target.  q = keluar.
"""
import sys
import time
import numpy as np
import sim
import m_p3dx as p3dx

# ---------------- Parameter ----------------
KRHO, KALPHA, KBETA = 0.5, 1.5, -0.6   # gain kontrol polar
V_MAX = 0.25    # kecepatan maju maksimum [m/s]
V_MIN = 0.05    # kecepatan minimum, supaya mobil tetap bisa belok [m/s]
R_MIN = 0.5     # radius belok minimum mobil [m]
TOL = 0.05      # target tercapai kalau jarak < TOL [m]
r = 0.0975      # jari-jari roda [m]
L = 0.331       # jarak antar roda [m]


# ---------------- Kontrol (sama dengan versi robot) ----------------
def wrap(a):
    """Batasi sudut ke [-pi, pi]."""
    return (a + np.pi) % (2 * np.pi) - np.pi


def kontrol_polar(pose, target, arah):
    """pose, target = [x, y, theta]. arah = +1 maju, -1 mundur. Hasil: v, w, rho."""
    dx = target[0] - pose[0]
    dy = target[1] - pose[1]
    rho = np.hypot(dx, dy)
    phi = np.arctan2(dy, dx)

    theta, theta_g = pose[2], target[2]
    if arah < 0:                      # mundur = maju dengan badan dibalik 180 derajat
        theta += np.pi
        theta_g += np.pi

    alpha = wrap(phi - theta)         # sudut ke arah target
    beta = wrap(theta_g - phi)        # beda arah akhir yang diinginkan

    v = arah * KRHO * rho
    w = KALPHA * alpha + KBETA * beta

    # Batasan mobil: kecepatan dibatasi, dan tidak bisa belok lebih tajam dari R_MIN
    v = arah * np.clip(abs(v), V_MIN, V_MAX)
    w = np.clip(w, -abs(v) / R_MIN, abs(v) / R_MIN)
    return v, w, rho


def ke_roda(v, w):
    """Kinematika balik differential drive: (v, w) -> kecepatan sudut roda kiri, kanan [rad/s]."""
    phi_kanan = (v + w * L / 2) / r
    phi_kiri = (v - w * L / 2) / r
    return phi_kiri, phi_kanan


# ---------------- Khusus CoppeliaSim ----------------
sim.simxFinish(-1)
clientID = sim.simxStart('127.0.0.1', 1998, True, True, 5000, 5)
if clientID == -1:
    sys.exit('Gagal tersambung ke CoppeliaSim (sudah Play? port 1998?)')
print('Tersambung ke CoppeliaSim')

robotHandle = p3dx.getPositionHandle(clientID)
motorHandle = p3dx.getMotorHandle(clientID)


def baca_pose():
    return p3dx.getPosition(clientID, robotHandle)        # [x, y, theta]


def kirim_roda(phi_kiri, phi_kanan):
    p3dx.setWheelVel(clientID, motorHandle, [phi_kanan, phi_kiri])   # m_p3dx: [kanan, kiri]


# ---------------- Program utama ----------------
pose_awal = baca_pose()
x0, y0, t0 = pose_awal

while True:
    kirim_roda(0.0, 0.0)
    try:
        teks = input('\nTarget "x y theta(derajat)" relatif posisi awal, q = keluar: ').strip()
    except (KeyboardInterrupt, EOFError):
        break
    if teks == 'q':
        break
    try:
        x, y, th = [float(s) for s in teks.split()]
    except ValueError:
        print('Format salah. Contoh: 1 0.5 90')
        continue

    # Target relatif posisi awal -> koordinat dunia
    target = [x0 + np.cos(t0) * x - np.sin(t0) * y,
              y0 + np.sin(t0) * x + np.cos(t0) * y,
              wrap(t0 + np.radians(th))]

    # Maju atau mundur? Ditentukan sekali di awal: mundur kalau target di belakang robot
    pose = baca_pose()
    alpha = wrap(np.arctan2(target[1] - pose[1], target[0] - pose[0]) - pose[2])
    arah = -1 if abs(alpha) > np.pi / 2 else 1
    print('Bergerak', 'MAJU' if arah > 0 else 'MUNDUR', '(Ctrl-C = batal)')

    v_halus, w_halus = 0.0, 0.0
    try:
        while True:
            pose = baca_pose()
            v, w, rho = kontrol_polar(pose, target, arah)
            if rho < TOL:
                break
            v_halus = 0.85 * v_halus + 0.15 * v      # akselerasi halus
            w_halus = 0.85 * w_halus + 0.15 * w
            kirim_roda(*ke_roda(v_halus, w_halus))
            e_th = np.degrees(wrap(target[2] - pose[2]))
            print('\rrho %.3f m | error theta %+6.1f deg | v %+.2f w %+.2f   '
                  % (rho, e_th, v_halus, w_halus), end='', flush=True)
            time.sleep(0.02)
    except KeyboardInterrupt:
        print('\nDibatalkan.')

    kirim_roda(0.0, 0.0)
    pose = baca_pose()
    rho = np.hypot(target[0] - pose[0], target[1] - pose[1])
    print('\nSelesai: error posisi %.3f m, error theta %+.1f deg'
          % (rho, np.degrees(wrap(target[2] - pose[2]))))

kirim_roda(0.0, 0.0)
sim.simxFinish(clientID)
print('Program selesai')
