"""Kontroler pose (x, y, theta) untuk robot beroda dengan batasan Ackermann.

Modul ini TIDAK bergantung pada CoppeliaSim maupun ROS, sehingga dipakai
bersama oleh:
  - tugas/pose_control_robot.py                      (robot JetRacer asli)
  - coppelia_mposeC-main/pose_control_ackermann.py   (simulasi P3DX)

STRATEGI ("parkir di sepanjang garis target")
---------------------------------------------
Semua dihitung di FRAME TARGET: sumbu x = arah hadap target, titik asal =
posisi target. Robot dianggap sampai kalau tiba di titik asal sambil
bergerak MAJU searah sumbu x, jadi orientasinya otomatis benar.

  (xr, yr, tr) = pose robot di frame target
  "garis target" = sumbu x (y = 0), robot harus datang dari x negatif.

  APPROACH   : pure pursuit MAJU ke titik (xr + Ld, 0) di garis target.
               Robot menyatu ke garis lalu lurus masuk ke target.
               Saat xr >= 0 (melewati target): cek galat.
                 galat kecil  -> DONE
                 galat besar  -> REPOSITION (coba lagi)
  REPOSITION : robot terlalu dekat / di depan target / salah arah.
               Pure pursuit ke titik (xr - Ld, 0) di garis target, maju ATAU
               mundur (dipilih sesuai titik itu di depan/belakang robot),
               sampai xr <= -d_approach. Lalu APPROACH lagi.

Kenapa tidak kontroler polar (Astolfi) biasa? Kontroler polar meminta belokan
makin tajam ketika robot makin dekat target. Mobil Ackermann punya radius
belok minimum, jadi robot hanya mengitari target tanpa pernah sampai (diuji:
gagal pada 30 dari 44 kasus). Pendekatan garis + reposisi ini tidak pernah
meminta belok lebih tajam dari r_min dan tidak pernah meminta putar di tempat.

Batasan Ackermann yang selalu dijaga:
  |v| >= v_min selama bergerak, |w| <= |v| / r_min, |w| <= w_max.
"""
import math

# Parameter kinematika P3-DX (sama di CoppeliaSim dan di firmware robot)
R_WHEEL = 0.0975   # jari-jari roda [m]
TRACK = 0.331      # jarak antar roda kiri-kanan [m]


def wrap(a):
    """Sudut ke rentang [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def wheels_from_twist(v, w):
    """(v [m/s], w [rad/s]) -> (phiL, phiR) kecepatan sudut roda P3-DX [rad/s]."""
    phi_r = (v + w * TRACK / 2.0) / R_WHEEL
    phi_l = (v - w * TRACK / 2.0) / R_WHEEL
    return phi_l, phi_r


def compose(base, rel):
    """Pose `rel` (dinyatakan di frame `base`) -> pose di frame dunia."""
    x, y, t = base
    dx, dy, dt = rel
    c, s = math.cos(t), math.sin(t)
    return (x + c * dx - s * dy, y + s * dx + c * dy, wrap(t + dt))


def relative(base, pose):
    """Pose dunia `pose` -> dinyatakan di frame `base` (kebalikan compose)."""
    x, y, t = base
    dx, dy = pose[0] - x, pose[1] - y
    c, s = math.cos(t), math.sin(t)
    return (c * dx + s * dy, -s * dx + c * dy, wrap(pose[2] - t))


def _clip(x, lo, hi):
    return max(lo, min(hi, x))


class PoseController(object):
    APPROACH = "APPROACH"
    REPOSITION = "REPOSITION"
    DONE = "DONE"

    def __init__(self,
                 v_max=0.25,        # kecepatan maksimum [m/s] (driver: 0.5)
                 v_min=0.08,        # kecepatan minimum saat bergerak [m/s]
                 k_v=0.5,           # perlambatan mendekati target: v = k_v * jarak
                 w_max=1.5,         # [rad/s] (driver: 2.0)
                 r_min=0.5,         # radius belok minimum [m] -> UKUR di robot!
                 lookahead=None,    # jarak lookahead pure pursuit [m]
                 d_approach=None,   # panjang lintasan lurus minimum sebelum target [m]
                 pos_tol=0.05,      # toleransi posisi [m]
                 head_tol=math.radians(10),
                 max_retry=3):
        self.v_max, self.v_min, self.k_v = v_max, v_min, k_v
        self.w_max, self.r_min = w_max, r_min
        self.lookahead = lookahead if lookahead is not None else max(0.3, 0.8 * r_min)
        self.d_approach = d_approach if d_approach is not None else 2.0 * r_min + self.lookahead
        self.pos_tol, self.head_tol = pos_tol, head_tol
        self.max_retry = max_retry
        self.goal = None
        self.state = self.DONE
        self.success = False
        self.retry = 0
        self.info = {}

    # ------------------------------------------------------------------
    def set_goal(self, goal):
        """goal = (x, y, theta) di frame yang sama dengan pose robot."""
        self.goal = tuple(goal)
        self.state = None            # ditentukan pada update() pertama
        self.retry = 0
        self.success = False
        self.direction = 1

    @property
    def done(self):
        return self.state == self.DONE

    def update(self, pose):
        """pose = (x, y, theta) robot. Mengembalikan (v, w) [m/s, rad/s]."""
        if self.goal is None or self.state == self.DONE:
            return 0.0, 0.0

        xr, yr, tr = relative(self.goal, pose)
        self.info = {"xr": xr, "yr": yr, "tr": tr,
                     "dist": math.hypot(xr, yr), "retry": self.retry}

        # Keadaan awal: cukup ruang & menghadap kira-kira ke target -> langsung
        if self.state is None:
            if xr <= -self.d_approach or (xr < -self.pos_tol and self._aligned_enough(xr, yr, tr)):
                self._enter(self.APPROACH)
            else:
                self._enter(self.REPOSITION, pose)

        if self.state == self.APPROACH and xr >= 0.0:
            if (abs(yr) < self.pos_tol and abs(tr) < self.head_tol) or self.retry >= self.max_retry:
                self.success = abs(yr) < self.pos_tol and abs(tr) < self.head_tol
                self._enter(self.DONE)
                self.info["state"] = self.state
                return 0.0, 0.0
            self.retry += 1
            self._enter(self.REPOSITION, pose)

        if self.state == self.REPOSITION and xr <= -self.d_approach:
            self._enter(self.APPROACH)

        self.info["state"] = self.state
        if self.state == self.APPROACH:
            v = _clip(self.k_v * math.hypot(xr, yr), self.v_min, self.v_max)
            return self._pursuit(xr, yr, tr, xr + self.lookahead, v, +1)
        else:
            # Pilih maju/mundur: ke arah titik tujuan berada (dengan histeresis)
            tx = xr - self.lookahead
            ang = math.atan2(-yr, tx - xr)              # arah ke titik, frame target
            a_fwd = wrap(ang - tr)
            if self.direction == 1 and abs(a_fwd) > math.radians(110):
                self.direction = -1
            elif self.direction == -1 and abs(a_fwd) < math.radians(70):
                self.direction = 1
            return self._pursuit(xr, yr, tr, tx, 0.8 * self.v_max, self.direction)

    # ------------------------------------------------------------------
    def _aligned_enough(self, xr, yr, tr):
        """Bisa langsung masuk lewat APPROACH tanpa reposisi?"""
        return (-xr >= 1.2 * self.lookahead and abs(tr) < math.radians(45)
                and abs(yr) < 0.5 * (-xr))

    def _enter(self, state, pose=None):
        self.state = state
        if state == self.REPOSITION and pose is not None:
            xr, yr, tr = relative(self.goal, pose)
            ang = math.atan2(-yr, -self.lookahead)
            self.direction = 1 if abs(wrap(ang - tr)) <= math.pi / 2 else -1
        elif state == self.APPROACH:
            self.direction = 1

    def _pursuit(self, xr, yr, tr, tx, speed, direction):
        """Pure pursuit ke titik (tx, 0) di frame target. direction +1 maju / -1 mundur."""
        th_v = tr if direction == 1 else wrap(tr + math.pi)   # "depan" virtual
        dx, dy = tx - xr, 0.0 - yr
        c, s = math.cos(th_v), math.sin(th_v)
        lx, ly = c * dx + s * dy, -s * dx + c * dy             # titik di frame robot virtual
        L2 = lx * lx + ly * ly
        k_max = 1.0 / self.r_min
        if lx <= 0.0:                                          # titik di belakang: belok penuh
            kappa = k_max if ly >= 0.0 else -k_max
        else:
            kappa = _clip(2.0 * ly / L2, -k_max, k_max)
        w = _clip(speed * kappa, -self.w_max, self.w_max)
        self.info.update(dir=direction, kappa=kappa)
        return direction * speed, w
