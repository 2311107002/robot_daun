"""
SIMULATOR 2D — menguji logika robot (behavior, kamera pan-tilt, gerak) TANPA hardware dan TANPA YOLO.

Dunia berisi daun, mark, kursi, dan orang yang lewat. Deteksi YOLO diganti deteksi sintetis hasil
proyeksi kamera (dengan noise & deteksi yang kadang gagal). Logika yang diuji adalah file yang SAMA
dengan yang berjalan di robot: behavior.py, camera_ctrl.py, motion.py, geometry.py, config.py.

  python sim.py                         # simulasi 300 detik, simpan video sim.mp4
  python sim.py --durasi 600 --seed 3 --out sim2.mp4
  python sim.py --tanpa-video           # hanya ringkasan (cepat, untuk mencoba-coba parameter)
  python sim.py --kendali P --fps 2 --motor-kanan 0.9   # uji pengendali P, 2 FPS, motor kanan 10% lebih lemah
  python -m kendali.bandingkan_sim      # bandingkan P / PI / PID di banyak skenario
"""
import argparse
import math
import random

import cv2
import numpy as np

import config as C
from kendali import metrik
from behavior import Brain
from camera_ctrl import PanTiltController
from geometry import CameraModel, Odometry, to_targets
from hardware import DummyHW
from motion import Motion

CAM_OFF = 5.0          # kamera 5 cm di depan titik tengah roda
ARENA = (400, 300)     # cm


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


class World:
    def __init__(self, seed, n_daun, v_err, w_err, motor_kanan=1.0):
        rnd = random.Random(seed)
        self.mark = (340.0, 240.0)
        self.chair = (200.0, 150.0, 40.0)           # x, y, sisi
        self.robot = [60.0, 60.0, 45.0]             # x, y, heading (deg, searah jarum jam dari utara)
        self.v_err, self.w_err = v_err, w_err       # robot asli sedikit beda dari kalibrasi
        self.motor_kanan = motor_kanan              # <1: motor kanan lebih lemah dari kiri (robot asli hampir selalu begitu)
        self.leaves = []
        while len(self.leaves) < n_daun:
            p = (rnd.uniform(20, ARENA[0] - 20), rnd.uniform(20, ARENA[1] - 20))
            if math.dist(p, self.mark) > 70 and math.dist(p, self.chair[:2]) > 45 and math.dist(p, self.robot[:2]) > 40:
                self.leaves.append({"p": list(p), "carried": False, "r": rnd.uniform(4, 6)})
        self.person = None
        self._spawn = None
        self.collisions = 0
        self.contacts = 0
        self._in_collision = False
        self.rnd = rnd

    # ---- skenario orang: t=30 s muncul ±90 cm di depan robot, diam 8 s, lalu berjalan menyamping keluar
    #      t=140..200 s berjalan bolak-balik di x=250
    def person_at(self, t, v=0.0):
        if t >= 30 and self._spawn is None and v > 5:      # muncul saat robot sedang maju
            x, y, th = self.robot
            a = math.radians(th)
            self._spawn = (x + 90 * math.sin(a), y + 90 * math.cos(a), th, t)
        if self._spawn is not None and t - self._spawn[3] < 15:
            sx, sy, th, t0 = self._spawn
            k = max(0.0, t - t0 - 8) * 25                  # diam 8 s, lalu jalan ke samping 25 cm/s
            a = math.radians(th + 90)
            return (sx + k * math.sin(a), sy + k * math.cos(a))
        if 140 <= t <= 200:
            ph = (t - 140) / 30.0
            return (250.0, 30 + 240 * (ph if ph <= 1 else 2 - ph))
        return None

    def cam_pose(self):
        x, y, th = self.robot
        a = math.radians(th)
        return x + CAM_OFF * math.sin(a), y + CAM_OFF * math.cos(a), th

    def to_robot(self, px, py):
        """titik dunia -> (lateral kanan, depan) relatif titik tengah robot"""
        x, y, th = self.robot
        a = math.radians(th)
        dx, dy = px - x, py - y
        return dx * math.cos(a) - dy * math.sin(a), dx * math.sin(a) + dy * math.cos(a)

    def step(self, cmd, dt, t):
        l, r = cmd
        r = r * self.motor_kanan
        v = (l + r) / 2 * (C.KECEPATAN_CM_S / C.SPEED_MAJU) * self.v_err
        w = (l - r) / 2 * (C.PUTAR_DERAJAT_S / C.SPEED_PUTAR) * self.w_err
        x, y, th = self.robot
        carried = [lf for lf in self.leaves if lf["carried"]]
        rel = [self.to_robot(*lf["p"]) for lf in carried]
        th += w * dt
        a = math.radians(th)
        nx, ny = x + v * dt * math.sin(a), y + v * dt * math.cos(a)
        nx, ny = min(max(nx, 12), ARENA[0] - 12), min(max(ny, 12), ARENA[1] - 12)
        self.robot = [nx, ny, th]
        if v < -0.5:                       # mundur -> daun di rake tertinggal
            for lf in carried:
                lf["carried"] = False
        else:
            for lf, (la, fw) in zip(carried, rel):
                fw = max(fw, 17.0) if v > 0.5 else fw
                lf["p"] = [nx + fw * math.sin(a) + la * math.cos(a), ny + fw * math.cos(a) - la * math.sin(a)]
        # daun masuk rake: di depan robot (ujung rake 17 cm dari titik tengah), selebar rake
        if v > 0.5:
            for lf in self.leaves:
                if not lf["carried"]:
                    la, fw = self.to_robot(*lf["p"])
                    if 8 < fw < 19 and abs(la) < C.RAKE_LEBAR_CM / 2:
                        lf["carried"] = True
        # tabrakan dengan kursi / orang
        hit = False
        cx, cy, s = self.chair
        qx, qy = min(max(nx, cx - s / 2), cx + s / 2), min(max(ny, cy - s / 2), cy + s / 2)
        if math.hypot(nx - qx, ny - qy) < 14:       # badan robot ~ lingkaran r=14 cm
            hit = True
        self.person = self.person_at(t, v)
        if self.person and math.dist(self.person, (nx, ny)) < 25:
            hit = True
        if hit and not self._in_collision:
            if v > 0.5:
                self.collisions += 1          # menabrak saat maju (seharusnya dicegah kamera)
            else:
                self.contacts += 1            # tersenggol saat diam/mundur (orang menabrak robot / di belakang)
        self._in_collision = hit

    # ---- deteksi sintetis
    def detect(self, cam: CameraModel, pan, tilt):
        cx, cy, th = self.cam_pose()
        a = math.radians(th)
        H = cam.h

        def rel(px, py):  # dunia -> koordinat kamera (X kanan, Z depan)
            dx, dy = px - cx, py - cy
            return dx * math.cos(a) - dy * math.sin(a), dx * math.sin(a) + dy * math.cos(a)

        def box_of(pts, need=None):
            uv = uv_all = [cam.project(X, Y, Z, pan, tilt) for X, Y, Z in pts]
            if need is not None and any(uv[i] is None for i in need):
                return None                          # titik kontak tanah harus terproyeksi
            uv = [p for p in uv if p is not None]
            if len(uv) < 2 or (need is None and len(uv) < len(pts)):
                return None
            us, vs = [p[0] for p in uv], [p[1] for p in uv]
            x1, x2, y1, y2 = max(min(us), 0), min(max(us), cam.W - 1), max(min(vs), 0), min(max(vs), cam.H - 1)
            uc, vc = (min(us) + max(us)) / 2, (min(vs) + max(vs)) / 2
            if x2 - x1 < 3 or y2 - y1 < 3:          # boleh terlihat sebagian (terpotong tepi gambar)
                return None
            if need is not None:                     # objek berdiri: kaki/dasar harus tampak di gambar
                g = [uv_all[i] for i in need]
                if not (any(0 <= p[1] < cam.H for p in g) and max(p[0] for p in g) > 0 and min(p[0] for p in g) < cam.W):
                    return None
            elif (x2 - x1) < 0.3 * (max(us) - min(us)) and not (0 <= uc < cam.W and 0 <= vc < cam.H):
                return None                          # hanya secuil yang terlihat -> anggap tidak terdeteksi
            n = lambda: self.rnd.gauss(0, 2)
            return [x1 + n(), y1 + n(), x2 + n(), y2 + n()]

        def upright(px, py, w, h):
            X, Z = rel(px, py)
            d = math.hypot(X, Z) or 1
            ox, oz = -Z / d * w / 2, X / d * w / 2           # tegak lurus arah pandang
            # sisi kiri & kanan, dari tanah sampai puncak (bagian di luar pandangan otomatis terbuang)
            return [(X + sx * ox, H - h * k / 8, Z + sx * oz) for k in range(9) for sx in (-1, 1)]

        dets = []
        for lf in self.leaves:
            X, Z = rel(*lf["p"])
            r = lf["r"]
            b = box_of([(X - r, H, Z), (X + r, H, Z), (X, H, Z - r), (X, H, Z + r)])
            if b and (b[3] - b[1]) >= 5 and self.rnd.random() < (0.85 if Z < 150 else 0.4):
                dets.append({"label": "daun", "detail": "daun", "conf": 0.7, "box": b})
        b = box_of(upright(*self.mark, 7, 25), need=(0, 1))
        if b and self.rnd.random() < 0.95:
            dets.append({"label": "mark", "detail": "mark", "conf": 0.9, "box": b})
        cx_, cy_, s = self.chair
        b = box_of(upright(cx_, cy_, s, 80), need=(0, 1))
        if b and self.rnd.random() < 0.85:
            dets.append({"label": "Object", "detail": "chair", "conf": 0.8, "box": b})
        if self.person:
            b = box_of(upright(*self.person, 40, 165), need=(0, 1))
            if b and self.rnd.random() < 0.9:
                dets.append({"label": "Manusia", "detail": "person", "conf": 0.85, "box": b})
        return dets

    def dumped(self):
        return sum(1 for lf in self.leaves if not lf["carried"] and math.dist(lf["p"], self.mark) < 45)


# ----------------------------------------------------------------- gambar
S = 2  # px per cm


def render(world, brain, ctrl, motion, cam, dets, t, odo_start):
    W0, H0 = ARENA[0] * S, ARENA[1] * S
    img = np.full((H0, W0 + 340, 3), 245, np.uint8)
    P = lambda x, y: (int(x * S), int(H0 - y * S))
    for gx in range(0, ARENA[0] + 1, 50):
        cv2.line(img, P(gx, 0), P(gx, ARENA[1]), (225, 225, 225), 1)
    for gy in range(0, ARENA[1] + 1, 50):
        cv2.line(img, P(0, gy), P(ARENA[0], gy), (225, 225, 225), 1)
    cv2.circle(img, P(*world.mark), int(45 * S), (210, 210, 255), 1, cv2.LINE_AA)
    cv2.circle(img, P(*world.mark), 7, (0, 0, 220), -1, cv2.LINE_AA)
    cx, cy, s = world.chair
    cv2.rectangle(img, P(cx - s / 2, cy - s / 2), P(cx + s / 2, cy + s / 2), (120, 120, 120), -1)
    if world.person:
        cv2.circle(img, P(*world.person), int(20 * S), (200, 0, 200), -1, cv2.LINE_AA)
    for lf in world.leaves:
        col = (0, 200, 255) if lf["carried"] else ((30, 90, 140) if math.dist(lf["p"], world.mark) < 45 else (40, 170, 40))
        cv2.circle(img, P(*lf["p"]), int(lf["r"] * S), col, -1, cv2.LINE_AA)
    # FOV kamera
    x, y, th = world.robot
    camx, camy, _ = world.cam_pose()
    for sgn in (-1, 1):
        ang = math.radians(th + ctrl.pan + sgn * cam.hfov / 2)
        cv2.line(img, P(camx, camy), P(camx + 160 * math.sin(ang), camy + 160 * math.cos(ang)), (180, 180, 0), 1, cv2.LINE_AA)
    # robot
    a = math.radians(th)
    fw, rt = np.array([math.sin(a), math.cos(a)]), np.array([math.cos(a), -math.sin(a)])
    c = np.array([x, y])
    body = [c + fw * f + rt * r for f, r in [(10, -11), (10, 11), (-12, 11), (-12, -11)]]
    cv2.fillPoly(img, [np.array([P(*p) for p in body])], (70, 70, 70), cv2.LINE_AA)
    r1, r2 = c + fw * 17 - rt * 10, c + fw * 17 + rt * 10
    cv2.line(img, P(*r1), P(*r2), (0, 140, 255), 3, cv2.LINE_AA)
    # perkiraan odometri (garis putus): posisi mark yang diingat robot
    if brain.mark_world is not None:
        ox, oy, oth = odo_start
        oa = math.radians(oth)
        mx, my = brain.mark_world
        wx = ox + mx * math.cos(oa) + my * math.sin(oa)
        wy = oy - mx * math.sin(oa) + my * math.cos(oa)
        cv2.drawMarker(img, P(wx, wy), (0, 0, 255), cv2.MARKER_TILTED_CROSS, 14, 2)
    txt = [f"t = {t:5.1f} s", f"state: {brain.state}", f"daun di rake: {brain.daun_count}/{C.DAUN_PER_TRIP}",
           f"daun di mark: {world.dumped()}/{len(world.leaves)}", f"tabrakan saat maju: {world.collisions}",
           f"pan {ctrl.pan:+.0f}  tilt {ctrl.tilt:+.0f}", f"motor {motion.command}"]
    img[:, W0:] = 245                 # bersihkan area panel (objek di tepi arena tidak menimpa panel)
    cv2.line(img, (W0, 0), (W0, H0), (150, 150, 150), 1)
    # panel kamera (sintetis)
    px0 = W0 + 10
    view = np.full((cam.H, cam.W, 3), 200, np.uint8)
    hor = cam.project(0, 0, 1e4, 0, ctrl.tilt)
    if hor:
        cv2.rectangle(view, (0, 0), (cam.W, int(max(0, min(cam.H, hor[1])))), (235, 220, 200), -1)
    for d in dets:
        x1, y1, x2, y2 = map(int, d["box"])
        col = {"daun": (40, 170, 40), "mark": (0, 0, 220), "Object": (0, 140, 255), "Manusia": (200, 0, 200)}[d["label"]]
        cv2.rectangle(view, (x1, y1), (x2, y2), col, 3)
        cv2.putText(view, d["label"], (x1, max(15, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.8, col, 2)
    view = cv2.resize(view, (320, 240))
    img[10:250, px0:px0 + 320] = view
    cv2.rectangle(img, (px0, 10), (px0 + 320, 250), (0, 0, 0), 1)
    cv2.putText(img, "kamera (deteksi sintetis)", (px0, 268), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1, cv2.LINE_AA)
    for i, s_ in enumerate(txt):
        cv2.putText(img, s_, (px0, 292 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
    for i, (te, msg) in enumerate(brain.events[-5:]):
        cv2.putText(img, f"{te:5.1f} {msg}"[:46], (px0, 470 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (60, 60, 60), 1, cv2.LINE_AA)
    cv2.putText(img, "hijau=daun  kuning=di rake  coklat=sudah di mark  merah=mark  x=ingatan posisi mark",
                (8, H0 - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (90, 90, 90), 1, cv2.LINE_AA)
    return img


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--durasi", type=float, default=300)
    ap.add_argument("--fps", type=float, default=4, help="FPS deteksi yang disimulasikan (Pi 3: ~3-6)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--daun", type=int, default=9)
    ap.add_argument("--out", default="sim.mp4")
    ap.add_argument("--tanpa-video", action="store_true")
    ap.add_argument("--kendali", choices=["P", "PI", "PID"], default=None, help="ganti KENDALI_MODE di config.py")
    ap.add_argument("--motor-kanan", type=float, default=1.0, help="kekuatan motor kanan relatif kiri (mis. 0.9)")
    ap.add_argument("--diam", action="store_true", help="tanpa ringkasan di layar (dipakai bandingkan_sim)")
    a = ap.parse_args(argv)
    if a.kendali:
        C.KENDALI_MODE = a.kendali
    import builtins
    _print = builtins.print
    if a.diam:
        builtins.print = lambda *x, **k: None

    random.seed(a.seed)
    clock = Clock()
    world = World(a.seed, a.daun, v_err=0.9, w_err=1.1, motor_kanan=a.motor_kanan)
    cam = CameraModel(C.FRAME_W, C.FRAME_H, C.CAM_DFOV_DEG, C.CAM_TINGGI_CM)
    odo = Odometry(C.SPEED_MAJU, C.KECEPATAN_CM_S, C.SPEED_PUTAR, C.PUTAR_DERAJAT_S)
    hw = DummyHW()
    motion = Motion(hw, odo, clock)
    ctrl = PanTiltController()
    brain = Brain(ctrl, motion, odo, clock)
    odo_start = (world.robot[0], world.robot[1], world.robot[2])
    writer = None
    dt_frame, last_th, dets = 1.0 / a.fps, 0.0, []
    trips, log_kendali = [], []
    while clock.t < a.durasi:
        dets = world.detect(cam, ctrl.pan, ctrl.tilt)
        targets = to_targets(dets, cam, ctrl.pan, ctrl.tilt)
        prev_state = brain.state
        brain.update(targets)
        if brain.kendali_terakhir:
            log_kendali.append(dict(brain.kendali_terakhir, t=clock.t))
        if prev_state == "BUANG" and brain.state != "BUANG":
            trips.append(clock.t)
        _, _, th = odo.pose(clock.t)
        ctrl.update(brain.lock_target, th - last_th)
        last_th = th
        if not a.tanpa_video:
            img = render(world, brain, ctrl, motion, cam, dets, clock.t, odo_start)
            if writer is None:
                writer = cv2.VideoWriter(a.out, cv2.VideoWriter_fourcc(*"mp4v"), a.fps * 2, (img.shape[1], img.shape[0]))
            writer.write(img)
        t_end = clock.t + dt_frame
        while clock.t < t_end - 1e-9:
            motion.tick(clock.t)
            world.step(motion.command, 0.01, clock.t)
            clock.t += 0.01
    if writer:
        writer.release()
    if a.diam:
        builtins.print = _print
    m = metrik.hitung(log_kendali)
    if not a.diam:
        print("\n===== RINGKASAN SIMULASI =====")
        print(f"durasi {a.durasi:.0f} s | daun terkumpul di mark: {world.dumped()}/{len(world.leaves)} | "
              f"perjalanan buang: {len(trips)} | tabrakan saat maju: {world.collisions} | "
              f"tersenggol saat diam/mundur: {world.contacts}")
        print(f"\nKinerja kendali arah ({C.KENDALI_MODE}, {a.fps:g} FPS, motor kanan x{a.motor_kanan:g}):")
        print(metrik.tabel([(C.KENDALI_MODE, m)]))
    return {"daun": world.dumped(), "total_daun": len(world.leaves), "trips": len(trips),
            "tabrakan": world.collisions, "kendali": m, "log_kendali": log_kendali, "world": world, "brain": brain}


if __name__ == "__main__":
    main()
