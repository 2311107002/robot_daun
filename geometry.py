"""
Geometri kamera pan-tilt: mengubah box deteksi (piksel) menjadi arah (derajat) dan jarak (cm) di tanah.

Prinsip: kamera berada setinggi CAM_TINGGI_CM. Dengan sudut pan/tilt yang diketahui, sinar dari
titik kontak objek dengan tanah (bawah box) dipotongkan dengan bidang tanah -> posisi objek
(lateral, depan) relatif terhadap kamera. Jadi jarak tetap benar walaupun kamera menunduk/menoleh.
"""
import math
import threading
from dataclasses import dataclass, field


class CameraModel:
    def __init__(self, W, H, dfov_deg, tinggi_cm):
        self.W, self.H, self.h = W, H, tinggi_cm
        self.f = (math.hypot(W, H) / 2) / math.tan(math.radians(dfov_deg / 2))   # focal length (px)
        self.hfov = math.degrees(2 * math.atan(W / 2 / self.f))
        self.vfov = math.degrees(2 * math.atan(H / 2 / self.f))

    def ray(self, u, v, pan, tilt):
        """Arah sinar piksel (u,v) di koordinat badan robot: X kanan, Y bawah, Z depan."""
        x, y, z = (u - self.W / 2) / self.f, (v - self.H / 2) / self.f, 1.0
        t, p = math.radians(tilt), math.radians(pan)
        Y = y * math.cos(t) + z * math.sin(t)
        Z = -y * math.sin(t) + z * math.cos(t)
        X = x
        return X * math.cos(p) + Z * math.sin(p), Y, -X * math.sin(p) + Z * math.cos(p)

    def ground(self, u, v, pan, tilt):
        """(lateral_kanan_cm, depan_cm) titik tanah di piksel (u,v), atau None jika di atas horizon."""
        X, Y, Z = self.ray(u, v, pan, tilt)
        if Y <= 0.02:
            return None
        k = self.h / Y
        return X * k, Z * k

    def project(self, X, Y, Z, pan, tilt):
        """Kebalikan ray(): titik 3D (relatif kamera, X kanan, Y bawah, Z depan) -> piksel (u,v) atau None."""
        t, p = math.radians(tilt), math.radians(pan)
        x = X * math.cos(p) - Z * math.sin(p)
        z = X * math.sin(p) + Z * math.cos(p)
        y = Y * math.cos(t) - z * math.sin(t)
        z = Y * math.sin(t) + z * math.cos(t)
        if z <= 1e-3:
            return None
        return self.W / 2 + self.f * x / z, self.H / 2 + self.f * y / z


@dataclass
class Target:
    label: str
    conf: float
    box: tuple
    detail: str = ""
    bearing: float = 0.0     # derajat relatif arah depan badan robot (+ kanan)
    dist: float = math.inf   # cm dari kamera (mendatar)
    lat: float = 0.0         # cm ke kanan
    lat_lo: float = 0.0      # tepi kiri & kanan objek (cm, lateral) — untuk cek jalur
    lat_hi: float = 0.0
    fwd: float = math.inf    # cm ke depan
    ax: float = 0.0          # derajat: posisi target terhadap tengah gambar (untuk kamera tracking)
    ay: float = 0.0
    terpotong: bool = False  # box menyentuh tepi bawah gambar (objek sangat dekat)
    world: tuple = field(default=None)


def to_targets(dets, cam: CameraModel, pan, tilt):
    out = []
    for d in dets:
        x1, y1, x2, y2 = d["box"]
        u = (x1 + x2) / 2
        # daun rata di tanah -> pakai titik tengah box; objek berdiri (mark, orang, kursi) -> titik bawah box
        v = (y1 + y2) / 2 if d["label"] == "daun" else y2
        t = Target(d["label"], d["conf"], tuple(d["box"]), d.get("detail", d["label"]))
        t.ax = math.degrees(math.atan((u - cam.W / 2) / cam.f))
        # titik yang dibidik kamera: tengah box untuk daun; 80% ke bawah untuk objek berdiri,
        # supaya titik kontak dengan tanah tetap terlihat (dibutuhkan untuk menghitung jarak)
        v_aim = (y1 + y2) / 2 if d["label"] == "daun" else y1 + 0.8 * (y2 - y1)
        t.ay = math.degrees(math.atan((v_aim - cam.H / 2) / cam.f))
        t.terpotong = y2 >= cam.H - 3
        g = cam.ground(u, v, pan, tilt)
        if g:
            t.lat, t.fwd = g
            t.dist = math.hypot(*g)
            t.bearing = math.degrees(math.atan2(t.lat, t.fwd))
            gl, gr = cam.ground(x1, v, pan, tilt), cam.ground(x2, v, pan, tilt)
            lats = [p[0] for p in (gl, gr) if p] + [t.lat]
            t.lat_lo, t.lat_hi = min(lats), max(lats)
        else:
            X, _, Z = cam.ray(u, v, pan, tilt)
            t.bearing = math.degrees(math.atan2(X, Z))
        out.append(t)
    return out


class Odometry:
    """Perkiraan posisi robot dari perintah motor (tanpa encoder). Kasar, tapi cukup untuk
    mengingat arah mark dan membantu kamera tetap mengunci target saat badan berputar."""

    def __init__(self, speed_ref, cm_s, turn_ref, deg_s):
        self.x = self.y = self.th = 0.0          # th: derajat, searah jarum jam dari arah awal
        self.k_v, self.k_w = cm_s / speed_ref, deg_s / turn_ref
        self.cmd, self.t = (0, 0), None
        self.lock = threading.Lock()

    def _advance(self, now):
        if self.t is not None and now > self.t:
            dt = now - self.t
            l, r = self.cmd
            v = (l + r) / 2 * self.k_v
            w = (l - r) / 2 * self.k_w
            self.th += w * dt
            a = math.radians(self.th - w * dt / 2)       # pakai heading tengah interval
            self.x += v * dt * math.sin(a)
            self.y += v * dt * math.cos(a)
        self.t = now if self.t is None or now > self.t else self.t

    def set_cmd(self, cmd, now):
        with self.lock:
            self._advance(now)
            self.cmd = tuple(cmd)

    def pose(self, now):
        with self.lock:
            self._advance(now)
            return self.x, self.y, self.th

    def to_world(self, lat, fwd):
        a = math.radians(self.th)
        return (self.x + fwd * math.sin(a) + lat * math.cos(a), self.y + fwd * math.cos(a) - lat * math.sin(a))

    def to_robot(self, wx, wy):
        """Kebalikan to_world: titik dunia -> (lateral kanan, depan) relatif robot."""
        a = math.radians(self.th)
        dx, dy = wx - self.x, wy - self.y
        return dx * math.cos(a) - dy * math.sin(a), dx * math.sin(a) + dy * math.cos(a)

    def bearing_to(self, wx, wy):
        b = math.degrees(math.atan2(wx - self.x, wy - self.y)) - self.th
        return (b + 180) % 360 - 180

    def dist_to(self, wx, wy):
        return math.hypot(wx - self.x, wy - self.y)
