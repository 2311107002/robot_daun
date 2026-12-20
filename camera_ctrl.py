"""
Pengendali kamera pan-tilt.

Mode:
  hold(pan, tilt)        : diam di sudut tertentu
  sweep(tilt, positions) : menyapu kiri-kanan, berhenti beberapa frame di tiap posisi (cegah blur)
  track()                : mengunci target -> target dijaga di tengah gambar (pan & tilt ikut bergerak)

Pelacakan memakai pengendali P sederhana dengan ZONA MATI, pola yang sama dengan contoh pan-tilt object tracking
yang umum (offset target dari tengah gambar -> kalau di luar zona mati, sudut servo ditambah Kp * offset):
    e     = posisi target terhadap tengah gambar (derajat)
    |e| <= ZONA_MATI_KAMERA_DEG  -> servo diam  (getaran kecil kotak YOLO tidak menggerakkan servo)
    else  -> sudut += KP_KAMERA * e, dibatasi LANGKAH_LACAK_MAKS per frame
Tanpa suku I dan D: loop kamera lambat (2-6 FPS) dan ada jeda deteksi, jadi I/D justru membuat kamera berayun.
"""
import config as C


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def koreksi_p(e):
    """Pengendali P dengan zona mati untuk satu sumbu kamera. e = error (derajat) -> perubahan sudut (derajat)."""
    if abs(e) <= getattr(C, "ZONA_MATI_KAMERA_DEG", 4.0):
        return 0.0
    m = getattr(C, "LANGKAH_LACAK_MAKS", 6.0)
    return _clamp(C.KP_KAMERA * e, -m, m)


class PanTiltController:
    def __init__(self):
        self.pan, self.tilt = 0.0, float(C.TILT_JELAJAH)
        self.mode = "hold"
        self._hold = (0.0, float(C.TILT_JELAJAH))
        self._sweep = []
        self._i = self._frames = 0
        self.sweep_done = False
        self.aim_hint = None      # (pan, tilt) ke posisi target yang diingat, dipakai saat target tak terlihat

    # ---------------- perintah dari logika robot ----------------
    def hold(self, pan, tilt):
        self.mode, self._hold = "hold", (pan, tilt)

    def sweep(self, tilt, positions=None, restart=True):
        if self.mode == "sweep" and not restart:
            return
        pos = list(positions if positions is not None else C.SAPU_PAN)
        # mulai dari ujung yang paling dekat dengan posisi pan sekarang (gerakan lebih pendek)
        if abs(pos[-1] - self.pan) < abs(pos[0] - self.pan):
            pos.reverse()
        self.mode, self._sweep, self._sweep_tilt = "sweep", pos, tilt
        self._i = self._frames = 0
        self.sweep_done = False

    def track(self):
        self.mode, self.aim_hint = "track", None

    def snapshot(self):
        return {k: (list(v) if isinstance(v, list) else v) for k, v in self.__dict__.items() if k not in ("pan", "tilt")}

    def restore(self, snap):
        self.__dict__.update(snap)

    # ---------------- dipanggil tiap frame ----------------
    def update(self, target=None, body_turn_deg=0.0):
        """target: Target yang sedang dikunci (atau None). body_turn_deg: putaran badan robot sejak
        frame sebelumnya (dari odometri) -> dikompensasi supaya kamera tetap menghadap arah yang sama."""
        if self.mode == "hold":
            want_pan, want_tilt = self._hold
        elif self.mode == "sweep":
            if self._i < len(self._sweep):
                # dibatasi dulu ke rentang servo, kalau tidak posisi di luar batas tidak pernah "tercapai"
                want_pan = _clamp(self._sweep[self._i], C.PAN_MIN, C.PAN_MAX)
                want_tilt = _clamp(self._sweep_tilt, C.TILT_MIN, C.TILT_MAX)
                at_pos = abs(self.pan - want_pan) < 1 and abs(self.tilt - want_tilt) < 1
                if at_pos:
                    self._frames += 1
                    if self._frames >= C.SAPU_DIAM_FRAME:
                        self._i, self._frames = self._i + 1, 0
                        if self._i >= len(self._sweep):
                            self.sweep_done = True
            else:
                want_pan, want_tilt = self.pan, self.tilt
        else:  # track
            want_pan, want_tilt = self.pan - body_turn_deg, self.tilt
            if target is not None:
                want_pan += koreksi_p(target.ax)
                want_tilt += koreksi_p(target.ay)
            elif self.aim_hint is not None:
                want_pan, want_tilt = self.aim_hint

        step = C.SERVO_MAX_STEP
        self.pan += _clamp(want_pan - self.pan, -step, step)
        self.tilt += _clamp(want_tilt - self.tilt, -step, step)
        self.pan = _clamp(self.pan, C.PAN_MIN, C.PAN_MAX)
        self.tilt = _clamp(self.tilt, C.TILT_MIN, C.TILT_MAX)
        return self.pan, self.tilt
