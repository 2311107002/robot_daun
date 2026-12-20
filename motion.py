"""
Eksekutor gerak: menjalankan perintah motor dengan waktu yang tepat, terpisah dari loop kamera.

Loop deteksi di Pi 3 hanya ~3-6 FPS. Kalau "putar 90 derajat" diatur per frame, error-nya bisa
puluhan derajat. Karena itu gerakan bertahap (maju X cm, putar Y derajat) dijalankan oleh thread
ini dengan resolusi 10 ms, sementara loop kamera tetap memantau halangan dan bisa pause/abort.
"""
import threading
import time
from collections import deque

import config as C


def maju(cm, speed=None):
    """Aksi maju (cm > 0) atau mundur (cm < 0) sejauh |cm| pada kecepatan speed."""
    speed = speed or C.SPEED_PELAN
    v = C.KECEPATAN_CM_S * speed / C.SPEED_MAJU
    s = speed if cm >= 0 else -speed
    return ("maju" if cm >= 0 else "mundur", s, s, abs(cm) / v)


def putar(deg, speed=None):
    """Aksi putar di tempat. deg > 0 = ke kanan."""
    speed = speed or C.SPEED_PUTAR
    w = C.PUTAR_DERAJAT_S * speed / C.SPEED_PUTAR
    s = speed if deg >= 0 else -speed
    return ("putar_kanan" if deg >= 0 else "putar_kiri", s, -s, abs(deg) / w)


class Motion:
    def __init__(self, hw, odo, clock=time.monotonic):
        self.hw, self.odo, self.clock = hw, odo, clock
        self.lock = threading.RLock()
        self.seq = deque()
        self.cur = None            # (nama, kiri, kanan, durasi)
        self.cur_end = None
        self.remaining = None      # sisa waktu aksi saat di-pause
        self.manual = (0, 0)
        self.paused = False
        self.out = None
        self._t_sent = 0.0
        self._thread = None

    # ------------- perintah -------------
    def drive(self, left, right):
        """Perintah kontinu (membatalkan urutan aksi)."""
        with self.lock:
            self.seq.clear()
            self.cur = None
            self.manual = (int(left), int(right))

    def stop(self):
        self.drive(0, 0)

    def run(self, actions):
        with self.lock:
            self.seq = deque(actions)
            self.cur, self.manual = None, (0, 0)

    def pause(self):
        with self.lock:
            if not self.paused:
                self.paused = True
                if self.cur is not None:
                    self.remaining = max(0.0, self.cur_end - self.clock())

    def resume(self):
        with self.lock:
            if self.paused:
                self.paused = False
                if self.cur is not None and self.remaining is not None:
                    self.cur_end = self.clock() + self.remaining
                self.remaining = None

    def abort(self):
        with self.lock:
            self.seq.clear()
            self.cur, self.manual, self.paused, self.remaining = None, (0, 0), False, None

    @property
    def busy(self):
        with self.lock:
            return self.cur is not None or bool(self.seq)

    @property
    def command(self):
        return self.out or (0, 0)

    @property
    def action_name(self):
        with self.lock:
            return self.cur[0] if self.cur else ("manual" if self.manual != (0, 0) else "-")

    # ------------- dijalankan periodik -------------
    def tick(self, now=None):
        now = self.clock() if now is None else now
        with self.lock:
            if self.paused:
                cmd = (0, 0)
            else:
                if self.cur is not None and now >= self.cur_end:
                    self.cur = None
                if self.cur is None and self.seq:
                    self.cur = self.seq.popleft()
                    self.cur_end = now + self.cur[3]
                cmd = (self.cur[1], self.cur[2]) if self.cur is not None else self.manual
            if cmd != self.out:
                self.odo.set_cmd(cmd, now)          # odometri memakai perintah nominal (tanpa kick)
                self.out = cmd
            kirim = self._kick(cmd, now)
            if kirim != getattr(self, "_sent", None) or now - self._t_sent > 0.2:   # kirim ulang tiap 0,2 s (watchdog ESP32)
                self.hw.drive(*kirim)
                self._sent, self._t_sent = kirim, now

    def _kick(self, cmd, now):
        """Roda yang mulai dari diam atau berganti arah diberi 100% selama MOTOR_KICK_S (lawan gesek statis
        motor TT + beban berat). Setelah itu kembali ke perintah biasa."""
        if not hasattr(self, "_arah"):
            self._arah, self._t_kick = [0, 0], [-1.0, -1.0]
        out = []
        for i, v in enumerate(cmd):
            arah = (v > 0) - (v < 0)
            if arah != 0 and arah != self._arah[i]:
                self._t_kick[i] = now
            self._arah[i] = arah
            if arah != 0 and now - self._t_kick[i] < C.MOTOR_KICK_S:
                v = 100 * arah
            out.append(v)
        return tuple(out)

    def start_thread(self, period=0.01):
        def loop():
            while self._thread is not None:
                self.tick()
                time.sleep(period)
        self._thread = threading.Thread(target=loop, daemon=True)
        self._thread.start()

    def stop_thread(self):
        self._thread = None
        time.sleep(0.03)
        self.hw.drive(0, 0)
