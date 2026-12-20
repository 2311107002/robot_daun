"""
Otak robot: state machine.

  Misi:   JELAJAH -> DEKATI_DAUN -> KERUK -> (ulang sampai DAUN_PER_TRIP) -> CARI_MARK -> KE_MARK -> BUANG -> JELAJAH
  Selingan (prioritas tertinggi, dicek setiap frame):
          Manusia di jalur depan & dekat  -> TUNGGU  (berhenti, lanjut lagi setelah aman)
          Object  di jalur depan & dekat  -> HINDAR  (berhenti, belok menjauh, lewati, lanjut misi)
"""
import math
import random

import config as C
from kendali import buat_pengendali_belok
from motion import maju, putar


class Brain:
    def __init__(self, cam, motion, odo, clock):
        self.cam, self.motion, self.odo, self.clock = cam, motion, odo, clock
        self.daun_count = 0
        self.t_first_daun = None
        self.mark_world = None
        self.stack = []             # state yang ditunda oleh TUNGGU/HINDAR
        self.lock_target = None     # target yang sedang dikunci kamera (Target)
        self.lock_world = None
        self.hindar_manusia = False
        self.obstacles = []         # ingatan posisi Object (koordinat odometri) -> tetap dihindari walau keluar dari pandangan
        self.events = []
        self.pid_belok = buat_pengendali_belok()   # kendali arah badan (P / PI / PID, lihat folder kendali/)
        self.kendali_terakhir = None                # suku P, I, D, u pada frame ini (untuk log), None = tidak aktif
        self._kendali_dipakai = False
        self.state = None
        self._enter("JELAJAH")

    # ================================================================ utilitas
    def log(self, msg):
        self.events.append((self.clock(), msg))
        print(f"[{self.state:11s}] {msg}")

    def _enter(self, state, **kw):
        now = self.clock()
        prev, self.state, self.t_state, self.sub = self.state, state, now, None
        self.t_seen = now
        self.lock_target = None
        if state == "JELAJAH":
            self.motion.stop()
            self.cam.sweep(C.TILT_JELAJAH)
            self.sub, self.n_sapu, self.kandidat = "sapu", 0, []
        elif state in ("DEKATI_DAUN", "KE_MARK"):
            self.motion.stop()
            self.cam.track()
            self.lock_world = kw.get("world")
        elif state == "KERUK":
            jarak = max(0.0, kw["dist"] - C.RAKE_DEPAN_CM) + C.KERUK_LEBIH_CM
            self.motion.run([maju(jarak, C.SPEED_PELAN)])
            self.cam.hold(0, C.TILT_HALANGAN)
            self.log(f"keruk daun: maju {jarak:.0f} cm")
        elif state == "CARI_MARK":
            self.n_rot = 0
            if self.mark_world is not None:
                b = self.odo.bearing_to(*self.mark_world)
                self.motion.run([putar(b)])
                self.cam.hold(0, C.TILT_CARI_MARK)
                self.sub = "gerak"
                self.log(f"menghadap posisi mark terakhir ({b:+.0f} deg)")
            else:
                self.motion.stop()
                self.cam.sweep(C.TILT_CARI_MARK)
                self.sub = "sapu"
        elif state == "BUANG":
            seq = []
            if C.BUANG_MODE == "maju_mundur":
                for _ in range(C.BUANG_ULANG):
                    seq += [maju(C.BUANG_MAJU_CM, C.SPEED_MAJU), maju(-C.BUANG_MUNDUR_CM, C.SPEED_MAJU)]
            seq += [maju(-C.BUANG_MUNDUR_AKHIR_CM, C.SPEED_MAJU), putar(C.BALIK_DEG * random.choice([-1, 1]))]
            self.motion.run(seq)
            self.cam.hold(0, C.TILT_CARI_MARK)
            self.log(f"buang {self.daun_count} daun (mode {C.BUANG_MODE})")
        elif state == "HINDAR":
            self.motion.abort()
            self.cam.hold(0, C.TILT_HALANGAN)
            self.sub, self.turned = "stop", 0.0
            self.hindar_manusia = kw.get("manusia", False)   # menghindari orang (setelah menunggu terlalu lama)
            lat = kw.get("lat", 0.0)          # objek lebih di kanan -> belok kiri, dan sebaliknya
            self.turn_dir = -1 if lat > 2 else (1 if lat < -2 else random.choice([-1, 1]))
        elif state == "TUNGGU":
            self.motion.pause()
            self.cam.track()
            self.t_clear = now
        if prev != state:
            self.log(f"{prev} -> {state}")

    def _push_and_enter(self, state, **kw):
        self.stack.append({"state": self.state, "sub": self.sub, "cam": self.cam.snapshot(),
                           "lock_world": self.lock_world, "t_state": self.t_state})
        self._enter(state, **kw)

    def _pop(self, resume_motion):
        s = self.stack.pop() if self.stack else {"state": "JELAJAH"}
        st = s["state"]
        if resume_motion:                       # kembali dari TUNGGU: lanjutkan persis dari posisi terakhir
            prev = self.state
            self.state, self.sub, self.lock_world = st, s["sub"], s["lock_world"]
            self.t_state, self.t_seen = self.clock(), self.clock()
            self.cam.restore(s["cam"])
            self.motion.resume()
            self.log(f"{prev} -> {st} (lanjut)")
        else:                                   # kembali dari HINDAR: mulai ulang state misi
            st = {"KERUK": "JELAJAH", "BUANG": "CARI_MARK", "HINDAR": "JELAJAH"}.get(st, st)
            self._enter(st, world=s.get("lock_world"))

    def _remember_obstacles(self, targets, now):
        for t in targets:
            if t.label != "Object" or t.world is None or t.dist > 250:
                continue
            r = max(8.0, (t.lat_hi - t.lat_lo) / 2)
            for o in self.obstacles:
                if math.hypot(o["x"] - t.world[0], o["y"] - t.world[1]) < o["r"] + r:
                    o.update(x=0.7 * o["x"] + 0.3 * t.world[0], y=0.7 * o["y"] + 0.3 * t.world[1],
                             r=max(o["r"], r), t=now, detail=t.detail)
                    break
            else:
                self.obstacles.append({"x": t.world[0], "y": t.world[1], "r": r, "t": now, "detail": t.detail})
        self.obstacles = [o for o in self.obstacles if now - o["t"] < C.INGAT_OBJEK_S]

    def _remember_mark(self, targets):
        """Posisi mark diperbarui setiap kali terlihat (di state apa pun). Kalau posisi baru jauh dari
        ingatan lama (odometri sudah melenceng), ingatan lama diganti."""
        for t in targets:
            if t.label == "mark" and t.world is not None and t.dist < 400:
                if self.mark_world is None or math.hypot(t.world[0] - self.mark_world[0], t.world[1] - self.mark_world[1]) > 60:
                    self.mark_world = t.world
                else:
                    self.mark_world = (0.7 * self.mark_world[0] + 0.3 * t.world[0], 0.7 * self.mark_world[1] + 0.3 * t.world[1])

    def _near_mark(self, world):
        return (world is not None and self.mark_world is not None and
                math.hypot(world[0] - self.mark_world[0], world[1] - self.mark_world[1]) < C.ZONA_MARK_CM)

    def _obstacle_in_path(self, jarak):
        """Cek ingatan halangan: adakah yang memotong jalur depan robot dalam jarak tertentu?"""
        half = C.ROBOT_LEBAR_CM / 2 + C.JALUR_MARGIN_CM
        best = None
        for o in self.obstacles:
            lat, fwd = self.odo.to_robot(o["x"], o["y"])
            if fwd + o["r"] <= 0:
                continue
            if abs(lat) < half + o["r"] and fwd - o["r"] < jarak:
                if best is None or fwd < best[1]:
                    best = (lat, fwd, o)
        return best

    def _in_path(self, targets, label, jarak):
        half = C.ROBOT_LEBAR_CM / 2 + C.JALUR_MARGIN_CM
        best = None
        for t in targets:
            if t.label != label or t.fwd <= 0:
                continue
            overlap = t.lat_lo < half and t.lat_hi > -half      # lebar objek memotong jalur robot
            if overlap and (t.dist < jarak or t.terpotong):
                if best is None or t.dist < best.dist:
                    best = t
        return best

    def _kunci(self, t, now):
        """Kunci target t. Kalau ternyata target lain (bukan yang tadi), pengendali dimulai ulang."""
        if (self.lock_world is not None and t.world is not None and
                math.hypot(t.world[0] - self.lock_world[0], t.world[1] - self.lock_world[1]) > 35):
            self.pid_belok.reset()
        self.lock_target, self.lock_world, self.t_seen = t, t.world, now

    def _pick(self, cands):
        """Pilih target: yang paling dekat dengan target terkunci sebelumnya, atau yang terdekat."""
        if self.lock_world is not None:
            near = [(math.hypot(t.world[0] - self.lock_world[0], t.world[1] - self.lock_world[1]), t)
                    for t in cands if t.world is not None]
            near = [x for x in near if x[0] < 35]
            if near:
                return min(near, key=lambda x: x[0])[1]
        return min(cands, key=lambda t: t.dist)

    def _approach(self, t, speed_far):
        """Gerak menuju target t (maju sambil belok, atau putar di tempat kalau terlalu menyamping)."""
        b = t.bearing
        if abs(b) > C.SUDUT_PUTAR_DULU:
            if not self.motion.busy:
                self.motion.run([putar(0.8 * b)])
            return
        if self.motion.busy and self.motion.action_name.startswith("putar"):
            return
        base = C.SPEED_PELAN if t.dist < 60 else speed_far
        turn = self.pid_belok.update(b, self.clock())          # dulu: turn = KP_BELOK * b  (P saja)
        self._kendali_dipakai = True
        self.motion.drive(max(-100, min(100, base + turn)), max(-100, min(100, base - turn)))

    def _daun_valid(self, targets):
        marks = [t for t in targets if t.label == "mark"]
        out = []
        for t in targets:
            if t.label != "daun" or t.world is None:
                continue
            if any(m.dist < math.inf and math.hypot(t.lat - m.lat, t.fwd - m.fwd) < C.ZONA_MARK_CM for m in marks):
                continue                       # daun yang sudah menumpuk di mark
            if self._near_mark(t.world):
                continue
            if t.fwd < C.RAKE_DEPAN_CM + 4 and abs(t.lat) < C.RAKE_LEBAR_CM / 2 + 2:
                continue                       # daun yang sudah ada di rake (terlihat kamera saat menunduk)
            out.append(t)
        return out

    # ================================================================ update per frame
    def update(self, targets):
        now = self.clock()
        for t in targets:
            if t.dist < math.inf:
                t.world = self.odo.to_world(t.lat, t.fwd)

        self.kendali_terakhir = None
        # ---------- 1) keselamatan ----------
        if self.state != "TUNGGU" and not (self.state == "HINDAR" and self.hindar_manusia):
            h = self._in_path(targets, "Manusia", C.MANUSIA_JARAK_CM)
            if h:
                self.log(f"manusia {h.dist:.0f} cm di depan -> berhenti")
                self._push_and_enter("TUNGGU")
                return
        self._remember_obstacles(targets, now)
        self._remember_mark(targets)
        moving_fwd = sum(self.motion.command) > 0 or self.state in ("DEKATI_DAUN", "KE_MARK")
        if self.state not in ("TUNGGU", "HINDAR") and moving_fwd:
            o = self._in_path(targets, "Object", C.OBJEK_JARAK_CM)
            if o:
                self.log(f"objek '{o.detail}' {o.dist:.0f} cm -> menghindar")
                self._push_and_enter("HINDAR", lat=o.lat)
                return
            m = self._obstacle_in_path(C.OBJEK_JARAK_CM)
            if m:
                self.log(f"objek '{m[2]['detail']}' (diingat) {m[1]:.0f} cm -> menghindar")
                self._push_and_enter("HINDAR", lat=m[0])
                return

        # ---------- 2) misi ----------
        self._kendali_dipakai = False
        getattr(self, "_" + self.state.lower())(targets, now)
        if self._kendali_dipakai:
            self.kendali_terakhir = dict(self.pid_belok.terakhir, state=self.state)
        else:                                   # putar di tempat / berhenti / state lain -> loop kendali terbuka
            self.pid_belok.reset()
            self.kendali_terakhir = None

    # ---------------------------------------------------------------- states
    def _jelajah(self, targets, now):
        if self.daun_count > 0 and now - self.t_first_daun > C.MAKS_WAKTU_KUMPUL:
            self.log("waktu mengumpulkan habis")
            return self._enter("CARI_MARK")
        daun = self._daun_valid(targets)
        if self.sub == "gerak" and daun:
            # daun terlihat saat bergerak -> berhenti, sapu dulu supaya tahu di mana mark (daun di mark tidak diambil)
            self.motion.stop()
            self.cam.sweep(C.TILT_JELAJAH)
            self.sub = "sapu"
        if self.sub == "sapu":
            self.kandidat += [t.world for t in daun]
            if not self.cam.sweep_done:
                return
            # sapuan selesai: pilih daun terdekat yang tidak berada di zona mark (ingatan mark baru diperbarui)
            kand = [w for w in self.kandidat if not self._near_mark(w)]
            self.kandidat = []
            if kand:
                w = min(kand, key=lambda w: self.odo.dist_to(*w))
                self.log(f"daun dipilih {self.odo.dist_to(*w):.0f} cm, arah {self.odo.bearing_to(*w):+.0f} deg")
                return self._enter("DEKATI_DAUN", world=w)
            self.n_sapu += 1
            if self.n_sapu % C.JELAJAH_BELOK_SETIAP == 0:
                deg = random.uniform(*C.JELAJAH_BELOK_DEG) * random.choice([-1, 1])
                self.motion.run([putar(deg)])
            else:
                self.motion.run([maju(C.JELAJAH_MAJU_CM, C.SPEED_MAJU)])
            self.cam.hold(0, C.TILT_HALANGAN)
            self.sub = "gerak"
        elif self.sub == "gerak" and not self.motion.busy:
            self.cam.sweep(C.TILT_JELAJAH)
            self.sub = "sapu"

    def _aim_memory(self):
        """Arahkan kamera ke posisi target yang diingat (saat target belum/tidak terlihat)."""
        if self.lock_world is None:
            self.cam.aim_hint = None
            return
        d = max(10.0, self.odo.dist_to(*self.lock_world))
        self.cam.aim_hint = (self.odo.bearing_to(*self.lock_world), math.degrees(math.atan2(C.CAM_TINGGI_CM, d)))

    def _dekati_daun(self, targets, now):
        daun = self._daun_valid(targets)
        if daun:
            t = self._pick(daun)
            self._kunci(t, now)
            if t.dist < C.JARAK_KERUK_CM and abs(t.bearing) < C.SUDUT_LURUS_DEG:
                return self._enter("KERUK", dist=t.dist)
            if t.dist < C.JARAK_KERUK_CM:          # sudah dekat tapi belum lurus -> putar sedikit
                if not self.motion.busy:
                    self.motion.run([putar(t.bearing)])
                return
            self._approach(t, C.SPEED_MAJU)
            return
        self.lock_target = None
        self._aim_memory()
        if not (self.motion.busy and self.motion.action_name.startswith("putar")):
            self.motion.stop()
        if now - self.t_seen > C.WAKTU_HILANG_S:
            if self.lock_world is not None:
                d = self.odo.dist_to(*self.lock_world)
                b = self.odo.bearing_to(*self.lock_world)
                if d < C.JARAK_KERUK_CM + 10 and abs(b) < 20 and not self._near_mark(self.lock_world):
                    # daun tertutup rake / di bawah pandangan -> tetap keruk
                    return self._enter("KERUK", dist=d)
            self.log("daun hilang")
            self._enter("JELAJAH")

    def _keruk(self, targets, now):
        if not self.motion.busy:
            self.daun_count += 1
            if self.t_first_daun is None or self.daun_count == 1:
                self.t_first_daun = now
            self.log(f"daun di rake: {self.daun_count}/{C.DAUN_PER_TRIP}")
            self._enter("CARI_MARK" if self.daun_count >= C.DAUN_PER_TRIP else "JELAJAH")

    def _cari_mark(self, targets, now):
        marks = [t for t in targets if t.label == "mark"]
        if marks:
            t = min(marks, key=lambda t: t.dist)
            self.log(f"mark terlihat {t.dist:.0f} cm, arah {t.bearing:+.0f} deg")
            return self._enter("KE_MARK", world=t.world)
        if self.sub == "sapu" and self.cam.sweep_done:
            self.n_rot += 1
            self.motion.run([putar(90)] if self.n_rot % 4 else [maju(C.JELAJAH_MAJU_CM, C.SPEED_MAJU)])
            self.cam.hold(0, C.TILT_CARI_MARK)
            self.sub = "gerak"
        elif self.sub == "gerak" and not self.motion.busy:
            self.cam.sweep(C.TILT_CARI_MARK)
            self.sub = "sapu"

    def _ke_mark(self, targets, now):
        marks = [t for t in targets if t.label == "mark"]
        if marks:
            t = self._pick(marks)
            self._kunci(t, now)
            # box terpotong di bawah = titik kontak tanah tidak terlihat -> jarak asli lebih dekat dari perkiraan
            sampai = t.dist < C.JARAK_BUANG_CM or (t.terpotong and t.dist < C.JARAK_BUANG_CM + 20)
            if sampai and abs(t.bearing) < C.SUDUT_LURUS_DEG:
                return self._enter("BUANG")
            if sampai:
                if not self.motion.busy:
                    self.motion.run([putar(t.bearing)])
                return
            self._approach(t, C.SPEED_MAJU)
            return
        self.lock_target = None
        self._aim_memory()
        if not (self.motion.busy and self.motion.action_name.startswith("putar")):
            self.motion.stop()
        if now - self.t_seen > C.WAKTU_HILANG_S:
            self.log("mark hilang")
            self._enter("CARI_MARK")

    def _buang(self, targets, now):
        if not self.motion.busy:
            self.daun_count, self.t_first_daun = 0, None
            self._enter("JELAJAH")

    def _hindar(self, targets, now):
        obj = self._in_path(targets, "Object", C.OBJEK_JARAK_CM * 1.5) or self._obstacle_in_path(C.OBJEK_JARAK_CM * 1.5)
        if self.hindar_manusia:
            obj = obj or self._in_path(targets, "Manusia", C.MANUSIA_JARAK_CM)
        if self.sub == "stop":
            if now - self.t_state > 0.5:
                self.sub = "putar"
        elif self.sub == "putar":
            if self.motion.busy:
                return
            if obj and self.turned < 180:
                self.motion.run([putar(self.turn_dir * C.HINDAR_LANGKAH_DEG)])
                self.turned += C.HINDAR_LANGKAH_DEG
            else:
                self.motion.run([maju(C.HINDAR_LEWAT_CM, C.SPEED_MAJU)])
                self.sub = "lewat"
                self.log(f"jalur bebas setelah belok {self.turned * self.turn_dir:+.0f} deg, maju {C.HINDAR_LEWAT_CM} cm")
        elif self.sub == "lewat" and not self.motion.busy:
            self._pop(resume_motion=False)

    def _tunggu(self, targets, now):
        hs = [t for t in targets if t.label == "Manusia"]
        self.lock_target = min(hs, key=lambda t: t.dist) if hs else None
        if self._in_path(targets, "Manusia", C.MANUSIA_JARAK_CM * 1.2):
            self.t_clear = now
        elif now - self.t_clear > C.AMAN_S:
            self.log("aman, lanjut")
            return self._pop(resume_motion=True)
        if C.TUNGGU_MANUSIA_MAKS_S and now - self.t_state > C.TUNGGU_MANUSIA_MAKS_S:
            self.log("menunggu terlalu lama -> menghindar")
            lat = self.lock_target.lat if self.lock_target else 0.0
            self.motion.abort()
            self._enter("HINDAR", lat=lat, manusia=True)   # state misi tetap tersimpan di stack
