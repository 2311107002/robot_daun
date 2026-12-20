"""
KALIBRASI MOTOR (maju-mundur) — interaktif, sama gayanya dengan kalibrasi_servo.py

  python kalibrasi_motor.py
  python kalibrasi_motor.py --dummy        # uji di laptop tanpa motor

Servo kamera TIDAK digerakkan. Ctrl+C kapan saja = motor langsung berhenti.

Urutan yang disarankan:
  1. ANGKAT roda:  roda kiri, roda kanan, maju, mundur      -> arah & kabel benar?
  2. Di LANTAI:    cari                                      -> MOTOR_PWM_MIN
  3. Di LANTAI:    ukur                                      -> KECEPATAN_CM_S (maju & mundur)
  4. Di LANTAI:    lurus  (ulangi 2-3x sampai lurus)         -> MOTOR_SKALA_KIRI / MOTOR_SKALA_KANAN
  5. (opsional)    ukurputar                                 -> PUTAR_DERAJAT_S
  6. simpan
"""
import argparse
import time

import config as C
from kalibrasi_util import tulis_config

BANTUAN = """
Perintah (kec = perintah kecepatan 0..100 seperti di program robot, detik = lama bergerak):
  maju [kec] [detik]        bawaan: SPEED_MAJU, 1 detik            (singkat: w)
  mundur [kec] [detik]                                             (singkat: s)
  roda kiri [kec] [detik]   hanya roda kiri maju (cek kabel & arah)
  roda kanan [kec] [detik]
  putar [kec] [detik]       putar di tempat; kec negatif = ke kiri
  duty 55 [detik]           maju dengan duty MENTAH 55 % (tanpa kompensasi zona mati & skala)
  cari                      naikkan duty 20 -> 100 % tiap 5 % sampai robot berjalan -> MOTOR_PWM_MIN
  ukur                      maju & mundur 3 detik -> masukkan jarak (cm) -> KECEPATAN_CM_S
  lurus                     maju 3 detik -> masukkan melenceng ke mana & berapa cm -> MOTOR_SKALA_KIRI/KANAN
  ukurputar                 putar kanan 2 detik -> masukkan sudut -> PUTAR_DERAJAT_S
  skala 1.0 0.93            atur MOTOR_SKALA_KIRI / MOTOR_SKALA_KANAN langsung
  kick 0.15                 atur MOTOR_KICK_S (hentakan 100 % saat mulai)
  hasil | simpan            tampilkan / tulis ke config.py
  ?  bantuan                q  keluar
"""


class MotorDummy:
    def drive(self, kiri, kanan):
        self.cmd = ("perintah", kiri, kanan)

    def drive_duty(self, kiri, kanan):
        self.cmd = ("duty", kiri, kanan)

    def close(self):
        pass


def _arah(v):
    return (v > 0) - (v < 0)


class KalibrasiMotor:
    def __init__(self, dummy=False):
        if dummy:
            self.m = MotorDummy()
        else:
            from hardware import MotorGpio
            self.m = MotorGpio()
        self.m.drive(0, 0)
        self.hasil = {"MOTOR_PWM_MIN": C.MOTOR_PWM_MIN, "MOTOR_KICK_S": C.MOTOR_KICK_S,
                      "MOTOR_SKALA_KIRI": float(getattr(C, "MOTOR_SKALA_KIRI", 1.0)),
                      "MOTOR_SKALA_KANAN": float(getattr(C, "MOTOR_SKALA_KANAN", 1.0)),
                      "KECEPATAN_CM_S": C.KECEPATAN_CM_S, "PUTAR_DERAJAT_S": C.PUTAR_DERAJAT_S}

    def _terapkan(self):
        """Nilai hasil sementara langsung dipakai (tanpa menulis config.py dulu)."""
        for k in ("MOTOR_PWM_MIN", "MOTOR_KICK_S", "MOTOR_SKALA_KIRI", "MOTOR_SKALA_KANAN"):
            setattr(C, k, self.hasil[k])

    def jalan(self, kiri, kanan, detik, mentah=False):
        """Gerakkan motor selama `detik`. Sama dengan program robot: hentakan 100 % selama MOTOR_KICK_S di awal.
        mentah=True: kiri/kanan adalah duty % langsung (tanpa kick, zona mati, skala)."""
        self._terapkan()
        kick = 0 if mentah else C.MOTOR_KICK_S
        t0 = time.monotonic()
        try:
            while (t := time.monotonic() - t0) < detik:
                if mentah:
                    self.m.drive_duty(kiri / 100, kanan / 100)
                elif t < kick:
                    self.m.drive_duty(_arah(kiri), _arah(kanan))     # hentakan 100 % (arah saja)
                else:
                    self.m.drive(kiri, kanan)
                time.sleep(0.02)
        except KeyboardInterrupt:
            print("  STOP")
        finally:
            self.m.drive(0, 0)

    # ---------------- kalibrasi ----------------
    def cari(self):
        print("Robot di LANTAI, rake terpasang, baterai penuh. Tiap langkah robot maju 1,2 detik.")
        hasil = {}
        for nama, arah in (("maju", (1, 1)), ("putar di tempat", (1, -1))):
            if input(f"\n[{nama}] Enter = mulai, n = lewati: ").strip().lower() == "n":
                continue
            for duty in range(20, 101, 5):
                self.jalan(duty * arah[0], duty * arah[1], 1.2, mentah=True)
                j = input(f"  duty {duty:3d}% -> robot {nama}? [y/N/q] ").strip().lower()
                if j == "q":
                    break
                if j == "y":
                    hasil[nama] = duty
                    break
        if "maju" in hasil:
            self.hasil["MOTOR_PWM_MIN"] = hasil["maju"]
            print(f"\n  MOTOR_PWM_MIN = {hasil['maju']}")
            if hasil.get("putar di tempat", 0) > hasil["maju"]:
                target = min(100, hasil["putar di tempat"] + 10)
                sp = 100 if hasil["maju"] >= 100 else round(max(0, (target - hasil["maju"]) / (100 - hasil["maju"]) * 100))
                print(f"  Saran: SPEED_PUTAR >= {sp}  (duty putar ±{target}%)")
            print("  Setelah MOTOR_PWM_MIN berubah, ulangi 'ukur' dan 'ukurputar'.")
        else:
            print("  Robot tidak berjalan: cek tegangan baterai, kabel motor, dan apakah rake menahan robot.")

    def ukur(self):
        hasil = []
        for nama, s in (("maju", 1), ("mundur", -1)):
            input(f"\nTandai posisi robot. Enter -> {nama} 3 detik pada SPEED_MAJU={C.SPEED_MAJU}")
            self.jalan(s * C.SPEED_MAJU, s * C.SPEED_MAJU, 3.0)
            cm = float(input(f"  Jarak {nama} (cm)? "))
            hasil.append(cm / 3)
            print(f"  -> {cm / 3:.1f} cm/detik")
        v = sum(hasil) / 2
        self.hasil["KECEPATAN_CM_S"] = round(v, 1)
        print(f"\n  KECEPATAN_CM_S = {v:.1f}   (maju {hasil[0]:.1f}, mundur {hasil[1]:.1f} cm/detik)")
        if abs(hasil[0] - hasil[1]) > 0.15 * v:
            print("  Catatan: maju dan mundur beda >15 %. Program memakai rata-rata; jarak mundur saat membuang daun\n"
                  "  bisa sedikit meleset (atur BUANG_MUNDUR_CM kalau perlu).")

    def lurus(self):
        print("Robot di LANTAI, letakkan lurus di sepanjang garis (lakban / tepi ubin).")
        input(f"Enter -> maju 3 detik pada SPEED_MAJU={C.SPEED_MAJU}")
        self.jalan(C.SPEED_MAJU, C.SPEED_MAJU, 3.0)
        L = float(input("  Jarak maju (cm)? "))
        j = input("  Robot melenceng ke [ki]ri / [ka]nan / [l]urus? ").strip().lower()
        if j.startswith("l") or not j:
            print("  Sudah lurus, skala tidak diubah.")
            return
        d = float(input("  Jarak melenceng dari garis di ujung (cm)? "))
        # lintasan busur: d ≈ L² / (2R),  R = W/2 · (vki+vka)/(vki−vka)  ->  r = (vki−vka)/(vki+vka) ≈ W·d / L²
        W = C.ROBOT_LEBAR_CM
        r = min(0.3, W * d / max(L, 1) ** 2)
        f = (1 - r) / (1 + r)                       # faktor untuk sisi yang lebih kuat
        if j.startswith("ka"):                      # melenceng ke kanan -> roda kiri lebih kuat
            self.hasil["MOTOR_SKALA_KIRI"] = round(self.hasil["MOTOR_SKALA_KIRI"] * f, 3)
        else:
            self.hasil["MOTOR_SKALA_KANAN"] = round(self.hasil["MOTOR_SKALA_KANAN"] * f, 3)
        # sisi terkuat dinormalkan ke 1.0 supaya kecepatan maksimum tidak turun berlebihan
        m = max(self.hasil["MOTOR_SKALA_KIRI"], self.hasil["MOTOR_SKALA_KANAN"])
        self.hasil["MOTOR_SKALA_KIRI"] = round(self.hasil["MOTOR_SKALA_KIRI"] / m, 3)
        self.hasil["MOTOR_SKALA_KANAN"] = round(self.hasil["MOTOR_SKALA_KANAN"] / m, 3)
        print(f"  MOTOR_SKALA_KIRI = {self.hasil['MOTOR_SKALA_KIRI']}, MOTOR_SKALA_KANAN = {self.hasil['MOTOR_SKALA_KANAN']}"
              "  (langsung dipakai; ulangi 'lurus' untuk memeriksa)")
        if r >= 0.3:
            print("  Melenceng sangat jauh: cek dulu roda selip, gesekan, atau satu motor rusak.")

    def ukurputar(self):
        input(f"\nTandai arah robot. Enter -> putar kanan 2 detik pada SPEED_PUTAR={C.SPEED_PUTAR}")
        self.jalan(C.SPEED_PUTAR, -C.SPEED_PUTAR, 2.0)
        deg = float(input("  Sudut putar (derajat)? "))
        self.hasil["PUTAR_DERAJAT_S"] = round(deg / 2, 1)
        print(f"  PUTAR_DERAJAT_S = {deg / 2:.1f}")


def angka(arg, i, bawaan):
    return float(arg[i]) if len(arg) > i else bawaan


def interaktif(k):
    print(BANTUAN)
    while True:
        try:
            cmd = input(f"[min {k.hasil['MOTOR_PWM_MIN']}%  skala {k.hasil['MOTOR_SKALA_KIRI']}/"
                        f"{k.hasil['MOTOR_SKALA_KANAN']}  {k.hasil['KECEPATAN_CM_S']} cm/s] > ").strip().lower().split()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if not cmd:
            continue
        c, arg = cmd[0], cmd[1:]
        try:
            if c in ("q", "keluar"):
                break
            elif c in ("?", "h", "bantuan"):
                print(BANTUAN)
            elif c in ("maju", "w", "mundur", "s"):
                v, t = angka(arg, 0, C.SPEED_MAJU), angka(arg, 1, 1.0)
                s = 1 if c in ("maju", "w") else -1
                print(f"  {'maju' if s > 0 else 'mundur'} {v:.0f} selama {t:.1f} s")
                k.jalan(s * v, s * v, t)
            elif c == "roda" and arg and arg[0] in ("kiri", "kanan"):
                v, t = angka(arg, 1, C.SPEED_MAJU), angka(arg, 2, 1.0)
                p = C.MOTOR_KIRI if arg[0] == "kiri" else C.MOTOR_KANAN
                print(f"  roda {arg[0]} maju {v:.0f} selama {t:.1f} s  "
                      f"(GPIO maju {p['maju']}, mundur {p['mundur']}, EN {p.get('enable')})")
                k.jalan(v if arg[0] == "kiri" else 0, v if arg[0] == "kanan" else 0, t)
            elif c == "putar":
                v, t = angka(arg, 0, C.SPEED_PUTAR), angka(arg, 1, 1.0)
                k.jalan(v, -v, t)
            elif c == "duty" and arg:
                d, t = float(arg[0]), angka(arg, 1, 1.0)
                k.jalan(d, d, t, mentah=True)
            elif c == "cari":
                k.cari()
            elif c == "ukur":
                k.ukur()
            elif c == "lurus":
                k.lurus()
            elif c == "ukurputar":
                k.ukurputar()
            elif c == "skala" and len(arg) == 2:
                k.hasil["MOTOR_SKALA_KIRI"], k.hasil["MOTOR_SKALA_KANAN"] = float(arg[0]), float(arg[1])
            elif c == "kick" and arg:
                k.hasil["MOTOR_KICK_S"] = max(0.0, float(arg[0]))
            elif c == "hasil":
                for key, v in k.hasil.items():
                    print(f"  {key} = {v!r}")
            elif c == "simpan":
                tulis_config(k.hasil)
            else:
                print("  perintah tidak dikenal, ketik ? untuk bantuan")
        except ValueError:
            print("  angka tidak valid")
        except KeyboardInterrupt:
            k.m.drive(0, 0)
            print("  dibatalkan")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dummy", action="store_true", help="tanpa motor (uji di laptop)")
    a = ap.parse_args()
    k = KalibrasiMotor(a.dummy)
    print(f"Motor kiri {C.MOTOR_KIRI}, kanan {C.MOTOR_KANAN}. ANGKAT RODA untuk tes arah pertama kali.")
    try:
        interaktif(k)
    finally:
        k.m.close()


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as e:
        raise SystemExit(f"\nERROR: {e}")
