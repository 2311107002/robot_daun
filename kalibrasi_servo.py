"""
KALIBRASI SERVO PAN-TILT (PWM hardware, GPIO 12 = pan, GPIO 13 = tilt)

  python kalibrasi_servo.py --stream          # kamera + SLIDER servo di browser: http://<ip-pi>:8080
  python kalibrasi_servo.py                   # hanya terminal
  python kalibrasi_servo.py --batas 10 170    # sapuan awal hanya 10..170 (kalau braket membentur di ujung)
  python kalibrasi_servo.py --tanpa-sapu      # langsung mode interaktif
  python kalibrasi_servo.py --cek             # hanya periksa sinyal PWM lalu keluar

Semua gerakan servo dibuat HALUS: perintah hanya mengubah sudut tujuan, lalu thread penggerak membawa servo ke sana
dengan kecepatan terbatas (bawaan 90 °/detik). Lonjakan arus servo jadi kecil, jadi tegangan tidak drop.

Langkah 1 (otomatis): tiap servo disapu dari sudut minimum ke maksimum (bawaan 0 -> 180) lalu kembali ke tengah.
Langkah 2 (terminal atau browser): cari sudut tengah/datar, arah putar, batas pulsa, lalu "simpan" ke config.py.
Motor TIDAK digerakkan oleh program ini.
"""
import argparse
import os
import threading
import time

import config as C
from kalibrasi_util import fungsi_pin, tulis_config

BANTUAN = """
Perintah:
  p 95  | t 80        servo pan / tilt ke sudut 0..180 (bergerak halus)
  p +5  | t -2        geser relatif
  v 30                kecepatan gerak servo (°/detik) untuk perintah berikutnya
  up 1500 | ut 1500   pulsa MENTAH dalam mikrodetik (cari batas pulsa servo, mis. 500..2500)
  pulsa 600 2400      pakai rentang pulsa ini untuk 0..180 derajat (SERVO_MIN/MAX_PULSE)
  sapu | sapu p | sapu t   ulangi sapuan penuh
  tengah              sudut pan sekarang  = PAN_SERVO_TENGAH  (kamera lurus ke depan robot)
  datar               sudut tilt sekarang = TILT_SERVO_DATAR  (kamera horizontal)
  arah                cek PAN_TERBALIK / TILT_TERBALIK
  cek                 periksa sinyal PWM (fungsi pin, period, duty, enable)
  hasil               tampilkan baris config.py
  simpan              tulis hasil ke config.py (cadangan: config.py.bak)
  lepas               matikan pulsa (servo lemas)       ?  bantuan      q  keluar
"""

HALAMAN = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Kalibrasi Servo</title>
<style>
body{margin:0;background:#111;color:#ddd;font-family:sans-serif;text-align:center}
img{width:100%;max-width:640px;background:#000;display:block;margin:6px auto}
#st{font-size:14px;margin:6px;min-height:1.3em}
.b{max-width:640px;margin:8px auto;padding:6px;background:#1c1c1c;border-radius:10px}
input[type=range]{width:92%}
button{font-size:16px;padding:9px 13px;margin:3px;border:0;border-radius:8px;background:#37474f;color:#fff}
.s{background:#2e7d32}.w{background:#c62828}
h3{margin:4px 0;font-size:16px}
</style></head><body>
<div id="st">menghubungkan...</div>
<img src="/video" alt="kamera">
<div class="b"><h3>PAN (bawah): <span id="vp">-</span>&deg;</h3>
<input type="range" id="rp" min="0" max="180" step="1" oninput="geser('pan',this.value)"><br>
<button onclick="rel('pan',-5)">-5</button><button onclick="rel('pan',-1)">-1</button>
<button onclick="rel('pan',1)">+1</button><button onclick="rel('pan',5)">+5</button>
<button onclick="cmd({aksi:'sapu',servo:'pan'})">sapu 0-180</button>
<button class="s" onclick="cmd({aksi:'tengah'})">jadikan TENGAH</button></div>
<div class="b"><h3>TILT (atas): <span id="vt">-</span>&deg;</h3>
<input type="range" id="rt" min="0" max="180" step="1" oninput="geser('tilt',this.value)"><br>
<button onclick="rel('tilt',-5)">-5</button><button onclick="rel('tilt',-1)">-1</button>
<button onclick="rel('tilt',1)">+1</button><button onclick="rel('tilt',5)">+5</button>
<button onclick="cmd({aksi:'sapu',servo:'tilt'})">sapu 0-180</button>
<button class="s" onclick="cmd({aksi:'datar'})">jadikan DATAR</button></div>
<div class="b"><span id="hs"></span><br>
<button class="s" onclick="if(confirm('Tulis hasil ke config.py?'))cmd({aksi:'simpan'})">SIMPAN ke config.py</button>
<button class="w" onclick="cmd({aksi:'lepas'})">lepas servo</button></div>
<script>
let tGeser=0,kirimT=null,sibuk={pan:0,tilt:0};
function cmd(d){return fetch('/cmd',{method:'POST',body:JSON.stringify(d)}).then(r=>r.json()).then(tampil)}
function geser(s,v){sibuk[s]=Date.now();document.getElementById(s=='pan'?'vp':'vt').textContent=v;
  clearTimeout(kirimT);kirimT=setTimeout(()=>cmd({aksi:'set',servo:s,sudut:+v}),80)}
function rel(s,d){cmd({aksi:'rel',servo:s,delta:d})}
function tampil(d){document.getElementById('st').textContent=d.error?('ERROR: '+d.error):d.status;
  let i=d.info;if(!i)return;
  for(const [s,r,v] of [['pan','rp','vp'],['tilt','rt','vt']]){
    if(Date.now()-sibuk[s]>700){document.getElementById(r).value=i.tujuan[s];}
    document.getElementById(v).textContent=i.sudut[s].toFixed(0)+(i.mentah[s]?(' ('+i.mentah[s]+' us mentah)'):'');}
  document.getElementById('hs').textContent='PAN_SERVO_TENGAH='+i.hasil.PAN_SERVO_TENGAH+
    '  TILT_SERVO_DATAR='+i.hasil.TILT_SERVO_DATAR;}
function cek(){fetch('/status').then(r=>r.json()).then(tampil).catch(()=>{
  document.getElementById('st').textContent='program kalibrasi tidak terhubung'})}
setInterval(cek,500);cek();
</script></body></html>""".encode()


class ServoDummy:
    """Pengganti servo untuk uji di laptop (--dummy)."""

    def __init__(self, nama, sudut, min_pulse, max_pulse):
        self.nama, self.min_pulse, self.max_pulse = nama, min_pulse, max_pulse
        self.min_ubah, self._sudut, self.dir = 0.0, None, None
        self.angle = sudut

    def pulse_ns(self, ns):
        self._ns = ns

    @property
    def angle(self):
        return self._sudut

    @angle.setter
    def angle(self, a):
        self._sudut = max(0.0, min(180.0, float(a)))
        self.pulse_ns((self.min_pulse + (self.max_pulse - self.min_pulse) * self._sudut / 180) * 1e9)

    def lepas(self):
        pass

    close = lepas


class Kalibrasi:
    """Pemegang 2 servo + thread penggerak halus. Perintah hanya mengubah self.tujuan."""

    def __init__(self, dummy=False):
        self.hasil = {"PAN_SERVO_TENGAH": C.PAN_SERVO_TENGAH, "TILT_SERVO_DATAR": C.TILT_SERVO_DATAR,
                      "PAN_TERBALIK": C.PAN_TERBALIK, "TILT_TERBALIK": C.TILT_TERBALIK,
                      "SERVO_MIN_PULSE": C.SERVO_MIN_PULSE, "SERVO_MAX_PULSE": C.SERVO_MAX_PULSE}
        if dummy:
            self.servo = {"pan": ServoDummy("pan", C.PAN_SERVO_TENGAH, C.SERVO_MIN_PULSE, C.SERVO_MAX_PULSE),
                          "tilt": ServoDummy("tilt", C.TILT_SERVO_DATAR, C.SERVO_MIN_PULSE, C.SERVO_MAX_PULSE)}
        else:
            from hardware import buat_servo_kamera
            p, t = buat_servo_kamera(C.PAN_SERVO_TENGAH, C.TILT_SERVO_DATAR)
            self.servo = {"pan": p, "tilt": t}
        for s in self.servo.values():
            s.min_ubah = 0.0                       # kalibrasi: setiap perubahan dikirim
        self.tujuan = {n: s.angle for n, s in self.servo.items()}
        self.mentah = {"pan": None, "tilt": None}  # mikrodetik kalau sedang mode pulsa mentah
        self.kecepatan = 90.0                      # °/detik
        self.lock = threading.RLock()
        self.sapu_jalan = False
        self._hidup = True
        threading.Thread(target=self._penggerak, daemon=True).start()

    # ---------- thread penggerak: bawa servo ke tujuan dengan kecepatan terbatas ----------
    def _penggerak(self, dt=0.01):
        while self._hidup:
            with self.lock:
                for n, s in self.servo.items():
                    if self.mentah[n] is not None:
                        continue
                    e = self.tujuan[n] - s.angle
                    if abs(e) > 0.05:
                        langkah = self.kecepatan * dt
                        s.angle = s.angle + max(-langkah, min(langkah, e))
            time.sleep(dt)

    def ke(self, nama, sudut, tunggu=False):
        with self.lock:
            self.tujuan[nama] = max(0.0, min(180.0, float(sudut)))
            if self.mentah[nama] is not None:      # keluar dari mode pulsa mentah: mulai dari sudut terakhir
                self.mentah[nama] = None
                self.servo[nama].angle = self.servo[nama].angle
        if tunggu:
            self.tunggu(nama)

    def tunggu(self, nama):
        while abs(self.tujuan[nama] - self.servo[nama].angle) > 0.1:
            time.sleep(0.02)

    def berhenti(self):
        with self.lock:
            for n, s in self.servo.items():
                self.tujuan[n] = s.angle

    def pulsa_mentah(self, nama, us):
        with self.lock:
            self.mentah[nama] = int(us)
            self.servo[nama].pulse_ns(int(us) * 1000)

    def set_pulsa(self, lo_us, hi_us):
        with self.lock:
            for s in self.servo.values():
                s.min_pulse, s.max_pulse = lo_us / 1e6, hi_us / 1e6
                s.angle = s.angle
            self.hasil["SERVO_MIN_PULSE"], self.hasil["SERVO_MAX_PULSE"] = lo_us / 1e6, hi_us / 1e6
            self.mentah = {"pan": None, "tilt": None}

    def sapu(self, nama, lo=0, hi=180, kembali=None, kec=40.0):
        kembali = self.hasil["PAN_SERVO_TENGAH" if nama == "pan" else "TILT_SERVO_DATAR"] if kembali is None else kembali
        lama, self.sapu_jalan = self.kecepatan, True
        print(f"  sapu {nama}: {lo:.0f}° -> {hi:.0f}° -> {kembali:.0f}°   (Ctrl+C = berhenti)", flush=True)
        try:
            self.kecepatan = 90
            self.ke(nama, lo, tunggu=True)
            time.sleep(0.5)
            self.kecepatan = kec
            self.ke(nama, hi)
            batas = lo
            while abs(self.servo[nama].angle - hi) > 0.1:
                if self.servo[nama].angle >= batas:
                    print(f"    {self.servo[nama].angle:5.0f}°", flush=True)
                    batas += 30
                time.sleep(0.02)
            print(f"    {hi:5.0f}°", flush=True)
            time.sleep(0.5)
            self.kecepatan = 90
            self.ke(nama, kembali, tunggu=True)
        except KeyboardInterrupt:
            self.berhenti()
            print("  sapuan dihentikan")
        finally:
            self.kecepatan, self.sapu_jalan = lama, False

    def status(self):
        def satu(n):
            m = self.mentah[n]
            return f"{n} {self.servo[n].angle:5.1f}°" + (f" ({m} µs mentah)" if m is not None else "")
        return satu("pan") + " | " + satu("tilt")

    def info(self):
        return {"sudut": {n: s.angle for n, s in self.servo.items()}, "tujuan": dict(self.tujuan),
                "mentah": dict(self.mentah), "hasil": dict(self.hasil)}

    def close(self):
        self._hidup = False
        time.sleep(0.03)
        for s in self.servo.values():
            s.close()

    # ---------- perintah dari browser ----------
    def perintah_web(self, d):
        a, n = d.get("aksi"), d.get("servo")
        if a == "set" and n in self.servo:
            self.ke(n, d["sudut"])
        elif a == "rel" and n in self.servo:
            self.ke(n, self.tujuan[n] + float(d["delta"]))
        elif a == "sapu" and n in self.servo and not self.sapu_jalan:
            threading.Thread(target=self.sapu, args=(n,), daemon=True).start()
        elif a == "tengah":
            self.hasil["PAN_SERVO_TENGAH"] = round(self.servo["pan"].angle)
        elif a == "datar":
            self.hasil["TILT_SERVO_DATAR"] = round(self.servo["tilt"].angle)
        elif a == "simpan":
            tulis_config(self.hasil)
        elif a == "lepas":
            for s in self.servo.values():
                s.lepas()
        return {}


def cek_pwm(kal):
    """Periksa apakah sinyal benar-benar keluar dari PWM hardware."""
    ok = True
    print("\n== Cek sinyal servo ==")
    for nama, pin in (("pan", C.SERVO_PAN_PIN), ("tilt", C.SERVO_TILT_PIN)):
        f = fungsi_pin(pin)
        if f is None:
            print(f"  {nama} GPIO {pin}: (pinctrl/raspi-gpio tidak ada, fungsi pin tidak dicek)")
        else:
            pwm = "PWM" in f.upper()
            ok &= pwm
            print(f"  {nama} GPIO {pin}: {f}" + ("" if pwm else
                  "   <-- BUKAN PWM! overlay belum aktif: bash aktifkan_pwm_hw.sh lalu reboot"))
        s = kal.servo[nama]
        if getattr(s, "dir", None):
            baca = {}
            for k in ("period", "duty_cycle", "enable"):
                try:
                    baca[k] = open(os.path.join(s.dir, k)).read().strip()
                except OSError as e:
                    baca[k] = f"? ({e.__class__.__name__})"
            d = baca["duty_cycle"]
            us = f" (= {int(d) / 1000:.0f} µs)" if d.isdigit() else ""
            print(f"     {s.dir}: period {baca['period']} ns, duty {d} ns{us}, enable {baca['enable']}")
            if baca.get("enable") != "1":
                ok = False
                print("     <-- pulsa MATI (enable 0)")
    if C.SERVO_TILT_PIN == 13:
        print("  Kabel sinyal: pan -> pin fisik 32, tilt -> pin fisik 33. GND servo disatukan dengan GND Pi.")
    print("  Sinyal OK." if ok else "  ADA MASALAH, lihat tanda <-- di atas.")
    print("  Kalau sinyal OK tapi servo tetap tidak menurut / bergetar: cek catu daya servo (5-6 V, minimal 2 A untuk\n"
          "  dua servo, regulator sendiri), dan GND bersama. Servo berhenti/reset saat bergerak = tegangan drop.")
    return ok


def interaktif(kal):
    print(BANTUAN)
    h = kal.hasil
    while True:
        try:
            cmd = input(f"[{kal.status()}] > ").strip().lower().replace("+", " +").replace("-", " -").split()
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
            elif c in ("p", "t") and arg:
                n = "pan" if c == "p" else "tilt"
                v = float("".join(arg))
                try:
                    kal.ke(n, kal.tujuan[n] + v if arg[0][0] in "+-" else v, tunggu=True)
                except KeyboardInterrupt:
                    kal.berhenti()
            elif c == "v" and arg:
                kal.kecepatan = max(5.0, min(400.0, float(arg[0])))
                print(f"  kecepatan servo {kal.kecepatan:.0f} °/detik")
            elif c in ("up", "ut") and arg:
                kal.pulsa_mentah("pan" if c == "up" else "tilt", float(arg[0]))
            elif c == "pulsa" and len(arg) == 2:
                kal.set_pulsa(float(arg[0]), float(arg[1]))
                print(f"  0° = {float(arg[0]):.0f} µs, 180° = {float(arg[1]):.0f} µs")
            elif c == "sapu":
                if not arg or arg[0] == "p":
                    kal.sapu("pan")
                if not arg or arg[0] == "t":
                    kal.sapu("tilt")
            elif c == "tengah":
                h["PAN_SERVO_TENGAH"] = round(kal.servo["pan"].angle)
                print(f"  PAN_SERVO_TENGAH = {h['PAN_SERVO_TENGAH']}")
            elif c == "datar":
                h["TILT_SERVO_DATAR"] = round(kal.servo["tilt"].angle)
                print(f"  TILT_SERVO_DATAR = {h['TILT_SERVO_DATAR']}")
            elif c == "arah":
                kal.ke("tilt", h["TILT_SERVO_DATAR"], tunggu=True)
                kal.ke("pan", h["PAN_SERVO_TENGAH"] + 30, tunggu=True)
                j = input("  Kamera menoleh ke KANAN robot (dilihat dari belakang robot)? [y/n] ").strip().lower()
                h["PAN_TERBALIK"] = j != "y"
                kal.ke("pan", h["PAN_SERVO_TENGAH"], tunggu=True)
                kal.ke("tilt", h["TILT_SERVO_DATAR"] + 30, tunggu=True)
                j = input("  Kamera MENUNDUK ke tanah? [y/n] ").strip().lower()
                h["TILT_TERBALIK"] = j != "y"
                kal.ke("tilt", h["TILT_SERVO_DATAR"], tunggu=True)
                print(f"  PAN_TERBALIK = {h['PAN_TERBALIK']}, TILT_TERBALIK = {h['TILT_TERBALIK']}")
            elif c == "cek":
                cek_pwm(kal)
            elif c == "hasil":
                for k, v in h.items():
                    print(f"  {k} = {v!r}")
            elif c == "simpan":
                tulis_config(h)
            elif c == "lepas":
                for s in kal.servo.values():
                    s.lepas()
                print("  pulsa dimatikan (servo lemas); perintah p/t berikutnya menyalakan lagi")
            else:
                print("  perintah tidak dikenal, ketik ? untuk bantuan")
        except ValueError:
            print("  angka tidak valid")


def mulai_stream(kal, port):
    import cv2
    from stream import MjpegStream
    from webcam import buka_kamera
    srv = MjpegStream(port, halaman=HALAMAN, perintah=kal.perintah_web, info=kal.info)
    srv.status = "KALIBRASI SERVO"

    def status_loop():
        while kal._hidup:
            srv.status = "KALIBRASI SERVO | " + kal.status() + ("" if cap_ok else " | kamera tidak terbuka")
            time.sleep(0.2)

    cap_ok = True
    threading.Thread(target=status_loop, daemon=True).start()
    try:
        cap, _ = buka_kamera(C.CAMERA_INDEX, C.FRAME_W, C.FRAME_H, C.CAMERA_FPS)
    except RuntimeError as e:
        print(f"PERINGATAN: kamera tidak bisa dibuka ({e}); halaman web tetap bisa menggerakkan servo.")
        cap_ok = False
        return srv, None

    def loop():
        while kal._hidup:
            ok, f = cap.read()
            if not ok or not srv.ditonton:
                time.sleep(0.05)
                continue
            f = cv2.resize(f, (640, 480))
            h, w = f.shape[:2]
            # garis tegak = arah lurus (PAN_SERVO_TENGAH), garis datar = cakrawala saat kamera horizontal
            cv2.line(f, (w // 2, 0), (w // 2, h), (0, 255, 255), 1)
            cv2.line(f, (0, h // 2), (w, h // 2), (0, 255, 255), 1)
            cv2.circle(f, (w // 2, h // 2), 12, (0, 255, 255), 1)
            srv.update(f)

    threading.Thread(target=loop, daemon=True).start()
    return srv, cap


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stream", type=int, nargs="?", const=8080, default=None, metavar="PORT")
    ap.add_argument("--batas", type=float, nargs=2, default=(0, 180), metavar=("MIN", "MAKS"))
    ap.add_argument("--tanpa-sapu", action="store_true")
    ap.add_argument("--cek", action="store_true", help="hanya periksa sinyal PWM")
    ap.add_argument("--dummy", action="store_true", help="tanpa servo (uji di laptop)")
    a = ap.parse_args()

    kal = Kalibrasi(a.dummy)
    srv = cap = None
    try:
        if not a.dummy:
            cek_pwm(kal)
        if a.cek:
            return
        if a.stream:
            srv, cap = mulai_stream(kal, a.stream)
        if not a.tanpa_sapu:
            lo, hi = a.batas
            print(f"\nLANGKAH 1: sapuan penuh {lo:.0f}..{hi:.0f}°. Awasi kamera; kalau braket membentur, "
                  "tekan Ctrl+C dan ulangi dengan --batas.")
            kal.sapu("pan", lo, hi)
            kal.sapu("tilt", lo, hi)
        print("\nLANGKAH 2: mode interaktif" + (" (atau pakai slider di browser)" if srv else ""))
        print("  - PAN_SERVO_TENGAH : putar pan sampai garis tegak lurus dengan arah depan robot -> 'tengah'")
        print("  - TILT_SERVO_DATAR : benda setinggi lensa kamera (±CAM_TINGGI_CM) beberapa meter di depan harus tepat\n"
              "    di garis datar -> 'datar'  (atau pakai waterpass di kamera)")
        print("  - servo mendengung di ujung 0°/180°: cari batas dengan 'up 600', 'up 2400', lalu 'pulsa 600 2400'")
        interaktif(kal)
    finally:
        kal.close()
        if cap is not None:
            cap.release()
        if srv is not None:
            srv.close()


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as e:
        raise SystemExit(f"\nERROR: {e}")
