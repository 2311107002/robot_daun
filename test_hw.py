"""
Uji & kalibrasi perangkat keras. ANGKAT RODA ROBOT dari lantai untuk tes motor pertama kali.

  python test_hw.py servo        # gerakkan pan-tilt, lalu mode interaktif untuk mencari sudut tengah/datar
  python test_hw.py motor        # tiap sisi sendiri-sendiri, lalu maju, mundur, putar kiri, putar kanan
  python test_hw.py pwm          # cari duty PWM terkecil yang membuat robot berjalan -> MOTOR_PWM_MIN (robot di lantai)
  python test_hw.py kalibrasi    # ukur KECEPATAN_CM_S dan PUTAR_DERAJAT_S (robot di lantai, siapkan meteran)
  python test_hw.py jarak        # cek perkiraan jarak & arah dari kamera (bandingkan dengan meteran)
"""
import sys
import time

import config as C
from hardware import camera_to_servo, make_hardware


def servo(hw):
    pans = list(range(int(C.PAN_MIN), int(C.PAN_MAX) + 1, 10)) + [int(C.PAN_MAX), 0]
    tilts = list(range(int(C.TILT_MIN), int(C.TILT_MAX) + 1, 5)) + [int(C.TILT_MAX), 0]
    print(f"Sapu pan {C.PAN_MIN}..{C.PAN_MAX}, lalu tilt {C.TILT_MIN}..{C.TILT_MAX} (sudut kamera, dalam batas kalibrasi)")
    for p in pans:
        hw.set_camera(p, 0)
        time.sleep(0.25)
    for t in tilts:
        hw.set_camera(0, t)
        time.sleep(0.25)
    print("\nMode interaktif — ketik sudut SERVO mentah (0..180):  p 95   |  t 80   |  q untuk keluar")
    print("Cari sudut pan saat kamera lurus ke depan  -> PAN_SERVO_TENGAH")
    print("Cari sudut tilt saat kamera tepat datar    -> TILT_SERVO_DATAR  (pakai waterpass / aplikasi level di HP)")
    sp, st = camera_to_servo(0, 0)
    while True:
        cmd = input(f"[servo pan={sp:.0f} tilt={st:.0f}] > ").strip().split()
        if not cmd or cmd[0] == "q":
            break
        try:
            v = float(cmd[1])
        except (IndexError, ValueError):
            continue
        if cmd[0] == "p":
            sp = v
        elif cmd[0] == "t":
            st = v
        # tulis langsung ke servo, melewati konversi sudut kamera
        if hasattr(hw, "pan"):
            hw.pan.angle, hw.tilt.angle = sp, st
        elif hasattr(hw, "ser"):
            hw.ser.write(f"S,{sp:.0f},{st:.0f}\n".encode())


def motor(hw):
    pin = lambda m: f"IN {m['maju']}/{m['mundur']}, EN {m['enable']}" if hasattr(hw, "left") else ""
    langkah = [
        (f"KIRI saja, maju       (GPIO {pin(C.MOTOR_KIRI)})", C.SPEED_MAJU, 0),
        (f"KANAN saja, maju      (GPIO {pin(C.MOTOR_KANAN)})", 0, C.SPEED_MAJU),
        ("maju", C.SPEED_MAJU, C.SPEED_MAJU), ("mundur", -C.SPEED_MAJU, -C.SPEED_MAJU),
        ("putar kiri", -C.SPEED_PUTAR, C.SPEED_PUTAR), ("putar kanan", C.SPEED_PUTAR, -C.SPEED_PUTAR)]
    for name, l, r in langkah:
        print(name)
        t0 = time.time()
        while time.time() - t0 < 1.0:
            hw.drive(l, r)                 # dikirim berulang (watchdog ESP32)
            time.sleep(0.1)
        hw.drive(0, 0)
        time.sleep(0.8)
    print("Kalau salah:\n"
          "  - yang berputar di langkah 'KIRI saja' ternyata roda kanan -> tukar isi MOTOR_KIRI <-> MOTOR_KANAN\n"
          "  - satu sisi berputar mundur saat 'maju' -> tukar angka 'maju' <-> 'mundur' sisi itu di config.py\n"
          "  - tidak bergerak sama sekali -> cek jumper ENA/ENB sudah dilepas & kabel EN tersambung, GND disatukan")


def pwm(hw):
    """Cari duty PWM terkecil yang membuat robot (dengan rake & beban lengkap) mulai BERJALAN di lantai."""
    print("Robot di LANTAI (bukan diangkat), rake terpasang, baterai penuh. Kompensasi zona mati dimatikan sementara.")
    simpan, C.MOTOR_PWM_MIN = C.MOTOR_PWM_MIN, 0
    hasil = {}
    try:
        for nama, arah in [("maju", (1, 1)), ("putar di tempat", (1, -1))]:
            input(f"\n[{nama}] Enter untuk mulai. Duty naik 5% tiap langkah.")
            for duty in range(20, 101, 5):
                t0 = time.time()
                while time.time() - t0 < 1.2:
                    hw.drive(duty * arah[0], duty * arah[1])
                    time.sleep(0.1)
                hw.drive(0, 0)
                if input(f"  duty {duty:3d}% -> robot {nama}? [y/N] ").strip().lower() == "y":
                    hasil[nama] = duty
                    break
    finally:
        C.MOTOR_PWM_MIN = simpan
        hw.drive(0, 0)
    if "maju" in hasil:
        saran = hasil["maju"]
        print(f"\nRobot mulai maju pada {hasil['maju']}% duty" +
              (f", mulai putar pada {hasil['putar di tempat']}%." if "putar di tempat" in hasil else "."))
        print(f"Isi di config.py:  MOTOR_PWM_MIN = {saran}")
        if "putar di tempat" in hasil and hasil["putar di tempat"] > saran:
            # cari SPEED_PUTAR yang menghasilkan duty putar minimum + 10% cadangan
            target = min(100, hasil["putar di tempat"] + 10)
            sp = 100 if saran >= 100 else round(max(0, (target - saran) / (100 - saran) * 100))
            print(f"                   SPEED_PUTAR  >= {sp}  (duty putar ±{target}%)")
        print("Lalu jalankan: python test_hw.py kalibrasi")
    else:
        print("\nRobot tidak bergerak sampai 100%: cek tegangan baterai, kabel motor, dan apakah rake menahan robot.")


def kalibrasi(hw):
    input(f"Letakkan robot di lantai, tandai posisi awal. Enter -> maju 3 detik pada SPEED_MAJU={C.SPEED_MAJU}")
    t0 = time.time()
    while time.time() - t0 < 3:
        hw.drive(C.SPEED_MAJU, C.SPEED_MAJU)
        time.sleep(0.1)
    hw.drive(0, 0)
    cm = float(input("Jarak tempuh (cm)? "))
    input(f"\nTandai arah robot. Enter -> putar kanan 2 detik pada SPEED_PUTAR={C.SPEED_PUTAR}")
    t0 = time.time()
    while time.time() - t0 < 2:
        hw.drive(C.SPEED_PUTAR, -C.SPEED_PUTAR)
        time.sleep(0.1)
    hw.drive(0, 0)
    deg = float(input("Sudut putar (derajat)? "))
    print(f"\nIsi di config.py:\n  KECEPATAN_CM_S  = {cm / 3:.1f}\n  PUTAR_DERAJAT_S = {deg / 2:.1f}")


def jarak(hw):
    import cv2
    from pathlib import Path
    from detector import DualDetector
    from geometry import CameraModel, to_targets
    here = Path(__file__).resolve().parent
    det = DualDetector(here / C.CUSTOM_MODEL, here / C.COCO_MODEL if C.COCO_MODEL else None, threads=C.THREADS,
                       object_classes=C.COCO_OBJECT_CLASSES, coco_every=1)
    cam = CameraModel(C.FRAME_W, C.FRAME_H, C.CAM_DFOV_DEG, C.CAM_TINGGI_CM)
    pan, tilt = float(input("pan (derajat, 0=depan)? ") or 0), float(input("tilt (derajat, + menunduk)? ") or 30)
    hw.set_camera(pan, tilt)
    from webcam import buka_kamera
    cap, _ = buka_kamera(C.CAMERA_INDEX, C.FRAME_W, C.FRAME_H, C.CAMERA_FPS)
    print("Letakkan daun/mark pada jarak yang diukur meteran (dari kaki tegak lurus di bawah lensa). Ctrl+C untuk berhenti.")
    try:
        while True:
            ok, f = cap.read()
            if not ok:
                continue
            ts = to_targets(det(f), cam, pan, tilt)
            print(" | ".join(f"{t.label}: {t.dist:.0f} cm, {t.bearing:+.0f} deg" for t in ts) or "-")
    except KeyboardInterrupt:
        cap.release()


if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) > 1 else "servo"
    hw = make_hardware()
    try:
        {"servo": servo, "motor": motor, "pwm": pwm, "kalibrasi": kalibrasi, "jarak": jarak}[mode](hw)
    finally:
        hw.close()
