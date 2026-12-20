"""
PROGRAM UTAMA ROBOT PENGUMPUL DAUN (Raspberry Pi 3B+)

  kamera C270 (pan-tilt) -> YOLOv8n NCNN (daun, mark, Manusia, Object) -> geometri (arah & jarak)
  -> state machine (behavior.py) -> eksekutor gerak (motion.py) -> driver motor & servo (hardware.py)

Contoh:
  python main.py                              # jalan penuh (hardware sesuai config.HARDWARE)
  python main.py --hardware dummy --show      # uji tanpa motor/servo, tampilkan jendela (butuh monitor/VNC)
  python main.py --stream                     # tampilan kamera di browser laptop/HP: http://<ip-pi>:8080
  python main.py --stream --tunda 15 --tunggu-kamera --log auto   # mode otomatis (dipakai robot.service)
  python main.py --record misi.mp4            # rekam video + overlay (bukti untuk laporan)
  python main.py --source video.mp4 --hardware dummy --pose 0,30   # uji dari file video, kamera diam
"""
import argparse
import csv
import os
import threading
import time
from collections import Counter
from pathlib import Path

import cv2

import config as C
from behavior import Brain
from camera_ctrl import PanTiltController
from detector import DualDetector
from geometry import CameraModel, Odometry, to_targets
from hardware import make_hardware
from motion import Motion
from webcam import buka_kamera

HERE = Path(__file__).resolve().parent


class CameraThread:
    """Membaca webcam terus-menerus; read() mengembalikan frame TERBARU beserta waktu pengambilannya.

    Thread hanya memanggil grab() (ambil frame dari USB, murah). Decode MJPEG -> gambar (retrieve(), mahal di Pi 3)
    baru dilakukan saat main loop benar-benar butuh frame. Dulu SEMUA frame (30 fps) di-decode walau YOLO hanya
    memakai 2-5 per detik -> satu core CPU habis untuk decode dan YOLO jadi lebih lambat.
    """

    def __init__(self, index, w, h, fps=30):
        self.cap, _ = buka_kamera(index, w, h, fps)
        self.t, self.ok = 0.0, True
        self.lock = threading.Lock()
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self.ok:
            with self.lock:
                ok = self.cap.grab()
                if ok:
                    self.t = time.monotonic()
            if not ok:
                time.sleep(0.05)
            else:
                time.sleep(0.001)          # beri kesempatan read() mengambil lock

    def read(self, newer_than=0.0, timeout=2.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            with self.lock:
                if self.t > newer_than:
                    ok, f = self.cap.retrieve()
                    if ok and f is not None:
                        return f, self.t
            time.sleep(0.005)
        return None, 0.0

    def release(self):
        self.ok = False
        self.cap.release()


class VideoSource:
    def __init__(self, path):
        self.cap = cv2.VideoCapture(str(path))

    def read(self, newer_than=0.0, timeout=0):
        ok, f = self.cap.read()
        return (f, time.monotonic()) if ok else (None, 0.0)

    def release(self):
        self.cap.release()


def buka_kamera_thread(tunggu, stream=None):
    """Buka webcam. tunggu=True: coba lagi tiap 3 detik sampai berhasil (webcam kadang belum siap saat boot)."""
    pesan_lama = None
    while True:
        try:
            cam = CameraThread(C.CAMERA_INDEX, C.FRAME_W, C.FRAME_H, C.CAMERA_FPS)
            if stream:
                stream.status = "kamera siap"
            return cam
        except RuntimeError as e:
            if not tunggu:
                raise
            if str(e) != pesan_lama:
                print(f"{e}\n  -> mencoba lagi tiap 3 detik...", flush=True)
                pesan_lama = str(e)
            if stream:
                stream.status = "KAMERA BELUM BISA DIBUKA (mencoba lagi): " + str(e).splitlines()[0]
            time.sleep(3)


def draw_overlay(frame, targets, brain, pan, tilt, fps, motion, info="", fps_loop=0.0):
    # frame kecil (mis. 320x240) diperbesar dulu supaya teks overlay tetap terbaca di browser/video
    s = 640 / frame.shape[1] if frame.shape[1] < 640 else 1.0
    if s != 1.0:
        frame = cv2.resize(frame, None, fx=s, fy=s, interpolation=cv2.INTER_LINEAR)
    for t in targets:
        x1, y1, x2, y2 = (int(v * s) for v in t.box)
        col = DualDetector.COLORS.get(t.label, (255, 255, 255))
        thick = 3 if brain.lock_target is t else 1
        cv2.rectangle(frame, (x1, y1), (x2, y2), col, thick)
        d = f"{t.dist:.0f}cm" if t.dist < 1e6 else "jauh"
        cv2.putText(frame, f"{t.label} {d} {t.bearing:+.0f}", (x1, max(12, y1 - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)
    k = brain.kendali_terakhir
    lines = [f"{fps_loop:.1f} FPS (proses {fps:.1f})  {brain.state}  rake: {brain.daun_count}/{C.DAUN_PER_TRIP}",
             f"pan {pan:+.0f}  tilt {tilt:+.0f}  motor {motion.command}  {motion.action_name}"]
    if k:
        lines.append(f"{k['mode']}: e {k['e']:+.1f}  P {k['p']:+.1f}  I {k['i']:+.1f}  D {k['d']:+.1f}  u {k['u']:+.1f}")
    if info:
        cv2.putText(frame, info, (8, frame.shape[0] - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 5, cv2.LINE_AA)
        cv2.putText(frame, info, (8, frame.shape[0] - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (60, 60, 255), 2, cv2.LINE_AA)
    for i, s in enumerate(lines):
        cv2.putText(frame, s, (8, 20 + 20 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(frame, s, (8, 20 + 20 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1, cv2.LINE_AA)
    return frame


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hardware", default=None, choices=["gpio", "esp32", "dummy"])
    ap.add_argument("--serial", default=None, help="port ESP32 (kalau --hardware esp32)")
    ap.add_argument("--source", default=None, help="file video untuk uji (default: webcam)")
    ap.add_argument("--pose", default=None, help="kunci kamera di 'pan,tilt' (uji dengan video)")
    ap.add_argument("--show", action="store_true", help="jendela kamera di layar Pi (monitor/VNC)")
    ap.add_argument("--stream", type=int, nargs="?", const=8080, default=None, metavar="PORT",
                    help="siarkan kamera ke browser: http://<ip-pi>:PORT (default 8080)")
    ap.add_argument("--record", default=None)
    ap.add_argument("--log", default="log_misi.csv", help="'auto' = logs/misi_<tanggal_jam>.csv")
    ap.add_argument("--tunda", type=float, default=0, help="tunggu N detik (motor diam) sebelum robot mulai bergerak")
    ap.add_argument("--tunggu-kamera", action="store_true", help="kalau kamera gagal, coba lagi terus (mode otomatis)")
    ap.add_argument("--no-coco", action="store_true")
    ap.add_argument("--max-frames", type=int, default=0)
    a = ap.parse_args()
    if a.show and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        print("PERINGATAN: --show butuh layar (monitor/VNC), tidak ada di sesi SSH ini. Jendela dimatikan; "
              "pakai --stream untuk melihat kamera di browser.")
        a.show = False

    stream = None
    if a.stream:
        from stream import MjpegStream
        stream = MjpegStream(a.stream)
        stream.status = "memuat model YOLO..."
    det = DualDetector(HERE / C.CUSTOM_MODEL, None if (a.no_coco or not C.COCO_MODEL) else HERE / C.COCO_MODEL,
                       threads=C.THREADS, conf_custom=C.CONF_CUSTOM, conf_coco=C.CONF_COCO, iou=C.IOU_NMS,
                       object_classes=C.COCO_OBJECT_CLASSES, coco_every=C.COCO_EVERY)
    camera = CameraModel(C.FRAME_W, C.FRAME_H, C.CAM_DFOV_DEG, C.CAM_TINGGI_CM)
    src = VideoSource(a.source) if a.source else buka_kamera_thread(a.tunggu_kamera, stream)
    hw = make_hardware(a.hardware or ("dummy" if a.source else None), a.serial)
    odo = Odometry(C.SPEED_MAJU, C.KECEPATAN_CM_S, C.SPEED_PUTAR, C.PUTAR_DERAJAT_S)
    motion = Motion(hw, odo)
    motion.start_thread()
    ctrl = PanTiltController()
    fixed_pose = tuple(map(float, a.pose.split(","))) if a.pose else None
    if fixed_pose:
        ctrl.pan, ctrl.tilt = fixed_pose
    hw.set_camera(ctrl.pan, ctrl.tilt)
    brain = Brain(ctrl, motion, odo, time.monotonic)

    if a.log == "auto":
        (HERE / "logs").mkdir(exist_ok=True)
        a.log = str(HERE / "logs" / time.strftime("misi_%Y%m%d_%H%M%S.csv"))
    logf = open(a.log, "w", newline="")
    log = csv.writer(logf)
    log.writerow(["t", "fps", "fps_loop", "ms_deteksi", "state", "daun_di_rake", "pan", "tilt", "kiri", "kanan",
                  "n_daun", "n_mark", "n_manusia", "n_objek", "target", "target_cm", "target_deg", "odo_x", "odo_y", "odo_th",
                  "kendali", "e_deg", "p", "i", "d", "u_belok", "dt"])
    print(f"Kendali arah: {brain.pid_belok.mode} (KENDALI_MODE = {C.KENDALI_MODE!r})", flush=True)
    writer, fps, fps_loop, n, t_loop = None, 0.0, 0.0, 0, None
    t_servo, last_th, t0 = time.monotonic(), 0.0, time.monotonic()
    t_mulai = time.monotonic() + a.tunda if a.tunda > 0 else None     # hitung mundur sebelum bergerak
    tombol0 = stream.tombol if stream else 0
    if t_mulai and stream:
        stream.jeda = True
    sedang_jeda, motion_sudah_pause = False, False
    print(f"Robot mulai{f' dalam {a.tunda:.0f} detik' if t_mulai else ''}. Ctrl+C untuk berhenti.", flush=True)
    try:
        while True:
            frame, t_cap = src.read(newer_than=t_servo + C.SERVO_SETTLE_S)
            if frame is None:
                if a.source:
                    break
                print("PERINGATAN: frame kamera tidak datang")
                motion.stop()
                continue
            tic = time.perf_counter()
            if t_loop is not None:      # FPS loop = frame yang benar-benar diproses per detik (termasuk menunggu kamera/servo)
                f_now = 1 / max(tic - t_loop, 1e-3)
                fps_loop = 0.8 * fps_loop + 0.2 * f_now if fps_loop else f_now
            t_loop = tic
            pan, tilt = ctrl.pan, ctrl.tilt                     # pose kamera saat frame diambil
            dets = det(frame)
            targets = to_targets(dets, camera, pan, tilt)

            # ---- jeda: hitung mundur awal atau tombol JEDA di browser
            now = time.monotonic()
            if t_mulai is not None:
                if stream and stream.tombol != tombol0:      # tombol ditekan -> hitung mundur dibatalkan
                    t_mulai = None
                elif now >= t_mulai:
                    t_mulai = None
                    if stream:
                        stream.jeda = False
            jeda = stream.jeda if stream else t_mulai is not None
            if jeda != sedang_jeda:
                if jeda:
                    motion_sudah_pause = motion.paused       # mis. sedang TUNGGU manusia
                    motion.pause()
                elif not motion_sudah_pause:
                    motion.resume()
                sedang_jeda = jeda
                print("JEDA" if jeda else "LANJUT", flush=True)
            if not jeda:
                brain.update(targets)

            _, _, th = odo.pose(time.monotonic())
            body_turn, last_th = th - last_th, th
            if not fixed_pose and not jeda:
                new_pan, new_tilt = ctrl.update(brain.lock_target, body_turn)
                if hw.set_camera(new_pan, new_tilt):          # True hanya kalau servo benar-benar bergerak
                    t_servo = time.monotonic()

            ms = (time.perf_counter() - tic) * 1000
            fps = 0.8 * fps + 0.2 * (1000 / max(ms, 1)) if fps else 1000 / max(ms, 1)
            cnt = Counter(t.label for t in targets)
            lt = brain.lock_target
            x, y, th = odo.pose(time.monotonic())
            k = brain.kendali_terakhir
            log.writerow([round(time.monotonic() - t0, 2), round(fps, 2), round(fps_loop, 2), round(ms), brain.state,
                          brain.daun_count, round(pan), round(tilt), *motion.command,
                          cnt["daun"], cnt["mark"], cnt["Manusia"], cnt["Object"],
                          lt.label if lt else "", round(lt.dist) if lt and lt.dist < 1e6 else "",
                          round(lt.bearing) if lt else "", round(x), round(y), round(th),
                          *((k["mode"], round(k["e"], 2), round(k["p"], 2), round(k["i"], 2), round(k["d"], 2),
                             round(k["u"], 2), round(k["dt"], 3)) if k else [""] * 7)])
            n += 1
            info = (f"MULAI DALAM {t_mulai - now:.0f} s" if t_mulai is not None else "JEDA") if jeda else ""
            if stream:
                stream.status = (f"{info + ' | ' if info else ''}{brain.state} | {fps_loop:.1f} FPS | "
                                 f"daun di rake {brain.daun_count}/{C.DAUN_PER_TRIP} | motor {motion.command}")
            if a.show or a.record or (stream and stream.ditonton):
                vis = draw_overlay(frame, targets, brain, pan, tilt, fps, motion, info, fps_loop)
                if stream:
                    stream.update(vis)
                if a.record:
                    if writer is None:
                        writer = cv2.VideoWriter(a.record, cv2.VideoWriter_fourcc(*"mp4v"), 4, (vis.shape[1], vis.shape[0]))
                    writer.write(vis)
                if a.show:
                    cv2.imshow("robot", vis)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        break
            if a.max_frames and n >= a.max_frames:
                break
    except KeyboardInterrupt:
        pass
    finally:
        motion.stop_thread()
        hw.close()
        src.release()
        logf.close()
        if writer:
            writer.release()
        if a.show:
            cv2.destroyAllWindows()
        if stream:
            stream.close()
        print(f"Selesai: {n} frame, log di {a.log}")


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as e:
        raise SystemExit(f"\nERROR: {e}")
