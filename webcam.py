"""
Membuka webcam USB (Logitech C270) dengan aman.
Kalau CAMERA_INDEX di config.py gagal, nomor /dev/video lain dicoba otomatis.
Kalau semua gagal, pesan error menjelaskan penyebabnya (tidak terdeteksi / izin / dipakai program lain).

Cek manual:  python webcam.py      (juga mengukur FPS asli webcam pada resolusi di config.py)
"""
import glob
import os
import re

import cv2

# perangkat video bawaan Raspberry Pi (codec/ISP), bukan kamera
BUKAN_KAMERA = ("bcm2835", "rpivid", "unicam", "pispbe", "rp1-cfe")


def daftar_kamera():
    """[(nomor, nama)] semua /dev/videoN yang dikenali sistem."""
    out = []
    for d in glob.glob("/sys/class/video4linux/video*"):
        m = re.search(r"video(\d+)$", d)
        try:
            nama = open(os.path.join(d, "name")).read().strip()
        except OSError:
            nama = "?"
        if m:
            out.append((int(m.group(1)), nama))
    return sorted(out)


def buka_kamera(index, w, h, fps=30):
    semua = daftar_kamera()
    kandidat = [index] + [i for i, n in semua if i != index and not n.lower().startswith(BUKAN_KAMERA)]
    masalah = []
    for i in kandidat:
        dev = f"/dev/video{i}"
        if not os.path.exists(dev):
            masalah.append(f"{dev} tidak ada")
            continue
        if not os.access(dev, os.R_OK | os.W_OK):
            masalah.append(f"{dev}: tidak punya izin (user belum masuk grup 'video')")
            continue
        cap = cv2.VideoCapture(i, cv2.CAP_V4L2)
        if cap.isOpened():
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
            cap.set(cv2.CAP_PROP_FPS, fps)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            for _ in range(10):                      # beberapa frame pertama kadang kosong
                ok, f = cap.read()
                if ok and f is not None:
                    nama = dict(semua).get(i, "?")
                    fourcc = int(cap.get(cv2.CAP_PROP_FOURCC)).to_bytes(4, "little").decode(errors="replace")
                    print(f"Kamera: {dev} ({nama}) {f.shape[1]}x{f.shape[0]} {fourcc}")
                    if (f.shape[1], f.shape[0]) != (w, h):
                        print(f"  PERINGATAN: diminta {w}x{h}, webcam memberi {f.shape[1]}x{f.shape[0]}. "
                              f"Isi FRAME_W, FRAME_H = {f.shape[1]}, {f.shape[0]} di config.py (geometri jarak memakainya)")
                    if i != index:
                        print(f"  (CAMERA_INDEX={index} gagal; isi CAMERA_INDEX = {i} di config.py)")
                    return cap, i
        cap.release()
        masalah.append(f"{dev}: tidak bisa dibuka / tidak mengirim gambar (mungkin dipakai program lain)")

    pesan = ["Webcam tidak bisa dibuka."]
    if not [n for _, n in semua if not n.lower().startswith(BUKAN_KAMERA)]:
        pesan.append("  -> Tidak ada webcam USB yang terdeteksi. Cek kabel/port USB, lalu jalankan: lsusb")
    pesan += [f"  - {m}" for m in masalah]
    if any("izin" in m for m in masalah):
        pesan.append("  -> Jalankan: sudo usermod -aG video $USER   lalu sudo reboot")
    if any("dipakai" in m for m in masalah):
        pesan.append("  -> Cek program lain yang memakai kamera: sudo fuser -v /dev/video*   (tutup, lalu coba lagi)")
    pesan.append("  Perangkat video yang dikenali: " + (", ".join(f"video{i}={n}" for i, n in semua) or "tidak ada"))
    raise RuntimeError("\n".join(pesan))


if __name__ == "__main__":
    import time
    import config as C
    cap, i = buka_kamera(C.CAMERA_INDEX, C.FRAME_W, C.FRAME_H, C.CAMERA_FPS)
    ok, f = cap.read()
    if ok:
        cv2.imwrite("tes_kamera.jpg", f)
        print("Berhasil. Gambar disimpan: tes_kamera.jpg")
    n, t0 = 0, time.perf_counter()
    while time.perf_counter() - t0 < 3:
        n += cap.grab()
    fps = n / (time.perf_counter() - t0)
    print(f"FPS asli webcam (tanpa YOLO): {fps:.1f}")
    if fps < 15:
        print("  -> rendah. Biasanya karena ruangan gelap (C270 memperpanjang waktu exposure). Coba lebih terang, atau\n"
              "     v4l2-ctl -d /dev/video%d -c exposure_dynamic_framerate=0  (nama kontrol bisa berbeda: v4l2-ctl -l)" % i)
    cap.release()
