"""
Ukur kecepatan model di Raspberry Pi (hasilnya bisa langsung dimasukkan ke laporan).
  python benchmark.py                # pakai gambar dummy
  python benchmark.py --image foto.jpg --runs 50
"""
import argparse
import platform
import subprocess
from pathlib import Path

import cv2
import numpy as np

import config as C
from detector import NcnnYolo

HERE = Path(__file__).resolve().parent

ap = argparse.ArgumentParser()
ap.add_argument("--image", default=None)
ap.add_argument("--runs", type=int, default=30)
ap.add_argument("--threads", type=int, default=C.THREADS)
a = ap.parse_args()

img = cv2.imread(a.image) if a.image else np.random.randint(0, 255, (C.FRAME_H, C.FRAME_W, 3), np.uint8)
print("Perangkat :", platform.machine(), platform.platform())
try:
    print("Suhu CPU  :", subprocess.check_output(["vcgencmd", "measure_temp"]).decode().strip())
    print("Throttled :", subprocess.check_output(["vcgencmd", "get_throttled"]).decode().strip(), "(0x0 = normal)")
except Exception:
    pass

total = 0.0
for name, path in [("daun_mark", C.CUSTOM_MODEL), ("coco", C.COCO_MODEL)]:
    if not path:
        continue
    m = NcnnYolo(HERE / path, threads=a.threads)
    for _ in range(3):
        m(img)                                  # pemanasan
    t = []
    for _ in range(a.runs):
        m(img)
        t.append(m.last_ms)
    med = float(np.median(t))
    total += med if name == "daun_mark" else med / C.COCO_EVERY
    print(f"{name:10s} input {m.imgsz}x{m.imgsz} | median {med:7.1f} ms | min {min(t):7.1f} | max {max(t):7.1f} | {1000 / med:5.2f} FPS")

print(f"\nPerkiraan loop lengkap (COCO tiap {C.COCO_EVERY} frame): ~{total:.0f} ms/frame = {1000 / total:.2f} FPS")
