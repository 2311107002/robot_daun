"""
Bandingkan pengendali P / PI / PID di simulator (tanpa robot, tanpa YOLO).
Setiap kombinasi dijalankan pada beberapa seed (susunan daun berbeda), lalu hasilnya digabung.

  python -m kendali.bandingkan_sim                         # default: 1, 2, 4 FPS; motor seimbang & tidak seimbang
  python -m kendali.bandingkan_sim --fps 2 --seed 5 --durasi 400
  python -m kendali.bandingkan_sim --mode P PID --motor-kanan 0.85

Kolom tugas: daun = daun yang berhasil dibawa ke mark (total semua seed), tabrak = menabrak saat maju.
Kolom kendali: lihat kendali/metrik.py.
"""
import argparse

import sim
from kendali import metrik


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", nargs="+", default=["P", "PI", "PID"])
    ap.add_argument("--fps", nargs="+", type=float, default=[1, 2, 4])
    ap.add_argument("--motor-kanan", nargs="+", type=float, default=[1.0, 0.85])
    ap.add_argument("--seed", type=int, default=4, help="jumlah seed per kombinasi")
    ap.add_argument("--durasi", type=float, default=300)
    a = ap.parse_args()

    for mk in a.motor_kanan:
        for fps in a.fps:
            hasil, tugas = [], []
            for mode in a.mode:
                rows, daun, total, tabrak = [], 0, 0, 0
                t_geser = 0.0
                for seed in range(1, a.seed + 1):
                    r = sim.main(["--tanpa-video", "--diam", "--kendali", mode, "--fps", str(fps), "--seed", str(seed),
                                  "--durasi", str(a.durasi), "--motor-kanan", str(mk)])
                    log = r["log_kendali"]
                    rows += [dict(x, t=x["t"] + t_geser) for x in log]   # sambung log antar-seed tanpa tumpang tindih
                    t_geser += a.durasi + 10
                    daun, total, tabrak = daun + r["daun"], total + r["total_daun"], tabrak + r["tabrakan"]
                hasil.append((mode, metrik.hitung(rows)))
                tugas.append(f"{mode}: daun {daun}/{total}, tabrak {tabrak}")
            print(f"\n=== {fps:g} FPS | motor kanan x{mk:g} | {a.seed} seed x {a.durasi:.0f} s ===")
            print(metrik.tabel(hasil))
            print("tugas  -> " + " | ".join(tugas))


if __name__ == "__main__":
    main()
