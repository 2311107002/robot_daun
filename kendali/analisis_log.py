"""
Bandingkan kinerja pengendali dari log misi robot ASLI (file CSV hasil main.py).

  1) jalankan misi dengan KENDALI_MODE = "P"   -> python main.py --stream --log log_P.csv
  2) jalankan misi dengan KENDALI_MODE = "PID" -> python main.py --stream --log log_PID.csv
     (arena, susunan daun, dan posisi awal robot dibuat sama)
  3) python -m kendali.analisis_log log_P.csv log_PID.csv            # tabel
     python -m kendali.analisis_log log_P.csv log_PID.csv --grafik   # + grafik error (butuh matplotlib, di laptop)
"""
import argparse
import csv
from pathlib import Path

from .metrik import hitung, pecah_segmen, tabel


def baca(path):
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            if not r.get("kendali"):
                continue
            rows.append({"t": float(r["t"]), "state": r["state"], "mode": r["kendali"], "e": float(r["e_deg"]),
                         "u": float(r["u_belok"]), "p": float(r["p"]), "i": float(r["i"]), "d": float(r["d"]),
                         "dt": float(r["dt"])})
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log", nargs="+")
    ap.add_argument("--grafik", action="store_true", help="simpan grafik error per segmen (kendali_grafik.png)")
    a = ap.parse_args()

    data = []
    for p in a.log:
        rows = baca(p)
        mode = rows[0]["mode"] if rows else "?"
        data.append((f"{mode} ({Path(p).name})", rows))
    print(tabel([(n, hitung(r)) for n, r in data]))

    if a.grafik:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axs = plt.subplots(len(data), 1, figsize=(9, 3 * len(data)), sharex=True, squeeze=False)
        for ax, (nama, rows) in zip(axs[:, 0], data):
            for s in pecah_segmen(rows):
                t0 = s[0]["t"]
                ax.plot([r["t"] - t0 for r in s], [r["e"] for r in s], lw=1, alpha=0.7)
            ax.axhline(0, color="k", lw=0.8)
            ax.set_title(nama)
            ax.set_ylabel("error arah (°)")
        axs[-1, 0].set_xlabel("waktu sejak mulai mendekati target (s)")
        fig.tight_layout()
        fig.savefig("kendali_grafik.png", dpi=120)
        print("Grafik disimpan: kendali_grafik.png")


if __name__ == "__main__":
    main()
