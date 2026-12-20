"""
Ukuran kinerja pengendali arah (dipakai log robot asli maupun simulator).

Input: daftar baris {t, state, e, u}, satu baris per update pengendali (hanya saat pengendali aktif).
Data dipecah menjadi "segmen": satu kali pendekatan ke target tanpa jeda / reset.

  IAE        integral |error| dt  (derajat·detik)  -> makin kecil makin baik (lebih cepat & tepat lurus)
  RMS e      akar rata-rata error kuadrat (derajat)
  |e| akhir  rata-rata |error| di 1 detik terakhir tiap segmen (sisa error / steady-state)
  overshoot  rata-rata simpangan ke sisi berlawanan setelah error pertama kali melewati 0 (derajat)
  zig-zag    jumlah pergantian tanda error (|e| > 2°) per menit kendali -> makin kecil makin halus
  |u| rata2  rata-rata besar koreksi belok (% PWM) -> "usaha" pengendali
"""
import math


def pecah_segmen(rows, jeda_maks=1.5):
    seg, out, lama = [], [], None
    for r in rows:
        baru = (lama is None or r["state"] != lama["state"] or r["t"] - lama["t"] > jeda_maks
                or r.get("dt", 1.0) == 0.0)
        if baru and seg:
            out.append(seg)
            seg = []
        seg.append(r)
        lama = r
    if seg:
        out.append(seg)
    return [s for s in out if len(s) >= 3]


def hitung(rows):
    segs = pecah_segmen(rows)
    if not segs:
        return None
    iae = sq = n = durasi = 0.0
    tanda_ganti, akhir, overs, u_abs = 0, [], [], []
    for s in segs:
        for a, b in zip(s, s[1:]):
            dt = b["t"] - a["t"]
            iae += abs(a["e"]) * dt
            durasi += dt
            if abs(a["e"]) > 2 and abs(b["e"]) > 2 and a["e"] * b["e"] < 0:
                tanda_ganti += 1
        for r in s:
            sq += r["e"] ** 2
            n += 1
            u_abs.append(abs(r["u"]))
        t_akhir = s[-1]["t"]
        akhir += [abs(r["e"]) for r in s if t_akhir - r["t"] <= 1.0]
        e0 = s[0]["e"]
        if abs(e0) > 5:
            lewat = [r["e"] for r in s if r["e"] * e0 < 0]
            overs.append(max((abs(x) for x in lewat), default=0.0))
    return {
        "segmen": len(segs),
        "durasi_s": durasi,
        "IAE": iae,
        "IAE_per_s": iae / durasi if durasi else 0.0,
        "RMS_e": math.sqrt(sq / n),
        "e_akhir": sum(akhir) / len(akhir) if akhir else 0.0,
        "overshoot": sum(overs) / len(overs) if overs else 0.0,
        "zigzag_per_menit": tanda_ganti / (durasi / 60) if durasi else 0.0,
        "u_rata2": sum(u_abs) / len(u_abs),
    }


KOLOM = [("segmen", "segmen", "{:.0f}"), ("durasi_s", "durasi(s)", "{:.0f}"), ("IAE_per_s", "IAE/s(°)", "{:.2f}"),
         ("RMS_e", "RMS e(°)", "{:.2f}"), ("e_akhir", "|e|akhir(°)", "{:.2f}"), ("overshoot", "overshoot(°)", "{:.2f}"),
         ("zigzag_per_menit", "zigzag/mnt", "{:.1f}"), ("u_rata2", "|u|(%)", "{:.1f}")]


def tabel(hasil):
    """hasil: list (nama, metrik_dict) -> string tabel siap tempel ke laporan."""
    lebar = max([len("kendali")] + [len(n) for n, _ in hasil]) + 2
    baris = ["kendali".ljust(lebar) + "".join(h.rjust(13) for _, h, _ in KOLOM)]
    for nama, m in hasil:
        if m is None:
            baris.append(nama.ljust(lebar) + "  (tidak ada data kendali)")
            continue
        baris.append(nama.ljust(lebar) + "".join(f.format(m[k]).rjust(13) for k, _, f in KOLOM))
    return "\n".join(baris)
