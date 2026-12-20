"""Bantuan bersama untuk kalibrasi_servo.py dan kalibrasi_motor.py."""
import re
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent


def tulis_config(hasil):
    """Ganti nilai di config.py (komentar di belakang baris dipertahankan). Kunci yang belum ada ditambahkan di akhir."""
    p = HERE / "config.py"
    s = p.read_text()
    (HERE / "config.py.bak").write_text(s)
    tambahan = []
    for k, v in hasil.items():
        nilai = repr(round(v, 6)) if isinstance(v, float) else repr(v)
        s, n = re.subn(rf"^({k}\s*=\s*)([^#\n]*?)(\s*(#.*)?)$", lambda m: m.group(1) + nilai + m.group(3), s,
                       count=1, flags=re.M)
        if not n:
            tambahan.append(f"{k} = {nilai}")
    if tambahan:
        s = s.rstrip("\n") + "\n\n# --- ditambahkan oleh program kalibrasi\n" + "\n".join(tambahan) + "\n"
    p.write_text(s)
    print("config.py diperbarui (cadangan: config.py.bak)")


def fungsi_pin(gpio):
    """Fungsi pin saat ini menurut pinctrl / raspi-gpio, mis. 'GPIO12 = PWM0_0'. None kalau alat tidak ada."""
    for cmd in (["pinctrl", "get", str(gpio)], ["raspi-gpio", "get", str(gpio)]):
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=3)
            if r.stdout.strip():
                return r.stdout.strip()
        except (FileNotFoundError, subprocess.TimeoutExpired):
            continue
    return None
