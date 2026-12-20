"""
Sistem kendali arah robot (dipisah dari behavior.py supaya mudah dibandingkan).

Yang dikendalikan: arah badan robot saat mendekati daun / mark.
  error e  = arah target relatif depan robot (derajat, + = target di kanan)   -> setpoint 0
  output u = selisih PWM kiri-kanan (%): kiri = dasar + u, kanan = dasar - u

Pilih jenis pengendali di config.py:  KENDALI_MODE = "P" | "PI" | "PID"

  kendali/pid.py           kelas PID (P dan PI = PID dengan Ki/Kd = 0)
  kendali/metrik.py        ukuran kinerja: IAE, RMS error, overshoot, jumlah zig-zag
  kendali/analisis_log.py  bandingkan log misi robot asli (P vs PID)   python -m kendali.analisis_log a.csv b.csv
  kendali/bandingkan_sim.py bandingkan P/PI/PID di simulator           python -m kendali.bandingkan_sim
"""
import config as C

from .pid import PID


def buat_pengendali_belok(mode=None):
    mode = (mode or C.KENDALI_MODE).upper()
    if mode not in ("P", "PI", "PID"):
        raise ValueError(f"KENDALI_MODE harus 'P', 'PI', atau 'PID', bukan {mode!r}")
    if mode == "P":
        kp, ki, kd = C.KP_BELOK_P, 0.0, 0.0
    else:
        kp = C.KP_BELOK
        ki = C.KI_BELOK
        kd = C.KD_BELOK if mode == "PID" else 0.0
    return PID(kp, ki, kd, u_maks=C.BELOK_U_MAKS, i_maks=C.BELOK_I_MAKS, d_filter=C.BELOK_D_FILTER)
