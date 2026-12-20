"""
Lapisan perangkat keras. Semua backend punya method yang sama:
    drive(kiri, kanan)        kecepatan -100..100 (perintah; diubah ke duty PWM oleh ke_duty())
    set_camera(pan, tilt)     sudut kamera (derajat, konvensi di config.py). Mengembalikan True kalau servo bergerak
    close()

  gpio  : driver L298N dari GPIO (gpiozero, PWM software cukup untuk motor)
          + 2 servo di PWM HARDWARE Raspberry Pi (sysfs /sys/class/pwm, overlay pwm-2chan).
          Pulsa servo dibuat oleh chip PWM, bukan oleh CPU -> tidak bergetar walau CPU sibuk YOLO.
          Servo pan  = GPIO 12 (pin fisik 32, PWM kanal 0)
          Servo tilt = GPIO 13 (pin fisik 33, PWM kanal 1)
          Aktifkan sekali dengan: bash aktifkan_pwm_hw.sh  lalu reboot
  esp32 : kirim "M,kiri,kanan" dan "S,servo_pan,servo_tilt" lewat serial ke ESP32
  dummy : tanpa hardware
"""
import glob
import os
import time

import config as C

PWM_ROOT = "/sys/class/pwm"
# GPIO yang bisa PWM hardware di Pi 3 -> kanal PWM. Dua servo HARUS di kanal berbeda.
KANAL_PWM = {12: 0, 18: 0, 13: 1, 19: 1}


def ke_duty(v):
    """Perintah kecepatan -100..100 -> duty PWM -1..1 dengan kompensasi zona mati (MOTOR_PWM_MIN).
    0 tetap 0; 1..100 dipetakan linear ke MOTOR_PWM_MIN..100 %."""
    v = max(-100.0, min(100.0, float(v)))
    if abs(v) < 0.5:
        return 0.0
    d = (C.MOTOR_PWM_MIN + (100.0 - C.MOTOR_PWM_MIN) * abs(v) / 100.0) / 100.0
    return d if v > 0 else -d


def camera_to_servo(pan, tilt):
    sp = C.PAN_SERVO_TENGAH + (-pan if C.PAN_TERBALIK else pan)
    st = C.TILT_SERVO_DATAR + (-tilt if C.TILT_TERBALIK else tilt)
    # dibatasi ke rentang servo hasil kalibrasi (braket tidak membentur di ujung)
    plo, phi = getattr(C, "PAN_SERVO_BATAS", (0, 180))
    tlo, thi = getattr(C, "TILT_SERVO_BATAS", (0, 180))
    return max(plo, min(phi, sp)), max(tlo, min(thi, st))


# ---------------------------------------------------------------------------------------------
#  Servo di PWM hardware (sysfs)
# ---------------------------------------------------------------------------------------------
def _tulis(path, nilai):
    with open(path, "w") as f:
        f.write(str(int(nilai)))


def cari_pwmchip():
    chip = getattr(C, "PWM_CHIP", None)
    if chip:
        return chip if chip.startswith("/") else f"{PWM_ROOT}/{chip}"
    for p in sorted(glob.glob(f"{PWM_ROOT}/pwmchip*")):
        try:
            if int(open(f"{p}/npwm").read()) >= 2:
                return p
        except (OSError, ValueError):
            pass
    raise RuntimeError("PWM hardware belum aktif (tidak ada /sys/class/pwm/pwmchip* dengan 2 kanal).\n"
                       "  Jalankan sekali:  bash aktifkan_pwm_hw.sh   lalu   sudo reboot")


class HwPwmServo:
    """Satu servo di PWM hardware. angle 0..180 -> pulsa min_pulse..max_pulse (detik), 50 Hz."""

    def __init__(self, gpio, sudut_awal=90.0, min_pulse=None, max_pulse=None, hz=50):
        if gpio not in KANAL_PWM:
            raise RuntimeError(f"GPIO {gpio} tidak bisa PWM hardware. Pakai GPIO 12/18 (kanal 0) dan 13/19 (kanal 1).")
        self.gpio, self.ch = gpio, KANAL_PWM[gpio]
        self.min_pulse = C.SERVO_MIN_PULSE if min_pulse is None else min_pulse
        self.max_pulse = C.SERVO_MAX_PULSE if max_pulse is None else max_pulse
        self.min_ubah = float(getattr(C, "SERVO_MIN_UBAH", 1.0))
        chip = cari_pwmchip()
        self.dir = f"{chip}/pwm{self.ch}"
        if not os.path.isdir(self.dir):
            _tulis(f"{chip}/export", self.ch)
        self._tunggu_akses()
        self.period = round(1e9 / hz)
        try:
            _tulis(f"{self.dir}/enable", 0)
        except OSError:
            pass
        _tulis(f"{self.dir}/duty_cycle", 0)          # duty harus <= period saat period diganti
        _tulis(f"{self.dir}/period", self.period)
        self._sudut = None
        self._pulse_ns = None
        self._aktif = False
        self.angle = sudut_awal                    # menulis duty lalu menyalakan pulsa

    def _tunggu_akses(self, batas_s=3.0):
        """Setelah export, udev butuh sesaat untuk memberi hak akses grup gpio ke file pwmN/*."""
        t0 = time.monotonic()
        while True:
            try:
                with open(f"{self.dir}/period", "w"):
                    return
            except (PermissionError, FileNotFoundError) as e:
                if time.monotonic() - t0 > batas_s:
                    raise RuntimeError(f"Tidak bisa menulis {self.dir}/period ({e.__class__.__name__}).\n"
                                       "  Jalankan: bash aktifkan_pwm_hw.sh, reboot, lalu coba lagi "
                                       "(atau jalankan program dengan sudo untuk tes).") from e
                time.sleep(0.05)

    def pulse_ns(self, ns):
        """Tulis lebar pulsa langsung (nanodetik). Dipakai juga oleh kalibrasi."""
        ns = int(max(0, min(self.period, ns)))
        if ns != self._pulse_ns:
            _tulis(f"{self.dir}/duty_cycle", ns)
            self._pulse_ns = ns
        if not self._aktif:
            _tulis(f"{self.dir}/enable", 1)
            self._aktif = True

    @property
    def angle(self):
        return self._sudut

    @angle.setter
    def angle(self, a):
        a = max(0.0, min(180.0, float(a)))
        # perubahan sangat kecil diabaikan: servo tidak "dikejutkan" terus oleh noise
        if self._sudut is not None and abs(a - self._sudut) < self.min_ubah:
            return
        self._sudut = a
        self.pulse_ns((self.min_pulse + (self.max_pulse - self.min_pulse) * a / 180.0) * 1e9)

    def lepas(self):
        """Matikan pulsa (servo lemas). Perintah sudut berikutnya menyalakannya lagi."""
        try:
            _tulis(f"{self.dir}/enable", 0)
        except OSError:
            pass
        self._aktif = False

    def close(self):
        self.lepas()


def buat_servo_kamera(sudut_pan, sudut_tilt):
    if KANAL_PWM.get(C.SERVO_PAN_PIN) == KANAL_PWM.get(C.SERVO_TILT_PIN):
        raise RuntimeError(f"SERVO_PAN_PIN={C.SERVO_PAN_PIN} dan SERVO_TILT_PIN={C.SERVO_TILT_PIN} memakai kanal PWM "
                           "yang sama. Pakai pan=12 (pin 32) dan tilt=13 (pin 33).")
    pan = HwPwmServo(C.SERVO_PAN_PIN, sudut_pan)       # servo bawah
    tilt = HwPwmServo(C.SERVO_TILT_PIN, sudut_tilt)    # servo atas
    return pan, tilt


# ---------------------------------------------------------------------------------------------
class DummyHW:
    def __init__(self):
        self.cmd, self.servo = (0, 0), camera_to_servo(0, C.TILT_JELAJAH)

    def drive(self, left, right):
        self.cmd = (left, right)

    def set_camera(self, pan, tilt):
        baru = camera_to_servo(pan, tilt)
        gerak = max(abs(baru[0] - self.servo[0]), abs(baru[1] - self.servo[1])) >= getattr(C, "SERVO_MIN_UBAH", 1.0)
        if gerak:
            self.servo = baru
        return gerak

    def close(self):
        self.drive(0, 0)


class L298NMotor:
    """Satu sisi motor L298N: dua pin arah (IN) digital + satu pin enable (EN) PWM.

    value -1..1 :  >0 maju  (IN_maju=HIGH, IN_mundur=LOW, EN=PWM |value|)
                   <0 mundur(IN_maju=LOW,  IN_mundur=HIGH, EN=PWM |value|)
                    0 rem   (IN=LOW/LOW, EN=HIGH)  atau lepas (EN=LOW) kalau MOTOR_REM=False
    Kalau "enable" = None (jumper EN terpasang), PWM diberikan di pin IN.
    """

    def __init__(self, maju, mundur, enable=None):
        from gpiozero import DigitalOutputDevice, PWMOutputDevice
        self.has_en = enable is not None
        Dir = DigitalOutputDevice if self.has_en else PWMOutputDevice
        self.fwd = Dir(maju, initial_value=False)
        self.bwd = Dir(mundur, initial_value=False)
        self.en = PWMOutputDevice(enable, initial_value=0) if self.has_en else None
        for dev in (self.en,) if self.has_en else (self.fwd, self.bwd):
            try:
                dev.frequency = C.MOTOR_PWM_HZ
            except Exception:
                pass
        self._value = 0.0

    @property
    def value(self):
        return self._value

    @value.setter
    def value(self, v):
        v = max(-1.0, min(1.0, float(v)))
        self._value = v
        if not self.has_en:                        # PWM di pin IN
            self.fwd.value, self.bwd.value = max(v, 0.0), max(-v, 0.0)
            return
        if v == 0:
            self.fwd.off()
            self.bwd.off()
            self.en.value = 1.0 if C.MOTOR_REM else 0.0
            return
        if v > 0:
            self.bwd.off()
            self.fwd.on()
        else:
            self.fwd.off()
            self.bwd.on()
        self.en.value = abs(v)

    def close(self):
        for d in (self.en, self.fwd, self.bwd):
            if d is not None:
                try:
                    d.off()
                except Exception:
                    pass
                d.close()


def skala_motor():
    """Koreksi kekuatan motor kiri/kanan (hasil 'lurus' di kalibrasi_motor.py). 1.0 = tanpa koreksi."""
    return float(getattr(C, "MOTOR_SKALA_KIRI", 1.0)), float(getattr(C, "MOTOR_SKALA_KANAN", 1.0))


class MotorGpio:
    """Dua sisi motor L298N (tanpa servo). Dipakai GpioHW dan kalibrasi_motor.py."""

    def __init__(self):
        def motor(p):
            try:
                return L298NMotor(p["maju"], p["mundur"], p.get("enable"))
            except Exception as e:
                if "busy" in str(e).lower() or e.__class__.__name__ == "GPIOPinInUse":
                    raise RuntimeError(f"Pin motor {p} sedang dipakai. GPIO 9/10/11 adalah pin SPI: matikan SPI "
                                       "(sudo raspi-config nonint do_spi 1) lalu reboot.") from e
                raise

        self.left, self.right = motor(C.MOTOR_KIRI), motor(C.MOTOR_KANAN)

    def drive(self, left, right):
        """Perintah kecepatan -100..100 (kompensasi zona mati + skala kiri/kanan)."""
        sk, sn = skala_motor()
        self.left.value = ke_duty(left * sk)
        self.right.value = ke_duty(right * sn)

    def drive_duty(self, kiri, kanan):
        """Duty mentah -1..1 TANPA kompensasi zona mati dan tanpa skala (untuk mencari MOTOR_PWM_MIN)."""
        self.left.value, self.right.value = kiri, kanan

    def close(self):
        self.drive(0, 0)
        self.left.close()
        self.right.close()


class GpioHW:
    def __init__(self):
        self.motor = MotorGpio()
        self.left, self.right = self.motor.left, self.motor.right
        self.pan, self.tilt = buat_servo_kamera(*camera_to_servo(0, C.TILT_JELAJAH))
        print(f"Servo: PWM hardware (pan GPIO {C.SERVO_PAN_PIN}, tilt GPIO {C.SERVO_TILT_PIN})", flush=True)

    def drive(self, left, right):
        self.motor.drive(left, right)

    def set_camera(self, pan, tilt):
        sp, st = camera_to_servo(pan, tilt)
        lama = (self.pan.angle, self.tilt.angle)
        self.pan.angle, self.tilt.angle = sp, st
        return (self.pan.angle, self.tilt.angle) != lama

    def close(self):
        self.motor.close()
        self.pan.close()
        self.tilt.close()


class Esp32HW:
    def __init__(self, port=None):
        import serial
        self.ser = serial.Serial(port or C.SERIAL_PORT, C.SERIAL_BAUD, timeout=0)
        time.sleep(2)                     # ESP32 reset saat port dibuka
        self._servo = None
        self.drive(0, 0)
        self.set_camera(0, C.TILT_JELAJAH)

    def drive(self, left, right):
        # ESP32 menerima duty -100..100 (sudah termasuk kompensasi zona mati)
        sk, sn = skala_motor()
        self.ser.write(f"M,{round(ke_duty(left * sk) * 100)},{round(ke_duty(right * sn) * 100)}\n".encode())

    def set_camera(self, pan, tilt):
        s = tuple(round(v) for v in camera_to_servo(pan, tilt))
        if s == self._servo:
            return False
        self._servo = s
        self.ser.write(f"S,{s[0]},{s[1]}\n".encode())
        return True

    def close(self):
        self.drive(0, 0)
        self.ser.close()


def make_hardware(kind=None, port=None):
    kind = kind or C.HARDWARE
    if kind == "gpio":
        return GpioHW()
    if kind == "esp32":
        return Esp32HW(port)
    return DummyHW()
