#!/bin/bash
# Instalasi sekali di Raspberry Pi 3B+ (Raspberry Pi OS Bookworm 64-bit).
#   cd ~/robot_daun && bash setup_pi.sh
set -e

if [ "$(uname -m)" != "aarch64" ]; then
  echo "ERROR: OS bukan 64-bit (uname -m = $(uname -m)). Tulis ulang SD card dengan 'Raspberry Pi OS (64-bit)'."
  exit 1
fi

echo "== Paket sistem =="
sudo apt update
sudo apt install -y python3-opencv python3-numpy python3-yaml python3-serial python3-venv \
                    python3-gpiozero python3-lgpio v4l-utils

echo "== PWM hardware untuk 2 servo (GPIO 12 & 13) =="
bash "$(dirname "$0")/aktifkan_pwm_hw.sh"

echo "== Virtual env + ncnn =="
python3 -m venv --system-site-packages "$HOME/robot_env"
# --no-deps: jangan tarik opencv-python & numpy versi pip (bentrok dengan versi apt)
"$HOME/robot_env/bin/pip" install --no-deps ncnn

echo "== Matikan SPI (GPIO 9/10/11 dipakai driver motor: IN4, IN3, ENB) =="
sudo raspi-config nonint do_spi 1 || echo "PERINGATAN: gagal mematikan SPI; matikan manual lewat raspi-config"

echo "== Hak akses kamera, GPIO, serial =="
sudo usermod -aG video,gpio,dialout "$USER"

echo "== Cek =="
"$HOME/robot_env/bin/python" -c "import ncnn, cv2, numpy, yaml, gpiozero; print('ncnn', ncnn.__version__, '| OpenCV', cv2.__version__)"
v4l2-ctl --list-devices || true
echo
echo "Selesai. REBOOT sekali (sudo reboot) supaya SPI benar-benar mati, lalu:"
echo "  source ~/robot_env/bin/activate && cd ~/robot_daun"
echo "  python benchmark.py"
echo "  python kalibrasi_servo.py --stream"
