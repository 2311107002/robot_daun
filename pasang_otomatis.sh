#!/bin/bash
# Membuat robot berjalan OTOMATIS setiap Raspberry Pi dinyalakan (layanan systemd "robot").
#
#   bash pasang_otomatis.sh          pasang + nyalakan sekarang
#   bash pasang_otomatis.sh hapus    matikan mode otomatis (kembali jalan manual)
#
# Setelah terpasang:
#   sudo systemctl stop robot        hentikan robot (motor berhenti)
#   sudo systemctl start robot       jalankan lagi
#   sudo systemctl restart robot     jalankan ulang (mis. setelah mengubah config.py)
#   systemctl status robot           cek jalan / tidak
#   journalctl -u robot -f           lihat pesan program secara langsung (Ctrl+C untuk keluar)
#
# Kamera bisa dilihat di browser: http://<ip-pi>:8080  (ada tombol JEDA / LANJUT)
set -e

DIR="$(cd "$(dirname "$0")" && pwd)"
PY="$HOME/robot_env/bin/python"
UNIT=/etc/systemd/system/robot.service

# ---- ubah di sini kalau perlu ----
PORT=8080        # port halaman kamera
TUNDA=15         # detik menunggu setelah program siap sebelum robot bergerak (waktu untuk meletakkan robot)
# ----------------------------------

if [ "$1" = "hapus" ]; then
  sudo systemctl disable --now robot 2>/dev/null || true
  sudo rm -f "$UNIT"
  sudo systemctl daemon-reload
  echo "Mode otomatis dihapus. Jalankan manual: python main.py --stream"
  exit 0
fi

if [ ! -x "$PY" ]; then
  echo "ERROR: $PY tidak ada. Jalankan dulu: bash setup_pi.sh"
  exit 1
fi

sudo tee "$UNIT" > /dev/null <<EOF
[Unit]
Description=Robot Pengumpul Daun (main.py)
After=network.target
StartLimitIntervalSec=0

[Service]
Type=simple
User=$USER
SupplementaryGroups=video gpio dialout
WorkingDirectory=$DIR
Environment=PYTHONUNBUFFERED=1
Environment=OPENCV_LOG_LEVEL=ERROR
ExecStart=$PY $DIR/main.py --stream $PORT --tunda $TUNDA --tunggu-kamera --log auto
# Ctrl+C (SIGINT) -> program mematikan motor dengan rapi sebelum keluar
KillSignal=SIGINT
TimeoutStopSec=10
# kalau program berhenti karena error, jalankan ulang setelah 5 detik
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable robot
sudo systemctl restart robot
sleep 2
systemctl --no-pager status robot | head -5 || true
IP=$(hostname -I | awk '{print $1}')
echo
echo "Selesai. Robot akan jalan otomatis setiap Pi dinyalakan."
echo "Kamera: http://$IP:$PORT   (robot mulai bergerak $TUNDA detik setelah program siap)"
echo "Pesan program: journalctl -u robot -f      Hentikan: sudo systemctl stop robot"
