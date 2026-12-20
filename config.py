# =====================================================================
#  KONFIGURASI ROBOT PENGUMPUL DAUN  (Raspberry Pi 3B+)
#  Semua angka yang perlu dikalibrasi ada di file ini.
#  Satuan: cm, derajat, detik. Kecepatan motor: -100..100 (% PWM).
#
#  HASIL KALIBRASI (19 Des 2026) yang sudah dimasukkan ke file ini:
#    Motor : motor B (OUT3/OUT4) = sisi KIRI, motor A (OUT1/OUT2) = sisi KANAN, arah motor A dibalik
#            -> MOTOR_KIRI = GPIO 10/9/11, MOTOR_KANAN = GPIO 22/27/23
#    Servo : pan  GPIO 12 (pin 32): 115 = lurus ke depan, 60 = maks kiri, 170 = maks kanan
#            tilt GPIO 13 (pin 33): 180 = kamera datar (paling atas), 160 = menunduk 20 derajat (batas bawah)
#            posisi normal: pan 115 | tilt 180
#    Belum diukur (masih nilai bawaan): MOTOR_PWM_MIN, KECEPATAN_CM_S, PUTAR_DERAJAT_S, MOTOR_SKALA_*, CAM_TINGGI_CM
# =====================================================================

# ---------------------------------------------------------------------
# 1. KAMERA (Logitech C270)
# ---------------------------------------------------------------------
CAMERA_INDEX = 0
# Resolusi tangkapan webcam. Model YOLO selalu mengecilkan gambar ke 320x320 (lihat models/*/metadata.yaml),
# jadi resolusi besar TIDAK menambah ketelitian deteksi, hanya menambah beban decode MJPEG di Pi.
#   320x240 (4:3)  : gambar yang masuk YOLO identik dengan 640x480 -> akurasi sama, FOV sama, decode ~4x lebih ringan
#   640x360 (16:9) : YOLO hanya menerima 320x180 piksel isi gambar (sisanya bingkai abu-abu); FOV bisa berubah
#   1280x720       : decode paling berat, tidak ada untungnya untuk YOLO 320
# Setelah mengganti resolusi / rasio, ulangi "python test_hw.py jarak" (langkah 6 di README).
FRAME_W, FRAME_H = 320, 240
CAMERA_FPS = 30          # minta 30 fps ke webcam (C270 bisa turun sendiri kalau ruangan gelap)
CAM_DFOV_DEG  = 55.0     # field of view diagonal C270 (spesifikasi Logitech)
CAM_TINGGI_CM = 18.0     # tinggi lensa kamera dari tanah  <-- UKUR
SERVO_SETTLE_S = 0.15    # tunggu servo berhenti bergerak sebelum frame dipakai (cegah gambar blur)

# ---------------------------------------------------------------------
# 2. MODEL YOLO (NCNN)
# ---------------------------------------------------------------------
CUSTOM_MODEL = "models/daun_mark"    # daun, mark
COCO_MODEL   = "models/coco"         # Manusia, Object   (None = matikan)
THREADS      = 4
CONF_CUSTOM  = 0.35
CONF_COCO    = 0.40
IOU_NMS      = 0.50
COCO_EVERY   = 2                     # model COCO dijalankan tiap N frame
# Kelas COCO yang dihitung sebagai "Object" (halangan). 'bottle' tidak dimasukkan (mirip mark),
# 'potted plant'/'broccoli' tidak dimasukkan (sering muncul dari daun).
COCO_OBJECT_CLASSES = ["chair", "couch", "bench", "dining table", "bicycle", "motorcycle", "car",
                       "dog", "cat", "backpack", "handbag", "suitcase", "umbrella"]

# ---------------------------------------------------------------------
# 3. PERANGKAT KERAS
#    HARDWARE = "gpio"  : motor driver & 2 servo langsung dari GPIO Raspberry Pi
#               "esp32" : Pi kirim perintah serial ke ESP32 (ESP32 yang menggerakkan motor & servo)
#               "dummy" : tanpa hardware (uji program / simulasi)
# ---------------------------------------------------------------------
HARDWARE = "gpio"

# --- GPIO (nomor BCM) — driver L298N: IN1..IN4 = arah (digital), ENA/ENB = kecepatan (PWM)
#     Jumper ENA/ENB di modul L298N HARUS DILEPAS, lalu pin ENA/ENB disambung ke GPIO di bawah.
#
#   Fungsi             GPIO   Pin fisik
#   Motor A  IN1        27       13      motor A = sisi KANAN (hasil kalibrasi)
#   Motor A  IN2        22       15
#   Motor A  ENA        23       16
#   Motor B  IN3        10       19      motor B = sisi KIRI  (hasil kalibrasi)
#   Motor B  IN4         9       21
#   Motor B  ENB        11       23
#   Servo bawah (pan)   12       32
#   Servo atas  (tilt)  13       33
#
# GPIO 9, 10, 11 adalah pin SPI0 -> SPI harus DIMATIKAN (setup_pi.sh sudah melakukannya).
# HASIL KALIBRASI: motor B (OUT3/OUT4) = sisi KIRI, motor A (OUT1/OUT2) = sisi KANAN dengan arah maju/mundur dibalik.
# Kalau hasil "python test_hw.py motor" terbalik:
#   - satu sisi berputar ke arah salah  -> tukar angka "maju" <-> "mundur" sisi itu
#   - kiri & kanan tertukar             -> tukar isi MOTOR_KIRI <-> MOTOR_KANAN
MOTOR_KIRI  = {"maju": 10, "mundur": 9,  "enable": 11}   # motor B (IN3, IN4, ENB) = sisi KIRI
MOTOR_KANAN = {"maju": 22, "mundur": 27, "enable": 23}   # motor A (IN2, IN1, ENA) = sisi KANAN, arah dibalik
MOTOR_REM   = True         # True: saat kecepatan 0 motor direm (IN1=IN2=LOW, EN=HIGH) -> berhenti lebih tepat
                           # False: motor dilepas (EN=LOW) -> meluncur sampai berhenti
SERVO_PAN_PIN  = 12        # servo BAWAH (geleng kiri-kanan) — PWM hardware kanal 0, pin fisik 32
SERVO_TILT_PIN = 13        # servo ATAS  (angguk naik-turun) — PWM hardware kanal 1, pin fisik 33
SERVO_MIN_PULSE = 0.0005   # detik (0.5 ms)  — SG90/MG90S umumnya 0.5–2.5 ms
SERVO_MAX_PULSE = 0.0025
SERVO_MIN_UBAH = 1.0       # derajat: perubahan sudut servo lebih kecil dari ini diabaikan (cegah servo gemetar)
PWM_CHIP = None            # None = cari otomatis /sys/class/pwm/pwmchip*  (servo memakai PWM hardware)
MOTOR_PWM_HZ = 1000
# Kompensasi zona mati motor (deadband). Motor TT + beban ±2 kg tidak bergerak di PWM kecil, jadi perintah
# kecepatan 1..100 dipetakan linear ke duty MOTOR_PWM_MIN..100 %:
#     duty = MOTOR_PWM_MIN + (100 - MOTOR_PWM_MIN) * kecepatan / 100        (0 tetap 0 = berhenti)
# Dengan begitu perintah kecil dari pengendali (mis. dasar - koreksi belok) tetap membuat roda berputar,
# dan hubungan perintah -> kecepatan robot jadi lebih linear (penting untuk odometri & PID).
# UKUR dengan: python test_hw.py pwm   (duty terkecil yang membuat robot BERJALAN di lantai, bukan diangkat)
MOTOR_PWM_MIN = 45         # % duty   <-- UKUR
MOTOR_KICK_S  = 0.15       # detik: saat roda mulai dari diam / berganti arah, beri 100% sebentar (lawan gesek statis)
                           # 0 = matikan
MOTOR_SKALA_KIRI  = 1.0    # pengali perintah motor kiri  (isi lewat: python kalibrasi_motor.py -> lurus)
MOTOR_SKALA_KANAN = 1.0    # pengali perintah motor kanan (robot melenceng ke kanan -> kecilkan KIRI)

# --- ESP32
SERIAL_PORT = "/dev/ttyUSB0"
SERIAL_BAUD = 115200

# --- Kalibrasi servo -> sudut kamera
# Sudut kamera yang dipakai program:
#   pan  : 0 = lurus ke depan robot,  + = ke KANAN, - = ke kiri
#   tilt : 0 = kamera datar (horizontal), + = menunduk ke tanah
PAN_SERVO_TENGAH  = 115    # sudut servo (0..180) saat kamera lurus ke depan    (KALIBRASI 19 Des)
TILT_SERVO_DATAR  = 180    # sudut servo (0..180) saat kamera datar/horizontal   (KALIBRASI 19 Des)
PAN_TERBALIK  = False      # servo pan: sudut bertambah = kamera ke KANAN (170 = maks kanan)
TILT_TERBALIK = True       # servo tilt: sudut bertambah = kamera mendongak (180 = datar, lebih kecil = menunduk)
# Batas sudut KAMERA (derajat) = batas servo hasil kalibrasi:
#   pan  -55..+55  -> servo pan  115-55 = 60 (maks kiri) .. 115+55 = 170 (maks kanan)
#   tilt   0..20   -> servo tilt 180 (datar) .. 160 (menunduk 20 derajat)
PAN_MIN, PAN_MAX   = -55, 55
TILT_MIN, TILT_MAX = 0, 20
PAN_SERVO_BATAS  = (60, 170)   # pengaman: sudut SERVO pan tidak pernah keluar dari rentang ini
TILT_SERVO_BATAS = (160, 180)  # pengaman: sudut SERVO tilt tidak pernah keluar dari rentang ini
SERVO_MAX_STEP = 25        # perubahan sudut maksimum per update (derajat) — gerakan lebih halus

# --- Kalibrasi gerak (ukur dengan: python test_hw.py kalibrasi)
# WAJIB DIUKUR ULANG setiap kali SPEED_MAJU / SPEED_PUTAR / MOTOR_PWM_MIN diubah
KECEPATAN_CM_S   = 20.0    # kecepatan maju robot pada SPEED_MAJU (cm/detik)      <-- KALIBRASI ULANG
PUTAR_DERAJAT_S  = 90.0    # kecepatan putar di tempat pada SPEED_PUTAR (deg/detik) <-- KALIBRASI ULANG

# ---------------------------------------------------------------------
# 4. GEOMETRI ROBOT
# ---------------------------------------------------------------------
ROBOT_LEBAR_CM = 22.0      # lebar robot (untuk menentukan "jalur" depan)
RAKE_DEPAN_CM  = 12.0      # jarak mendatar dari kamera ke ujung depan rake (sisir)
RAKE_LEBAR_CM  = 20.0

# ---------------------------------------------------------------------
# 5. PERILAKU
# ---------------------------------------------------------------------
# Perintah kecepatan 0..100 (lihat MOTOR_PWM_MIN di bagian 3). Duty PWM sebenarnya dengan MOTOR_PWM_MIN = 45:
#   SPEED_MAJU 60 -> 78 %   SPEED_PELAN 40 -> 67 %   SPEED_PUTAR 75 -> 86 %
# Putar di tempat (skid-steer 4WD) butuh torsi jauh lebih besar daripada maju lurus, karena itu SPEED_PUTAR paling tinggi.
SPEED_MAJU   = 60          # (lama: 50, tanpa kompensasi deadband = 50 % duty)
SPEED_PELAN  = 40          # saat sudah dekat target / mengeruk (lama: 35)
SPEED_PUTAR  = 75          # (lama: 45)
SUDUT_PUTAR_DULU = 30      # target lebih menyamping dari ini -> putar di tempat dulu, baru maju

# Kamera
TILT_JELAJAH   = 20        # tilt saat menjelajah mencari daun (maks TILT_MAX = 20)
TILT_CARI_MARK = 10        # tilt saat mencari mark (lebih jauh, lebih datar)
SAPU_PAN       = [-55, -30, 0, 30, 55]   # posisi pan saat menyapu = servo 60, 85, 115, 145, 170
SAPU_DIAM_FRAME = 2        # jumlah frame diproses di tiap posisi sapuan
KP_KAMERA      = 0.35      # pengendali P kamera (0..1): koreksi = KP * error. Kamera berayun -> kecilkan
ZONA_MATI_KAMERA_DEG = 4.0 # target sedekat ini dari tengah gambar -> servo DIAM (redam getaran kotak YOLO)
LANGKAH_LACAK_MAKS = 6.0   # derajat: koreksi maksimum per frame saat mengunci target

# Daun
DAUN_PER_TRIP    = 3       # jumlah daun dikeruk sebelum dibuang ke mark
MAKS_WAKTU_KUMPUL = 90     # detik; kalau sudah ada daun di rake dan waktu habis -> langsung ke mark
JARAK_KERUK_CM   = 25      # daun sejarak ini dari kamera (dan lurus di depan) -> lakukan keruk
KERUK_LEBIH_CM   = 10      # maju melewati posisi daun sejauh ini supaya daun masuk rake
SUDUT_LURUS_DEG  = 10      # target dianggap "lurus di depan" kalau arahnya < nilai ini
ZONA_MARK_CM     = 40      # daun dalam radius ini dari mark dianggap sudah dibuang (diabaikan)
WAKTU_HILANG_S   = 1.5     # target hilang selama ini -> kembali mencari

# Jelajah (kalau tidak ada daun)
JELAJAH_MAJU_CM  = 50      # maju sejauh ini di antara dua kali sapuan kamera
JELAJAH_BELOK_SETIAP = 3   # setelah N sapuan tanpa hasil -> belok acak
JELAJAH_BELOK_DEG = (60, 150)

# Mark & membuang daun
JARAK_BUANG_CM = 35        # sampai sejarak ini dari mark -> aksi buang
BUANG_MODE     = "maju_mundur"   # "maju_mundur" atau "mundur"
BUANG_ULANG    = 2         # jumlah hentakan maju-mundur
BUANG_MAJU_CM  = 10
BUANG_MUNDUR_CM = 12
BUANG_MUNDUR_AKHIR_CM = 30
BALIK_DEG      = 150       # setelah membuang, putar menjauhi mark

# Halangan
OBJEK_JARAK_CM    = 45     # Object di jalur depan lebih dekat dari ini -> berhenti & menghindar
MANUSIA_JARAK_CM  = 100    # Manusia di jalur depan lebih dekat dari ini -> berhenti & menunggu
JALUR_MARGIN_CM   = 8      # jalur = lebar robot + margin di kiri-kanan
AMAN_S            = 1.0    # halangan harus hilang selama ini sebelum robot jalan lagi
TUNGGU_MANUSIA_MAKS_S = 0  # 0 = tunggu terus; >0 = setelah N detik coba menghindar
HINDAR_LEWAT_CM   = 40     # setelah berbelok, maju sejauh ini untuk melewati halangan
INGAT_OBJEK_S     = 20     # posisi Object diingat sekian detik (supaya tetap dihindari saat keluar dari pandangan)
HINDAR_LANGKAH_DEG = 25    # berbelok bertahap sebesar ini sampai jalur bebas
TILT_HALANGAN     = 15     # tilt kamera saat menghindar / saat bergerak lurus (melihat jalur depan)

# ---------------------------------------------------------------------
# 6. SISTEM KENDALI ARAH (folder kendali/) — dipakai saat mendekati daun & mark
#    error e = arah target (derajat, + kanan), setpoint 0
#    output u = koreksi belok (% perintah): kiri = dasar + u, kanan = dasar - u
# ---------------------------------------------------------------------
KENDALI_MODE = "PID"       # "P" (pengendali lama) | "PI" | "PID"   -> bandingkan di laporan

KP_BELOK_P   = 1.2         # Kp untuk mode "P" (= nilai KP_BELOK lama, supaya pembanding sama dengan program lama)

KP_BELOK     = 1.2         # mode PI/PID: % per derajat
KI_BELOK     = 1.0         # mode PI/PID: % per (derajat·detik)  -> menghapus sisa error (mis. motor kiri-kanan tidak sama kuat)
KD_BELOK     = 0.2         # mode PID  : % per (derajat/detik)    -> meredam zig-zag / overshoot
BELOK_I_MAKS = 20          # batas suku integral (% ) — anti-windup
BELOK_U_MAKS = 60          # batas total koreksi belok (%)
BELOK_D_FILTER = 0.5       # 0..1 low-pass suku D (box YOLO bergetar; makin besar makin halus tapi makin lambat)
# Catatan: kamera mengunci target masih memakai pengendali P (KP_KAMERA). Yang dibandingkan adalah kendali badan robot.
