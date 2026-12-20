# Robot Pengumpul Daun — Raspberry Pi 3B+, YOLOv8n, kamera pan-tilt

## 1. Arsitektur program

```
 C270 di pan-tilt ──► main.py (loop ±3–6 FPS di Pi 3)
                       │
                       ├─ detector.py    YOLOv8n NCNN: daun, mark (tiap frame) + Manusia, Object (tiap 2 frame)
                       ├─ geometry.py    box (piksel) + sudut pan/tilt + tinggi kamera ──► arah (°) & jarak (cm) di tanah
                       ├─ behavior.py    state machine (otak robot)
                       ├─ kendali/       sistem kendali arah badan: P / PI / PID + alat pembanding (lihat bagian 9)
                       ├─ camera_ctrl.py pan-tilt: menyapu / mengunci target / diam
                       ├─ motion.py      thread gerak 100 Hz: "maju X cm", "putar Y°" tepat waktu, bisa di-pause
                       ├─ hardware.py    gpio (driver motor + 2 servo dari Pi)  |  esp32 (serial)  |  dummy
                       ├─ stream.py      siaran kamera ke browser + tombol JEDA/LANJUT (opsi --stream)
                       └─ webcam.py      membuka webcam, mencari nomor /dev/video otomatis

 Alat kalibrasi (dijalankan terpisah, robot tidak berjalan sendiri):
   kalibrasi_servo.py  sapu servo 0–180°, slider pan/tilt di browser, cek sinyal PWM, simpan ke config.py
   kalibrasi_motor.py  maju/mundur interaktif, MOTOR_PWM_MIN, KECEPATAN_CM_S, skala kiri/kanan (jalan lurus)
   aktifkan_pwm_hw.sh  aktifkan PWM hardware untuk servo (GPIO 12 & 13), sekali lalu reboot
```

**Mengapa pakai jarak dalam cm?** Kamera dipasang di pan-tilt, jadi posisi objek di gambar berubah setiap kali kamera
bergerak. `geometry.py` memakai tinggi kamera serta sudut pan dan tilt untuk menghitung posisi objek di tanah
(sekian cm ke depan, sekian cm ke samping). Dengan cara ini aturan seperti "keruk kalau daun < 25 cm" atau
"berhenti kalau orang < 100 cm" tetap benar, ke mana pun kamera sedang menghadap.

**Mengapa ada thread gerak terpisah?** Deteksi di Pi 3 hanya beberapa frame per detik. Kalau perintah "putar 90°"
diatur per frame, meleset bisa puluhan derajat. Thread `motion.py` menjalankan gerakan dengan resolusi 10 ms,
sementara loop kamera tetap memantau dan bisa menghentikan gerakan kapan saja.

## 2. Alur perilaku (behavior.py)

```
            ┌──────────────── misi utama ────────────────┐
 JELAJAH ──► DEKATI_DAUN ──► KERUK ──┬─(daun < DAUN_PER_TRIP)──► JELAJAH
   ▲  (sapu kamera,                  │
   │   maju / belok acak)            └─(rake penuh / waktu habis)──► CARI_MARK ──► KE_MARK ──► BUANG ──┐
   └─────────────────────────────────────────────────────────────────────────────────────────────────────┘

 Dicek SETIAP frame, mengalahkan misi:
   Manusia di jalur depan < MANUSIA_JARAK_CM ──► TUNGGU  (motor pause, lanjut persis dari posisi terakhir setelah aman)
   Object  di jalur depan < OBJEK_JARAK_CM   ──► HINDAR  (berhenti, belok menjauh bertahap, maju melewati, kembali ke misi)
```

| State | Kamera | Badan robot |
|---|---|---|
| JELAJAH | menyapu kiri–kanan (`SAPU_PAN`), diam beberapa frame di tiap posisi | diam saat menyapu; lalu maju `JELAJAH_MAJU_CM`, atau belok acak setiap `JELAJAH_BELOK_SETIAP` sapuan |
| DEKATI_DAUN | mengunci daun (pan & tilt ikut) | putar dulu kalau daun > 30° ke samping; lalu maju sambil belok |
| KERUK | lurus ke depan | maju sejauh (jarak daun − jarak rake + `KERUK_LEBIH_CM`) |
| CARI_MARK | menyapu di tilt lebih datar | menghadap posisi mark yang diingat, lalu putar 90° per sapuan |
| KE_MARK | mengunci mark | sama seperti mendekati daun |
| BUANG | lurus ke depan | `maju_mundur`: maju–mundur `BUANG_ULANG` kali, lalu mundur; atau `mundur` saja. Lalu putar `BALIK_DEG` |
| TUNGGU | mengikuti orang | berhenti |
| HINDAR | lurus ke depan | belok `HINDAR_LANGKAH_DEG` berulang sampai jalur bebas, lalu maju `HINDAR_LEWAT_CM` |

Detail lain:
- Saat menjelajah, daun yang terlihat tidak langsung dikejar. Robot menyelesaikan sapuan kamera dulu supaya tahu letak
  mark, lalu memilih daun terdekat yang **bukan** bagian tumpukan di mark (`ZONA_MARK_CM`). Daun yang sudah ada di rake
  juga diabaikan.
- Posisi Object diingat selama `INGAT_OBJEK_S` detik. Jadi kursi yang sudah keluar dari pandangan (misalnya di samping
  robot) tetap dihindari.

## 3. Wiring (HARDWARE = "gpio", nomor BCM)

| Fungsi | GPIO | Pin fisik | Ke |
|---|---|---|---|
| Motor A = sisi **KANAN**, arah 1 | 27 | 13 | IN1 L298N |
| Motor A = sisi **KANAN**, arah 2 | 22 | 15 | IN2 |
| Motor A = sisi **KANAN**, kecepatan | 23 | 16 | ENA |
| Motor B = sisi **KIRI**, arah 1 | 10 | 19 | IN3 |
| Motor B = sisi **KIRI**, arah 2 | 9 | 21 | IN4 |
| Motor B = sisi **KIRI**, kecepatan | 11 | 23 | ENB |
| Servo bawah = pan (geleng) | 12 | 32 | kabel oranye servo bawah |
| Servo atas = tilt (angguk) | 13 | 33 | kabel oranye servo atas |

**Hasil kalibrasi 19 Des 2026 (sudah di `config.py`):**
- Motor: B (OUT3/OUT4) = sisi kiri, A (OUT1/OUT2) = sisi kanan dengan arah dibalik.
  `MOTOR_KIRI = {"maju": 10, "mundur": 9, "enable": 11}`, `MOTOR_KANAN = {"maju": 22, "mundur": 27, "enable": 23}`.
- Servo pan: 115 = lurus ke depan, 60 = maks kiri, 170 = maks kanan (`PAN_SERVO_BATAS`).
- Servo tilt: 180 = kamera datar (paling atas), 160 = menunduk 20° (`TILT_SERVO_BATAS`). `TILT_TERBALIK = True`.
- Sudut servo tidak akan pernah keluar dari batas itu, siapa pun yang memerintah (`camera_to_servo()` di `hardware.py`).
- Belum diukur: `MOTOR_PWM_MIN`, `KECEPATAN_CM_S`, `PUTAR_DERAJAT_S`, `MOTOR_SKALA_*`, `CAM_TINGGI_CM` (langkah 3b–5 di bawah).
- Kalau `kalibrasi_servo.py` dijalankan lagi, pakai `--tanpa-sapu` (sapuan bawaannya 0–180, melewati batas braket).
| GND | — | 6, 9, 14, 20, 25, 30, 34, 39 | GND driver, GND regulator servo (**wajib disatukan**) |

- **Jumper ENA/ENB di L298N harus dilepas**, lalu pin ENA/ENB disambung ke GPIO 23 dan 11. PWM kecepatan diberikan di
  ENA/ENB, sedangkan IN1–IN4 hanya menentukan arah. Saat kecepatan 0 motor direm (`MOTOR_REM = True`) supaya
  gerakan "maju X cm" berhenti lebih tepat.
- **GPIO 9, 10, 11 adalah pin SPI0.** SPI harus mati, kalau tidak pin-nya "busy". `setup_pi.sh` sudah mematikannya
  (manual: `sudo raspi-config` → Interface Options → SPI → No, lalu reboot).
- Jalankan `python test_hw.py motor` (roda diangkat) untuk memastikan hasil kalibrasi: langkah pertama
  hanya memutar roda KIRI, maju. Kalau yang berputar roda kanan, tukar isi `MOTOR_KIRI` dan `MOTOR_KANAN` di `config.py`.
  Kalau satu sisi berputar mundur saat "maju", tukar angka `"maju"` dan `"mundur"` sisi itu.
- **Servo memakai PWM hardware** (GPIO 12 = kanal 0, GPIO 13 = kanal 1), bukan pigpio / PWM software.
  Aktifkan sekali: `bash aktifkan_pwm_hw.sh` lalu reboot. Audio analog (jack 3,5 mm) ikut mati karena memakai
  blok PWM yang sama.
- **Servo jangan diberi daya dari pin 5V Pi.** Pakai regulator 5–6 V sendiri, dan GND-nya disatukan dengan Pi.

## 4. Instalasi & urutan uji

```bash
# di laptop
scp -r robot_daun pi@<ip-pi>:~/
# di Pi
cd ~/robot_daun && bash setup_pi.sh        # lalu sudo reboot
source ~/robot_env/bin/activate
```

Urutan uji (wajib berurutan; setiap langkah memastikan langkah berikutnya aman):

| # | Perintah | Yang dicek / diisi di config.py |
|---|---|---|
| 0 | `python webcam.py` | resolusi & FPS asli webcam (harus ±30 fps; rendah = ruangan gelap) |
| 1 | `python benchmark.py` | FPS model (tulis di laporan) |
| 2 | `python kalibrasi_servo.py --stream` | `PAN_SERVO_TENGAH`, `TILT_SERVO_DATAR`, `PAN/TILT_TERBALIK` |
| 3 | `python test_hw.py motor` (roda diangkat) | arah putar motor benar |
| 3b | `python kalibrasi_motor.py` → `cari` (robot di lantai, rake terpasang) | `MOTOR_PWM_MIN`, saran `SPEED_PUTAR` |
| 4 | `python kalibrasi_motor.py` (ukur, lurus, ukurputar) (robot di lantai) | `KECEPATAN_CM_S`, `PUTAR_DERAJAT_S` (ulangi tiap kali kecepatan/PWM diubah) |
| 5 | ukur tinggi lensa dari tanah | `CAM_TINGGI_CM` |
| 6 | `python test_hw.py jarak` + meteran | jarak perkiraan ≈ jarak meteran (±10%) |
| 7 | `python main.py --hardware dummy --stream` | logika jalan, motor & servo belum bergerak; lihat kamera di browser |
| 8 | `python main.py --stream --record misi1.mp4` | misi penuh, sambil dipantau di browser |

**Melihat kamera saat program jalan**
- `--stream` → buka `http://<ip-pi>:8080` di browser laptop/HP yang satu WiFi dengan Pi (alamatnya dicetak di terminal).
  Tampil gambar kamera + kotak deteksi + state robot. Cocok untuk robot yang bergerak dan untuk mode otomatis nanti.
- `--show` → jendela di layar Pi. Hanya bisa dari terminal di desktop Pi (monitor HDMI atau VNC), tidak lewat SSH biasa.
- Berhenti: Ctrl+C di terminal (atau tekan `q` di jendela `--show`).

`main.py` selalu menulis `log_misi.csv` (FPS, state, pan/tilt, jarak target, perintah motor per frame). Opsi `--record`
menyimpan video dengan overlay. Keduanya bisa dipakai untuk laporan.

## 5. Mode otomatis (jalan sendiri saat Pi dinyalakan)

```bash
cd ~/robot_daun && bash pasang_otomatis.sh      # sekali saja
```
Setelah itu setiap Pi dinyalakan: program jalan sendiri → halaman kamera aktif di `http://<ip-pi>:8080` →
robot mulai bergerak 15 detik kemudian (`TUNDA` di `pasang_otomatis.sh`). Kalau webcam belum siap, program mencoba
lagi tiap 3 detik; kalau program error, dijalankan ulang otomatis setelah 5 detik. Log tersimpan di `logs/`.

| Perintah | Fungsi |
|---|---|
| tombol **JEDA** / **LANJUT** di halaman kamera | motor berhenti / jalan lagi (program tetap hidup) |
| `sudo systemctl stop robot` | hentikan program |
| `sudo systemctl start robot` / `restart robot` | jalankan lagi / setelah mengubah `config.py` |
| `journalctl -u robot -f` | lihat pesan program secara langsung |
| `bash pasang_otomatis.sh hapus` | kembali ke mode manual |

Selama mode otomatis aktif, **jangan jalankan `python main.py` / `test_hw.py` bersamaan** (kamera & GPIO bentrok).
Hentikan dulu dengan `sudo systemctl stop robot`.

## 6. Simulator (tanpa hardware)

```bash
python sim.py                       # 300 detik, hasil video sim.mp4
python sim.py --tanpa-video --seed 3 --durasi 600   # ringkasan cepat
```
Simulator menjalankan file yang **sama** dengan robot (`behavior.py`, `camera_ctrl.py`, `motion.py`, `geometry.py`,
`config.py`). Deteksi YOLO diganti deteksi sintetis yang kadang gagal. Kecepatan robot sengaja dibuat 10% berbeda
dari kalibrasi supaya odometri melenceng seperti aslinya. Simulator berguna untuk mencoba nilai parameter sebelum
mengujinya di lapangan.

## 7. Parameter yang paling sering diubah

| Masalah di lapangan | Ubah |
|---|---|
| Kamera bergoyang saat mengunci target | turunkan `KP_KAMERA` (mis. 0,25) atau naikkan `ZONA_MATI_KAMERA_DEG` |
| Servo gemetar walau kamera diam | cek `bash aktifkan_pwm_hw.sh` sudah dijalankan + reboot; servo pakai regulator sendiri, GND disatukan |
| Robot berbelok zig-zag | mode P: turunkan `KP_BELOK_P`; mode PID: turunkan `KP_BELOK`/`KI_BELOK`, naikkan `KD_BELOK` sedikit |
| Robot selalu sedikit melenceng ke satu sisi saat mendekati daun | pakai `KENDALI_MODE = "PI"` atau `"PID"` (suku I menghapus sisa error) |
| Roda berdengung tapi robot tidak jalan / tersendat saat mulai | `python kalibrasi_motor.py` → `cari`, lalu `simpan`; naikkan `MOTOR_KICK_S` sedikit |
| Daun tidak masuk rake | naikkan `KERUK_LEBIH_CM`, turunkan `SPEED_PELAN` |
| Daun tertinggal saat belok | turunkan `SPEED_PUTAR` |
| Berhenti terlalu jauh / terlalu dekat dari mark | `JARAK_BUANG_CM` |
| Daun tidak lepas dari rake | `BUANG_MODE="maju_mundur"`, naikkan `BUANG_ULANG` |
| Terlalu sering berhenti karena orang jauh | turunkan `MANUSIA_JARAK_CM` |
| Benda tertentu dianggap halangan / tidak | ubah daftar `COCO_OBJECT_CLASSES` |

## 8. Batasan yang perlu diketahui (dan ditulis di laporan)

- **Kamera hanya melihat ke depan.** Saat mundur (aksi BUANG), robot tidak bisa melihat halangan di belakangnya.
- **Saat menunduk mengunci daun, kamera tidak melihat jauh ke depan.** Halangan yang baru muncul di jalur pada saat itu
  baru terdeteksi setelah kamera kembali datar.
- **"Object" hanya benda yang dikenal COCO.** Batu, dinding, pot, dan tepi taman tidak terdeteksi sebagai halangan.
  Bumper switch atau sensor jarak murah di depan sangat disarankan sebagai pengaman tambahan.
- **Odometri tanpa encoder akan melenceng seiring waktu.** Program hanya memakainya untuk ingatan jangka pendek
  (posisi mark diperbarui setiap kali terlihat).
- **Jumlah daun di rake hanya dihitung**, bukan dilihat. Kalau daun gagal masuk rake, hitungan tetap bertambah.

## 9. Sistem kendali arah: P vs PID (folder `kendali/`)

Yang dikendalikan adalah **arah badan robot** saat mendekati daun atau mark:

```
 error e (°) = arah target dari kamera ──► [ P / PI / PID ] ──► u (%) ──► kiri = dasar + u, kanan = dasar − u
      ▲                                                                                   │
      └──────────────────────── kamera + YOLO (tiap frame) ◄── robot berbelok ◄───────────┘
```

| File | Isi |
|---|---|
| `kendali/pid.py` | kelas PID diskret: dt dari waktu nyata, anti-windup, filter suku D, reset otomatis saat jeda |
| `kendali/__init__.py` | memilih pengendali sesuai `KENDALI_MODE` di `config.py` |
| `kendali/metrik.py` | IAE, RMS error, sisa error, overshoot, jumlah zig-zag |
| `kendali/analisis_log.py` | membandingkan log misi robot asli |
| `kendali/bandingkan_sim.py` | membandingkan P / PI / PID di simulator |

Pilih di `config.py`: `KENDALI_MODE = "P"` (sama persis dengan program lama, `KP_BELOK_P = 1.2`), `"PI"`, atau `"PID"`.
Nilai P, I, D, dan u setiap frame tampil di overlay kamera dan tersimpan di log CSV (kolom `kendali` … `dt`).

**Membandingkan di robot asli** (arena, susunan daun, dan posisi awal dibuat sama):
```bash
# KENDALI_MODE = "P"
python main.py --stream --log log_P.csv
# KENDALI_MODE = "PID"
python main.py --stream --log log_PID.csv
python -m kendali.analisis_log log_P.csv log_PID.csv --grafik     # --grafik butuh matplotlib (jalankan di laptop)
```

**Membandingkan di simulator** (cepat, tanpa robot): `python -m kendali.bandingkan_sim`.
Simulator bisa meniru motor kanan yang lebih lemah (`--motor-kanan 0.85`) dan FPS rendah (`--fps 1`).

Catatan penting untuk laporan:
- Suku **I** berguna karena motor kiri dan kanan hampir tidak pernah sama kuat. Dengan P saja, robot selalu menyisakan
  error arah beberapa derajat; suku I menghapusnya.
- Suku **D** dan **I** butuh FPS yang cukup. Di simulator, PID lebih baik dari P pada 4 FPS, tetapi pada 2 FPS (motor
  seimbang) PID justru lebih banyak overshoot. Karena itu FPS perlu dinaikkan dulu sebelum membandingkan.
- Kamera pan-tilt saat mengunci target masih memakai pengendali P (`KP_KAMERA`).
