"""
Siaran kamera (MJPEG) lewat WiFi -> buka di browser laptop/HP:  http://<ip-pi>:8080
Dipakai oleh main.py --stream. Gambar hanya di-encode kalau ada yang menonton (hemat CPU Pi 3).
Halaman juga punya tombol JEDA / LANJUT (motor berhenti / jalan lagi) dan baris status robot.

Program lain (mis. kalibrasi_servo.py) bisa memberi halaman sendiri:
    MjpegStream(port, halaman=b"<html>...", perintah=fungsi, info=fungsi)
    POST /cmd  (JSON)  -> perintah(dict) -> JSON balasan
    GET /status        -> {"status", "jeda", "info": info()}
"""
import json
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2

HALAMAN = b"""<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Kamera Robot Daun</title>
<style>
body{margin:0;background:#111;color:#ddd;font-family:sans-serif;text-align:center}
img{width:100%;max-width:800px;height:auto;background:#000;display:block;margin:6px auto}
#st{font-size:15px;margin:6px;min-height:1.3em}
button{font-size:20px;padding:12px 26px;margin:6px;border:0;border-radius:10px;color:#fff}
#jeda{background:#c62828}#lanjut{background:#2e7d32}
</style></head>
<body>
<div id="st">menghubungkan...</div>
<img src="/video" alt="menunggu gambar kamera...">
<button id="jeda" onclick="kirim('/jeda')">JEDA</button>
<button id="lanjut" onclick="kirim('/lanjut')">LANJUT</button>
<script>
function kirim(u){fetch(u,{method:'POST'}).then(cek)}
function cek(){fetch('/status').then(r=>r.json()).then(d=>{
  document.getElementById('st').textContent=(d.jeda?'[JEDA] ':'')+d.status})
  .catch(()=>{document.getElementById('st').textContent='program robot tidak terhubung'})}
setInterval(cek,1000);cek();
</script></body></html>"""


def ip_pi():
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))          # tidak benar-benar mengirim data
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "<ip-pi>"


class MjpegStream:
    def __init__(self, port=8080, quality=70, halaman=None, perintah=None, info=None):
        self.quality = quality
        self.halaman, self.perintah, self.info = halaman, perintah, info
        self.jpg, self.seq, self.viewers = None, 0, 0
        self.jeda, self.tombol, self.status = False, 0, "memulai..."
        self.cond = threading.Condition()
        stream = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):          # jangan penuhi terminal dengan log HTTP
                pass

            def do_GET(self):
                if self.path in ("/", "/index.html"):
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html")
                    self.end_headers()
                    self.wfile.write(stream.halaman or HALAMAN)
                elif self.path.startswith("/video"):
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.send_header("Cache-Control", "no-cache")
                    self.end_headers()
                    stream._kirim(self.wfile)
                elif self.path.startswith("/status"):
                    self._json()
                else:
                    self.send_error(404)

            def do_POST(self):
                if self.path in ("/jeda", "/lanjut"):
                    stream.jeda = self.path == "/jeda"
                    stream.tombol += 1
                    print("Tombol web:", self.path[1:].upper(), flush=True)
                    self._json()
                elif self.path == "/cmd" and stream.perintah:
                    try:
                        n = int(self.headers.get("Content-Length") or 0)
                        hasil = stream.perintah(json.loads(self.rfile.read(n) or b"{}")) or {}
                    except Exception as e:                      # perintah salah -> tampilkan di halaman
                        hasil = {"error": f"{e.__class__.__name__}: {e}"}
                    self._json(hasil)
                else:
                    self.send_error(404)

            def _json(self, extra=None):
                d = {"status": stream.status, "jeda": stream.jeda}
                if stream.info:
                    d["info"] = stream.info()
                d.update(extra or {})
                body = json.dumps(d).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                self.wfile.write(body)

        self.server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        print(f"Siaran kamera: buka http://{ip_pi()}:{port} di browser (laptop/HP satu WiFi dengan Pi)", flush=True)

    @property
    def ditonton(self):
        return self.viewers > 0

    def update(self, frame):
        if not self.ditonton:
            return
        ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if ok:
            with self.cond:
                self.jpg, self.seq = buf.tobytes(), self.seq + 1
                self.cond.notify_all()

    def _kirim(self, out):
        with self.cond:
            self.viewers += 1
            last = self.seq                         # tunggu frame BARU (jangan kirim gambar lama)
        try:
            while True:
                with self.cond:
                    self.cond.wait_for(lambda: self.seq != last, timeout=5)
                    jpg, last = self.jpg, self.seq
                if jpg is None:
                    continue
                out.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                          + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                out.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass                                    # browser ditutup
        finally:
            with self.cond:
                self.viewers -= 1

    def close(self):
        self.server.shutdown()
        self.server.server_close()
