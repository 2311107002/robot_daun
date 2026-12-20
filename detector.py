"""
Detektor YOLOv8 (NCNN) tanpa PyTorch / Ultralytics.
Hanya butuh: numpy, opencv, ncnn, pyyaml  -> ringan untuk Raspberry Pi 3 (RAM 1 GB).

  NcnnYolo      : menjalankan satu model YOLOv8 hasil export NCNN
  DualDetector  : model custom (daun, mark) + model COCO (Manusia, Object)
"""
import time
from pathlib import Path

import cv2
import ncnn
import numpy as np
import yaml


class NcnnYolo:
    def __init__(self, model_dir, threads=4):
        model_dir = Path(model_dir)
        self.net = ncnn.Net()
        self.net.opt.num_threads = threads
        self.net.opt.use_vulkan_compute = False
        if self.net.load_param(str(model_dir / "model.ncnn.param")) != 0:
            raise RuntimeError(f"Gagal memuat {model_dir / 'model.ncnn.param'}")
        if self.net.load_model(str(model_dir / "model.ncnn.bin")) != 0:
            raise RuntimeError(f"Gagal memuat {model_dir / 'model.ncnn.bin'}")
        with open(model_dir / "metadata.yaml") as f:
            meta = yaml.safe_load(f)
        self.names = {int(k): v for k, v in meta["names"].items()}
        self.imgsz = int(meta["imgsz"][0])   # ukuran input tetap sesuai saat export (mis. 320)
        self.last_ms = 0.0

    def _letterbox(self, img):
        h, w = img.shape[:2]
        r = min(self.imgsz / h, self.imgsz / w)
        nw, nh = round(w * r), round(h * r)
        W = H = self.imgsz
        dx, dy = (W - nw) // 2, (H - nh) // 2
        out = np.full((H, W, 3), 114, np.uint8)
        out[dy:dy + nh, dx:dx + nw] = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
        return out, r, dx, dy

    def __call__(self, bgr, conf=0.35, iou=0.5, classes=None):
        """Kembalikan list (cls_id, score, x1, y1, x2, y2) dalam koordinat frame asli."""
        t0 = time.perf_counter()
        img, r, dx, dy = self._letterbox(bgr)
        x = np.ascontiguousarray(img[:, :, ::-1].transpose(2, 0, 1), dtype=np.float32) / 255.0
        ex = self.net.create_extractor()
        ex.input("in0", ncnn.Mat(x).clone())
        _, out = ex.extract("out0")
        p = np.array(out).T                         # (N, 4 + jumlah_kelas)
        scores_all = p[:, 4:]
        cls = scores_all.argmax(1)
        score = scores_all[np.arange(len(cls)), cls]
        keep = score > conf
        if classes is not None:
            keep &= np.isin(cls, list(classes))
        p, cls, score = p[keep], cls[keep], score[keep]
        dets = []
        if len(p):
            cx, cy, w, h = p[:, 0], p[:, 1], p[:, 2], p[:, 3]
            off = cls * 4096.0                       # NMS per kelas (trik offset)
            boxes = np.stack([cx - w / 2 + off, cy - h / 2, w, h], 1)
            idx = cv2.dnn.NMSBoxes(boxes.tolist(), score.tolist(), conf, iou)
            H0, W0 = bgr.shape[:2]
            for i in np.array(idx).reshape(-1):
                x1 = (cx[i] - w[i] / 2 - dx) / r
                y1 = (cy[i] - h[i] / 2 - dy) / r
                x2 = (cx[i] + w[i] / 2 - dx) / r
                y2 = (cy[i] + h[i] / 2 - dy) / r
                dets.append((int(cls[i]), float(score[i]),
                             float(np.clip(x1, 0, W0)), float(np.clip(y1, 0, H0)),
                             float(np.clip(x2, 0, W0)), float(np.clip(y2, 0, H0))))
        self.last_ms = (time.perf_counter() - t0) * 1000
        return dets


def _iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


class DualDetector:
    """Gabungan model custom (daun, mark) dan COCO (person -> Manusia, lainnya -> Object).

    Setiap deteksi berupa dict: label, detail, conf, box (x1, y1, x2, y2).
    """

    COLORS = {"daun": (40, 200, 40), "mark": (0, 0, 255), "Object": (0, 165, 255), "Manusia": (255, 0, 200)}

    def __init__(self, custom_dir, coco_dir=None, threads=4, conf_custom=0.35, conf_coco=0.40,
                 iou=0.5, object_classes=None, coco_every=3, drop_object_iou=0.5):
        self.custom = NcnnYolo(custom_dir, threads)
        self.coco = NcnnYolo(coco_dir, threads) if coco_dir else None
        self.cc, self.co, self.iou = conf_custom, conf_coco, iou
        self.coco_every, self.drop_iou = max(1, coco_every), drop_object_iou
        self._n, self._coco_cache, self.coco_ran = 0, [], False
        if self.coco:
            names = self.coco.names
            self.person = next(k for k, v in names.items() if v == "person")
            if object_classes is None:
                obj = [k for k in names if k != self.person]
            else:
                unknown = set(object_classes) - set(names.values())
                if unknown:
                    raise ValueError(f"Nama kelas COCO tidak dikenal: {unknown}")
                obj = [k for k, v in names.items() if v in object_classes and k != self.person]
            self.coco_ids = [self.person] + obj

    def __call__(self, frame):
        dets = [{"label": self.custom.names[c], "detail": self.custom.names[c], "conf": s, "box": b}
                for c, s, *b in self.custom(frame, self.cc, self.iou)]
        self.coco_ran = False
        if self.coco:
            if self._n % self.coco_every == 0:      # COCO tidak perlu tiap frame -> hemat CPU
                self.coco_ran = True
                self._coco_cache = []
                for c, s, *b in self.coco(frame, self.co, self.iou, self.coco_ids):
                    label = "Manusia" if c == self.person else "Object"
                    self._coco_cache.append({"label": label, "detail": self.coco.names[c], "conf": s, "box": b})
            self._n += 1
            custom_boxes = [d["box"] for d in dets]
            for d in self._coco_cache:                  # botol mark sering terbaca COCO 'bottle' -> buang
                if d["label"] == "Object" and any(_iou(d["box"], cb) > self.drop_iou for cb in custom_boxes):
                    continue
                dets.append(d)
        return dets

    @classmethod
    def draw(cls, frame, dets):
        for d in dets:
            x1, y1, x2, y2 = map(int, d["box"])
            col = cls.COLORS.get(d["label"], (255, 255, 255))
            txt = d["label"] + (f'({d["detail"]})' if d["label"] == "Object" else "") + f' {d["conf"]:.2f}'
            cv2.rectangle(frame, (x1, y1), (x2, y2), col, 2)
            cv2.putText(frame, txt, (x1, max(12, y1 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)
        return frame
