"""Lightweight OpenCV person/face detector and live-view overlay for Orin Nano 4 GB.

Supports five CPU-friendly backends (no PyTorch required):
  - yolox     : OpenCV Zoo YOLOX-S ONNX (object_detection_yolox_2022nov.onnx in
                ~/ugv_jetson/models/), COCO person class, 416 px input (~120 ms on the
                Orin Nano CPU) — real person detection, works with partial bodies
  - yunet     : OpenCV FaceDetectorYN (face_detection_yunet_2023mar.onnx in
                ~/ugv_jetson/models/) — detects small/distant & angled faces
  - mobilenet : MobileNet-SSD Caffe model in ~/ugv_jetson/models/
                (VOC class 15 = person; OpenCV 4 only — removed in OpenCV 5)
  - face      : Haar frontal-face cascade in ~/ugv_jetson/models/
  - hog       : OpenCV built-in HOG full-body people detector (no model files)
  - auto      : tries yolox -> yunet -> mobilenet -> face -> hog in order

When running a face backend (yunet or face) and no face is visible (e.g. person
is far away or turned sideways), an optional HOG full-body fallback aims toward
the person's head/upper torso so the turret turns and locks onto the face.
"""
from __future__ import annotations

from pathlib import Path
from typing import Iterable, Optional

from .tracker import Detection, TurretCommand

DEFAULT_MODEL_DIR = Path.home() / "ugv_jetson" / "models"
MOBILENET_PERSON_CLASS_ID = 15
YUNET_MODEL_NAME = "face_detection_yunet_2023mar.onnx"
YOLOX_MODEL_NAME = "object_detection_yolox_2022nov.onnx"
YOLOX_PERSON_CLASS = 0  # COCO
YOLOX_STRIDES = (8, 16, 32)


def yolox_grids(size: int):
    """Grid offsets and strides for a square YOLOX input of ``size`` px (size % 32 == 0)."""
    import numpy as np

    grids, strides = [], []
    for s in YOLOX_STRIDES:
        n = size // s
        xs, ys = np.meshgrid(np.arange(n), np.arange(n))
        g = np.stack((xs, ys), 2).reshape(-1, 2)
        grids.append(g)
        strides.append(np.full((g.shape[0], 1), s))
    return np.concatenate(grids, 0).astype(np.float32), np.concatenate(strides, 0).astype(np.float32)


def yolox_decode_people(raw, size: int, scale: float, frame_w: int, frame_h: int, min_score: float, nms_iou: float = 0.45):
    """Decode raw YOLOX output ``(1, N, 85)`` into person boxes (normalised xywh centre form).

    Returns a list of ``(cx, cy, w, h, score)`` in 0..1 image coordinates. ``scale`` is the
    letterbox ratio used to fit the frame into the ``size`` x ``size`` input (top-left padded).
    """
    import numpy as np

    out = np.asarray(raw, dtype=np.float32)
    if out.ndim == 3:
        out = out[0]
    grids, strides = yolox_grids(size)
    if out.shape[0] != grids.shape[0]:
        raise ValueError(f"unexpected YOLOX output rows {out.shape[0]} for input {size}")
    xy = (out[:, 0:2] + grids) * strides
    wh = np.exp(np.clip(out[:, 2:4], -10.0, 10.0)) * strides
    scores = out[:, 4] * out[:, 5 + YOLOX_PERSON_CLASS]
    keep = scores >= min_score
    if not np.any(keep):
        return []
    xy, wh, scores = xy[keep], wh[keep], scores[keep]
    x1 = (xy[:, 0] - wh[:, 0] / 2.0) / scale
    y1 = (xy[:, 1] - wh[:, 1] / 2.0) / scale
    x2 = (xy[:, 0] + wh[:, 0] / 2.0) / scale
    y2 = (xy[:, 1] + wh[:, 1] / 2.0) / scale
    x1 = np.clip(x1, 0.0, frame_w)
    x2 = np.clip(x2, 0.0, frame_w)
    y1 = np.clip(y1, 0.0, frame_h)
    y2 = np.clip(y2, 0.0, frame_h)
    # greedy NMS (pure numpy: avoids cv2 API differences between OpenCV 4 and 5)
    order = np.argsort(-scores)
    picked = []
    areas = np.maximum(0.0, x2 - x1) * np.maximum(0.0, y2 - y1)
    while order.size:
        i = int(order[0])
        picked.append(i)
        if order.size == 1:
            break
        rest = order[1:]
        iw = np.maximum(0.0, np.minimum(x2[i], x2[rest]) - np.maximum(x1[i], x1[rest]))
        ih = np.maximum(0.0, np.minimum(y2[i], y2[rest]) - np.maximum(y1[i], y1[rest]))
        inter = iw * ih
        iou = inter / np.maximum(areas[i] + areas[rest] - inter, 1e-9)
        order = rest[iou <= nms_iou]
    people = []
    for i in picked:
        bw, bh = float(x2[i] - x1[i]), float(y2[i] - y1[i])
        if bw < 4.0 or bh < 8.0:
            continue
        people.append((
            float(x1[i] + x2[i]) / 2.0 / frame_w,
            float(y1[i] + y2[i]) / 2.0 / frame_h,
            bw / frame_w,
            bh / frame_h,
            float(scores[i]),
        ))
    return people


def _make_hog(cv2):
    if hasattr(cv2, "HOGDescriptor") and hasattr(cv2, "HOGDescriptor_getDefaultPeopleDetector"):
        hog = cv2.HOGDescriptor()
        hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        return hog
    return None


class PersonDetector:
    def __init__(
        self,
        backend: str = "auto",
        model_dir: Optional[str | Path] = None,
        min_score: float = 0.5,
        hog_fallback: bool = True,
        yolox_size: int = 416,
    ) -> None:
        import cv2

        self._cv2 = cv2
        self.min_score = float(min_score)
        mdir = Path(model_dir) if model_dir else DEFAULT_MODEL_DIR
        self.backend = ""
        self._yolox = None
        self._yolox_size = int(yolox_size)
        self._yunet = None
        self._yunet_size: Optional[tuple[int, int]] = None
        self._net = None
        self._cascade = None
        self._hog = None
        self._hog_fallback = None

        order = ["yolox", "yunet", "mobilenet", "face", "hog"] if backend == "auto" else [backend]
        for choice in order:
            if choice == "yolox":
                onnx = mdir / YOLOX_MODEL_NAME
                if self._yolox_size % 32 == 0 and hasattr(cv2.dnn, "readNet") and onnx.is_file():
                    try:
                        import numpy  # noqa: F401
                    except ImportError:
                        continue
                    self._yolox = cv2.dnn.readNet(str(onnx))
                    self.backend = "yolox"
                    return
            elif choice == "yunet":
                onnx = mdir / YUNET_MODEL_NAME
                if hasattr(cv2, "FaceDetectorYN") and onnx.is_file():
                    self._yunet = cv2.FaceDetectorYN.create(
                        str(onnx),
                        "",
                        (640, 480),
                        max(0.35, min(0.75, self.min_score)),
                        0.3,
                        50,
                    )
                    self._yunet_size = (640, 480)
                    self.backend = "yunet"
                    if hog_fallback:
                        self._hog_fallback = _make_hog(cv2)
                    return
            elif choice == "mobilenet":
                proto = mdir / "deploy.prototxt"
                weights = mdir / "mobilenet_iter_73000.caffemodel"
                if hasattr(cv2.dnn, "readNetFromCaffe") and proto.is_file() and weights.is_file():
                    self._net = cv2.dnn.readNetFromCaffe(str(proto), str(weights))
                    self.backend = "mobilenet"
                    return
            elif choice == "face":
                xml = mdir / "haarcascade_frontalface_default.xml"
                if hasattr(cv2, "CascadeClassifier") and xml.is_file():
                    cas = cv2.CascadeClassifier(str(xml))
                    if not cas.empty():
                        self._cascade = cas
                        self.backend = "face"
                        if hog_fallback:
                            self._hog_fallback = _make_hog(cv2)
                        return
            elif choice == "hog":
                hog = _make_hog(cv2)
                if hog is not None:
                    self._hog = hog
                    self.backend = "hog"
                    return
            else:
                raise ValueError(f"unknown detector backend: {choice!r}")
        raise RuntimeError(f"no detector backend available for {backend!r} in {mdir}")

    def _detect_hog(self, frame, hog, *, aim_head: bool = False) -> list[Detection]:
        cv2 = self._cv2
        h, w = frame.shape[:2]
        scale = min(1.0, 320.0 / w)
        small = cv2.resize(frame, (int(w * scale), int(h * scale))) if scale < 1.0 else frame
        rects, weights = hog.detectMultiScale(small, winStride=(8, 8), padding=(4, 4), scale=1.05)
        sh, sw = small.shape[:2]
        out: list[Detection] = []
        for (x, y, bw, bh), wt in zip(rects, weights):
            score = min(1.0, max(0.0, float(wt)))
            if score >= self.min_score:
                # Full-body boxes have the face near the top quarter; aiming there keeps head in view.
                cy_px = (float(y) + (0.25 if aim_head else 0.5) * float(bh))
                out.append(
                    Detection(
                        cx=float(x + bw / 2.0) / float(sw),
                        cy=cy_px / float(sh),
                        w=float(bw) / float(sw),
                        h=float(bh) / float(sh),
                        score=score,
                        label="person",
                    )
                )
        return out

    def detect(self, frame) -> list[Detection]:
        cv2 = self._cv2
        if frame is None or getattr(frame, "size", 0) == 0:
            return []
        h, w = frame.shape[:2]
        if w <= 0 or h <= 0:
            return []

        if self.backend == "yolox":
            import numpy as np

            size = self._yolox_size
            scale = min(size / float(h), size / float(w))
            nw, nh = max(1, int(w * scale)), max(1, int(h * scale))
            resized = cv2.resize(frame, (nw, nh))
            canvas = np.full((size, size, 3), 114, dtype=np.uint8)
            canvas[:nh, :nw] = resized
            blob = cv2.dnn.blobFromImage(canvas, 1.0, (size, size), swapRB=False)
            self._yolox.setInput(blob)
            raw = self._yolox.forward()
            people = yolox_decode_people(raw, size, scale, w, h, self.min_score)
            return [
                Detection(cx=cx, cy=cy, w=bw, h=bh, score=min(1.0, sc), label="person")
                for (cx, cy, bw, bh, sc) in people
            ]

        if self.backend == "yunet":
            if self._yunet_size != (w, h):
                self._yunet.setInputSize((w, h))
                self._yunet_size = (w, h)
            _, raw = self._yunet.detect(frame)
            out: list[Detection] = []
            if raw is not None:
                for row in raw:
                    x, y, bw, bh = float(row[0]), float(row[1]), float(row[2]), float(row[3])
                    score = float(row[-1])
                    if bw > 4.0 and bh > 4.0 and score >= self.min_score:
                        cx = max(0.0, min(1.0, (x + bw / 2.0) / float(w)))
                        cy = max(0.0, min(1.0, (y + bh / 2.0) / float(h)))
                        out.append(
                            Detection(
                                cx=cx,
                                cy=cy,
                                w=max(0.0, min(1.0, bw / float(w))),
                                h=max(0.0, min(1.0, bh / float(h))),
                                score=min(1.0, score),
                                label="face",
                            )
                        )
            if not out and self._hog_fallback is not None:
                return self._detect_hog(frame, self._hog_fallback, aim_head=True)
            return out

        if self.backend == "mobilenet":
            blob = cv2.dnn.blobFromImage(cv2.resize(frame, (300, 300)), 0.007843, (300, 300), 127.5)
            self._net.setInput(blob)
            raw = self._net.forward()
            out = []
            for i in range(raw.shape[2]):
                score = float(raw[0, 0, i, 2])
                cls_id = int(raw[0, 0, i, 1])
                if cls_id != MOBILENET_PERSON_CLASS_ID or score < self.min_score:
                    continue
                x1 = max(0.0, min(1.0, float(raw[0, 0, i, 3])))
                y1 = max(0.0, min(1.0, float(raw[0, 0, i, 4])))
                x2 = max(0.0, min(1.0, float(raw[0, 0, i, 5])))
                y2 = max(0.0, min(1.0, float(raw[0, 0, i, 6])))
                bw, bh = x2 - x1, y2 - y1
                if bw > 0.02 and bh > 0.02:
                    out.append(Detection(cx=(x1 + x2) / 2.0, cy=(y1 + y2) / 2.0, w=bw, h=bh, score=score, label="person"))
            return out

        if self.backend == "face":
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            if hasattr(cv2, "equalizeHist"):
                gray = cv2.equalizeHist(gray)
            faces = self._cascade.detectMultiScale(gray, scaleFactor=1.1, minNeighbors=4, minSize=(16, 16))
            out = [
                Detection(
                    cx=float(x + bw / 2.0) / float(w),
                    cy=float(y + bh / 2.0) / float(h),
                    w=float(bw) / float(w),
                    h=float(bh) / float(h),
                    score=0.85,
                    label="face",
                )
                for (x, y, bw, bh) in faces
            ]
            if not out and self._hog_fallback is not None:
                return self._detect_hog(frame, self._hog_fallback, aim_head=True)
            return out

        return self._detect_hog(frame, self._hog, aim_head=False)


def annotate_and_encode_jpeg(
    frame,
    detections: Iterable[Detection],
    selected: Optional[Detection],
    cmd: TurretCommand,
    deadband: float,
    armed: bool,
    quality: int = 60,
) -> Optional[bytes]:
    """Draw detection boxes, deadband rectangle, and lock state onto a BGR frame and encode JPEG."""
    import cv2

    if frame is None or getattr(frame, "size", 0) == 0:
        return None
    img = frame.copy()
    h, w = img.shape[:2]

    # Deadband rectangle & centre crosshair
    dx, dy = int(deadband * w), int(deadband * h)
    cx, cy = w // 2, h // 2
    cv2.rectangle(img, (cx - dx, cy - dy), (cx + dx, cy + dy), (255, 166, 88), 1)
    cv2.line(img, (cx - 12, cy), (cx + 12, cy), (255, 166, 88), 1)
    cv2.line(img, (cx, cy - 12), (cx, cy + 12), (255, 166, 88), 1)

    for d in detections:
        x1 = int((d.cx - d.w / 2.0) * w)
        y1 = int((d.cy - d.h / 2.0) * h)
        x2 = int((d.cx + d.w / 2.0) * w)
        y2 = int((d.cy + d.h / 2.0) * h)
        is_sel = selected is not None and d == selected
        color = (80, 185, 63) if (is_sel and cmd.locked) else ((62, 136, 240) if is_sel else (140, 140, 140))
        cv2.rectangle(img, (x1, y1), (x2, y2), color, 2 if is_sel else 1)
        cv2.putText(
            img,
            f"{d.label} {int(d.score * 100)}%",
            (x1 + 4, max(18, y1 - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            color,
            1,
            cv2.LINE_AA,
        )

    badge = f"{cmd.mode.upper() if armed else 'DISARMED'}  pan:{cmd.pan_deg:+.1f}  tilt:{cmd.tilt_deg:+.1f}  LED:{cmd.led_head}"
    badge_color = (80, 185, 63) if (armed and cmd.locked) else ((34, 153, 210) if armed else (160, 160, 160))
    cv2.rectangle(img, (8, 8), (min(w - 8, 430), 34), (17, 17, 17), -1)
    cv2.putText(img, badge, (14, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.52, badge_color, 1, cv2.LINE_AA)

    ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    return bytes(buf) if ok else None
