import sys
import types
from pathlib import Path

import pytest

from ugv_turret.detector import PersonDetector, YUNET_MODEL_NAME


class _FakeFrame:
    def __init__(self, h: int = 480, w: int = 640) -> None:
        self.shape = (h, w, 3)
        self.size = h * w * 3


def _make_fake_cv2(*, yunet_faces=None, haar_faces=None, hog_rects=None):
    hog_rects = hog_rects or ([], [])
    calls = {"yunet_size": [], "haar_kwargs": None, "equalized": False}

    class _FakeYuNet:
        def setInputSize(self, sz):
            calls["yunet_size"].append(sz)

        def detect(self, frame):
            return 1, yunet_faces

    class _FakeFaceDetectorYN:
        @staticmethod
        def create(model, cfg, sz, score_thr, nms_thr, top_k):
            return _FakeYuNet()

    class _FakeCascade:
        def __init__(self, path):
            self.path = path

        def empty(self):
            return False

        def detectMultiScale(self, gray, **kwargs):
            calls["haar_kwargs"] = kwargs
            return haar_faces or []

    class _FakeHOG:
        def setSVMDetector(self, det):
            pass

        def detectMultiScale(self, img, **kwargs):
            return hog_rects

    cv2 = types.SimpleNamespace(
        COLOR_BGR2GRAY=6,
        dnn=types.SimpleNamespace(),
        FaceDetectorYN=_FakeFaceDetectorYN,
        CascadeClassifier=_FakeCascade,
        HOGDescriptor=_FakeHOG,
        HOGDescriptor_getDefaultPeopleDetector=lambda: [1.0],
        cvtColor=lambda img, code: img,
        equalizeHist=lambda gray: (calls.__setitem__("equalized", True) or gray),
        resize=lambda img, size: _FakeFrame(size[1], size[0]),
    )
    return cv2, calls


def test_yunet_detects_small_distant_face_and_falls_back_to_hog(monkeypatch, tmp_path: Path):
    (tmp_path / YUNET_MODEL_NAME).write_bytes(b"fake-onnx")
    # Small 14x14 distant face at (100, 120)
    yunet_out = [[100.0, 120.0, 14.0, 14.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.88]]
    cv2, calls = _make_fake_cv2(
        yunet_faces=yunet_out,
        hog_rects=([(120, 60, 60, 140)], [0.9]),
    )
    monkeypatch.setitem(sys.modules, "cv2", cv2)

    det = PersonDetector(backend="auto", model_dir=tmp_path, min_score=0.5)
    assert det.backend == "yunet"
    faces = det.detect(_FakeFrame(480, 640))
    assert len(faces) == 1
    assert faces[0].label == "face"
    assert faces[0].cx == pytest.approx(107.0 / 640.0)
    assert faces[0].cy == pytest.approx(127.0 / 480.0)

    # Now no face visible -> HOG fallback aims at upper torso/head (y + 0.25*h)
    cv2_empty, _ = _make_fake_cv2(
        yunet_faces=None,
        hog_rects=([(120, 60, 60, 140)], [0.9]),
    )
    monkeypatch.setitem(sys.modules, "cv2", cv2_empty)
    det2 = PersonDetector(backend="auto", model_dir=tmp_path, min_score=0.5)
    people = det2.detect(_FakeFrame(480, 640))
    assert len(people) == 1
    assert people[0].label == "person"
    # Frame resized to 320x240: y=60, h=140 -> aim y = 60 + 0.25*140 = 95 -> 95/240
    assert people[0].cy == pytest.approx(95.0 / 240.0)


def test_haar_face_uses_equalize_hist_and_smaller_min_size(monkeypatch, tmp_path: Path):
    (tmp_path / "haarcascade_frontalface_default.xml").write_text("<xml/>")
    cv2, calls = _make_fake_cv2(haar_faces=[(200, 100, 18, 18)])
    monkeypatch.setitem(sys.modules, "cv2", cv2)

    det = PersonDetector(backend="auto", model_dir=tmp_path, min_score=0.5)
    assert det.backend == "face"
    faces = det.detect(_FakeFrame(480, 640))
    assert len(faces) == 1
    assert calls["equalized"] is True
    assert calls["haar_kwargs"]["minSize"] == (16, 16)
    assert calls["haar_kwargs"]["scaleFactor"] <= 1.1


def test_yolox_decode_people_nms_and_coordinates():
    np = pytest.importorskip("numpy")
    from ugv_turret.detector import yolox_decode_people, yolox_grids

    size = 320
    grids, strides = yolox_grids(size)
    raw = np.zeros((1, grids.shape[0], 85), dtype=np.float32)
    # Place two overlapping person detections at stride-8 cell (10, 10) -> pixel (84, 84), w=64, h=128
    idx = 10 * (size // 8) + 10
    raw[0, idx, 0:2] = 0.5
    raw[0, idx, 2:4] = [np.log(64.0 / 8.0), np.log(128.0 / 8.0)]
    raw[0, idx, 4] = 0.95
    raw[0, idx, 5] = 0.90  # COCO class 0 = person
    # Duplicate slightly weaker box right next to it (should be suppressed by NMS)
    raw[0, idx + 1, 0:2] = -0.4
    raw[0, idx + 1, 2:4] = [np.log(64.0 / 8.0), np.log(128.0 / 8.0)]
    raw[0, idx + 1, 4] = 0.80
    raw[0, idx + 1, 5] = 0.80

    people = yolox_decode_people(raw, size=size, scale=0.5, frame_w=640, frame_h=480, min_score=0.4)
    assert len(people) == 1
    cx, cy, bw, bh, score = people[0]
    assert cx == pytest.approx((84.0 / 0.5) / 640.0, abs=0.02)
    assert bw == pytest.approx((64.0 / 0.5) / 640.0, abs=0.02)
    assert score == pytest.approx(0.95 * 0.90, abs=0.01)

