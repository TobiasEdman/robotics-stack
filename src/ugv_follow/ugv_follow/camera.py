"""Camera capture helper (V4L2 + MJPG + background drain thread), shared pattern with ugv_turret."""
from __future__ import annotations

import threading
import time
from typing import Callable, Optional


class Camera:
    def __init__(self, device: str, width: int, height: int, log: Callable[[str], None] = print) -> None:
        import glob
        from pathlib import Path
        import cv2

        self._cv2 = cv2
        self.device = device
        self._lock = threading.Lock()
        self._frame = None
        self._stamp = 0.0
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

        def _is_turret_usb_cam(dev_path: str) -> bool:
            name_file = Path("/sys/class/video4linux") / Path(dev_path).name / "name"
            try:
                label = name_file.read_text(errors="ignore").lower()
                return "xitech" in label or "usb camera" in label
            except OSError:
                return True

        others = [p for p in sorted(glob.glob("/dev/video*")) if p != device]
        turret_others = [p for p in others if _is_turret_usb_cam(p)]
        candidates = [device] + turret_others
        self._cap = None
        self.opened = False
        for cand in candidates:
            cap = cv2.VideoCapture(cand, cv2.CAP_V4L2) if hasattr(cv2, "CAP_V4L2") else cv2.VideoCapture(cand)
            if cap.isOpened():
                if hasattr(cv2, "VideoWriter_fourcc"):
                    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(width))
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(height))
                if hasattr(cv2, "CAP_PROP_BUFFERSIZE"):
                    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                ok, first = cap.read()
                if ok and first is not None:
                    self._cap = cap
                    self.device = cand
                    self.opened = True
                    self._frame = first
                    self._stamp = time.monotonic()
                    break
                cap.release()
        if self._cap is None:
            self._cap = cv2.VideoCapture(device)
        if self.opened:
            log(
                f"opened camera {self.device} at {int(self._cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x"
                f"{int(self._cap.get(cv2.CAP_PROP_FRAME_HEIGHT))} (V4L2)"
            )
            self._thread = threading.Thread(target=self._loop, name="follow-cam", daemon=True)
            self._thread.start()
        else:
            log(f"could not open camera {device} (tried {candidates})")

    def _loop(self) -> None:
        while not self._stop.is_set() and self._cap.isOpened():
            ok, frame = self._cap.read()
            if ok and frame is not None:
                with self._lock:
                    self._frame = frame
                    self._stamp = time.monotonic()
            else:
                time.sleep(0.05)

    def latest(self):
        """Return ``(frame, monotonic_stamp)``; ``(None, 0.0)`` before the first frame."""
        with self._lock:
            return self._frame, self._stamp

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self._cap.isOpened():
            self._cap.release()
