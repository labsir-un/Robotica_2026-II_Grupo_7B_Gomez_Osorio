"""Puente de cámara Windows -> WSL2 sin firewall mediante subproceso interop + stream JPEG."""

from __future__ import annotations

import glob
import os
import struct
import subprocess
import threading
import time
from typing import Optional, Tuple

import cv2
import numpy as np


_MAGIC = b'FJPG'

_WIN_CAPTURE_INLINE_SCRIPT = r"""
import os
os.environ['OPENCV_LOG_LEVEL'] = 'SILENT'
import struct
import sys
import time
import cv2

dev_idx = int(sys.argv[1])
req_w = int(sys.argv[2])
req_h = int(sys.argv[3])
target_fps = max(1.0, float(sys.argv[4]))
jpeg_q = max(40, min(95, int(sys.argv[5])))

if os.name == 'nt':
    import msvcrt
    msvcrt.setmode(sys.stdout.fileno(), os.O_BINARY)

cap = None
first_frame = None
for backend in (cv2.CAP_DSHOW, cv2.CAP_MSMF, cv2.CAP_ANY):
    try:
        c = cv2.VideoCapture(dev_idx, backend)
        if c is not None and c.isOpened():
            c.set(cv2.CAP_PROP_FRAME_WIDTH, req_w)
            c.set(cv2.CAP_PROP_FRAME_HEIGHT, req_h)
            c.set(cv2.CAP_PROP_FPS, target_fps)
            c.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            ok, test_frame = c.read()
            if ok and test_frame is not None and test_frame.size > 0:
                cap = c
                first_frame = test_frame
                break
        if c is not None:
            c.release()
    except Exception:
        pass

if cap is None:
    sys.stderr.write(f'ERROR: No se pudo abrir la camara Windows indice {dev_idx}\n')
    sys.stderr.flush()
    sys.exit(2)

out = sys.stdout.buffer
period = 1.0 / target_fps
encode_params = [int(cv2.IMWRITE_JPEG_QUALITY), jpeg_q]

def _emit(frame):
    if frame.shape[1] != req_w or frame.shape[0] != req_h:
        frame = cv2.resize(frame, (req_w, req_h), interpolation=cv2.INTER_AREA)
    ok_enc, buf = cv2.imencode('.jpg', frame, encode_params)
    if not ok_enc:
        return
    payload = buf.tobytes()
    out.write(b'FJPG' + struct.pack('>I', len(payload)))
    out.write(payload)
    out.flush()

try:
    if first_frame is not None:
        _emit(first_frame)
    while True:
        t0 = time.monotonic()
        ok, frame = cap.read()
        if not ok or frame is None:
            time.sleep(0.02)
            continue
        _emit(frame)
        dt = time.monotonic() - t0
        if dt < period:
            time.sleep(period - dt)
except (BrokenPipeError, KeyboardInterrupt):
    pass
finally:
    cap.release()
"""


def find_windows_python_with_cv2(preferred_path: str = '') -> Optional[str]:
    """Localiza un ejecutable python.exe de Windows accesible desde WSL2 que tenga OpenCV."""
    candidates = []
    if preferred_path:
        candidates.append(preferred_path)

    patterns = [
        '/mnt/c/Users/*/AppData/Local/Python/pythoncore-*/python.exe',
        '/mnt/c/Users/*/AppData/Local/Programs/Python/Python*/python.exe',
        '/mnt/c/Python*/python.exe',
        '/mnt/c/RoboDK/Python-Embedded/python.exe',
    ]
    for pat in patterns:
        for path in sorted(glob.glob(pat), reverse=True):
            if path not in candidates:
                candidates.append(path)

    for cand in candidates:
        if not os.path.isfile(cand):
            continue
        try:
            proc = subprocess.run(
                [cand, '-c', 'import cv2; print(cv2.__version__)'],
                capture_output=True,
                text=True,
                timeout=6,
                check=False,
            )
            if proc.returncode == 0 and proc.stdout.strip():
                return cand
        except Exception:
            continue
    return None


class WindowsCameraBridge:
    """Captura frames en tiempo real desde una webcam de Windows hacia WSL2 vía pipe binario."""

    def __init__(
        self,
        device_index: int = 0,
        width: int = 640,
        height: int = 480,
        fps: float = 20.0,
        jpeg_quality: int = 85,
        windows_python_path: str = '',
    ) -> None:
        self.device_index = int(device_index)
        self.width = int(width)
        self.height = int(height)
        self.fps = max(1.0, float(fps))
        self.jpeg_quality = int(jpeg_quality)
        self.windows_python_path = windows_python_path

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._proc: Optional[subprocess.Popen] = None
        self._thread: Optional[threading.Thread] = None
        self._latest_frame: Optional[np.ndarray] = None
        self._latest_ts: float = 0.0
        self._fps_measured: float = 0.0
        self._last_error: str = ''
        self._resolved_python: Optional[str] = None

    @property
    def is_running(self) -> bool:
        return self._proc is not None and self._proc.poll() is None and not self._stop_event.is_set()

    @property
    def last_error(self) -> str:
        return self._last_error

    @property
    def measured_fps(self) -> float:
        with self._lock:
            return self._fps_measured

    def start(self, wait_first_frame_sec: float = 12.0) -> bool:
        self.stop()
        self._stop_event.clear()
        self._last_error = ''

        win_py = find_windows_python_with_cv2(self.windows_python_path)
        if not win_py:
            self._last_error = 'No se encontró python.exe de Windows con OpenCV (cv2) desde WSL2.'
            return False
        self._resolved_python = win_py

        cmd = [
            win_py,
            '-u',
            '-c',
            _WIN_CAPTURE_INLINE_SCRIPT,
            str(self.device_index),
            str(self.width),
            str(self.height),
            str(self.fps),
            str(self.jpeg_quality),
        ]
        try:
            self._proc = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                bufsize=0,
            )
        except Exception as exc:
            self._last_error = f'Error iniciando puente de cámara Windows: {exc}'
            self._proc = None
            return False

        self._thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._thread.start()

        deadline = time.monotonic() + max(0.5, wait_first_frame_sec)
        while time.monotonic() < deadline:
            with self._lock:
                if self._latest_frame is not None:
                    return True
            if self._proc.poll() is not None:
                break
            time.sleep(0.05)

        if self._proc is not None and self._proc.poll() is not None:
            err_txt = ''
            if self._proc.stderr is not None:
                try:
                    err_txt = self._proc.stderr.read().decode('utf-8', errors='replace').strip()
                except Exception:
                    pass
            self._last_error = err_txt or f'Proceso cámara Windows finalizó con código {self._proc.returncode}'
            self.stop()
            return False

        self._last_error = 'Tiempo de espera agotado esperando primer frame de la cámara Windows.'
        self.stop()
        return False

    def _read_exact(self, stream, nbytes: int) -> Optional[bytes]:
        chunks = []
        remaining = nbytes
        while remaining > 0 and not self._stop_event.is_set():
            chunk = stream.read(remaining)
            if not chunk:
                return None
            chunks.append(chunk)
            remaining -= len(chunk)
        if remaining != 0:
            return None
        return b''.join(chunks)

    def _reader_loop(self) -> None:
        proc = self._proc
        if proc is None or proc.stdout is None:
            return
        stdout = proc.stdout
        frame_times = []

        ring = bytearray()
        while not self._stop_event.is_set():
            # Sincronizar con la marca mágica b'FJPG' (inmune a avisos previos en stdout)
            while not self._stop_event.is_set():
                b1 = stdout.read(1)
                if not b1:
                    return
                ring.extend(b1)
                if len(ring) > 4:
                    del ring[:-4]
                if bytes(ring) == _MAGIC:
                    ring.clear()
                    break

            header = self._read_exact(stdout, 4)
            if header is None:
                break
            size = struct.unpack('>I', header)[0]
            if size <= 0 or size > 15_000_000:
                continue
            payload = self._read_exact(stdout, size)
            if payload is None:
                break

            arr = np.frombuffer(payload, dtype=np.uint8)
            frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            if frame is None:
                continue

            now = time.monotonic()
            frame_times.append(now)
            frame_times = [t for t in frame_times if now - t <= 2.0]
            fps = (len(frame_times) - 1) / max(0.001, frame_times[-1] - frame_times[0]) if len(frame_times) >= 2 else 0.0

            with self._lock:
                self._latest_frame = frame
                self._latest_ts = now
                self._fps_measured = round(fps, 1)

    def read(self, max_age_sec: float = 2.0) -> Tuple[bool, Optional[np.ndarray]]:
        with self._lock:
            if self._latest_frame is None:
                return False, None
            if (time.monotonic() - self._latest_ts) > max_age_sec:
                return False, None
            return True, self._latest_frame.copy()

    def stop(self) -> None:
        self._stop_event.set()
        proc = self._proc
        self._proc = None
        if proc is not None:
            try:
                proc.terminate()
                proc.wait(timeout=1.5)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass
            for pipe in (proc.stdout, proc.stderr):
                if pipe is not None:
                    try:
                        pipe.close()
                    except Exception:
                        pass
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._thread = None
        with self._lock:
            self._latest_frame = None
            self._latest_ts = 0.0
            self._fps_measured = 0.0
