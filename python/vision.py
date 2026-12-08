"""视觉部分：摄像头、MediaPipe Tasks 推理线程、画面绘制。

推理线程的设计沿用第 3 篇的测试工程：每个模型一个线程，输入队列只保留最新一帧，
主线程提交画面后不等推理，直接取"最新结果"。
"""

from __future__ import annotations

import contextlib
import queue
import shutil
import threading
import time
import traceback
import urllib.request
from pathlib import Path
from typing import Callable, Optional

import cv2
import mediapipe as mp
from mediapipe.tasks.python.vision.face_landmarker import FaceLandmarksConnections
from mediapipe.tasks.python.vision.pose_landmarker import PoseLandmarksConnections

MODELS_DIR = Path(__file__).resolve().parent / "models"
WHITE, GREEN, CYAN = (255, 255, 255), (0, 255, 0), (255, 255, 0)

FACE_MODEL_URL = ("https://storage.googleapis.com/mediapipe-models/"
                  "face_landmarker/face_landmarker/float16/1/face_landmarker.task")
POSE_MODEL_URL = ("https://storage.googleapis.com/mediapipe-models/"
                  "pose_landmarker/pose_landmarker_lite/float16/1/pose_landmarker_lite.task")


def ensure_model(url: str, filename: str) -> Path:
    """models/ 里已有就直接用；缺失才下载。"""
    dest = MODELS_DIR / filename
    if dest.exists() and dest.stat().st_size > 1024:
        return dest
    dest.parent.mkdir(parents=True, exist_ok=True)
    tmp = dest.with_suffix(dest.suffix + ".part")
    print(f"[model] downloading {filename} ...", flush=True)
    with urllib.request.urlopen(url, timeout=30) as resp, open(tmp, "wb") as f:
        shutil.copyfileobj(resp, f)
    tmp.replace(dest)
    print(f"[model] saved {dest} ({dest.stat().st_size} bytes)", flush=True)
    return dest


class ModelWorker:
    """一个模型一个线程：submit 非阻塞，只保留最新帧。"""

    def __init__(self, name: str, detect: Callable, close: Callable, max_fps: float = 0.0):
        self.name = name
        self._detect = detect
        self._close = close
        self._min_interval = 1.0 / max_fps if max_fps and max_fps > 0 else 0.0
        self._in: queue.Queue = queue.Queue(maxsize=1)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._last_ts = -1
        self.error: Optional[str] = None
        self.result = None
        self.count = 0  # 已完成的推理次数
        self.total_ms = 0.0
        self.last_ms = 0.0
        self._thread = threading.Thread(target=self._run, daemon=True, name=f"mp-{name}")
        self._thread.start()

    def _run(self) -> None:
        next_t = 0.0
        while not self._stop.is_set():
            try:
                rgb, ts_ms = self._in.get(timeout=0.2)
            except queue.Empty:
                continue
            if self._min_interval:  # 限速：等到下一个允许推理的时刻，再取最新一帧
                wait = next_t - time.perf_counter()
                if wait > 0:
                    time.sleep(wait)
                    with contextlib.suppress(queue.Empty):
                        rgb, ts_ms = self._in.get_nowait()
            if ts_ms <= self._last_ts:  # VIDEO 模式要求时间戳严格递增
                ts_ms = self._last_ts + 1
            self._last_ts = ts_ms
            t0 = time.perf_counter()
            try:
                res = self._detect(rgb, ts_ms)
            except Exception as exc:  # noqa: BLE001
                traceback.print_exc()
                self.error = f"{self.name} 推理失败：{exc}"
                return
            ms = (time.perf_counter() - t0) * 1000
            next_t = t0 + self._min_interval
            with self._lock:
                self.result = res
                self.count += 1
                self.total_ms += ms
                self.last_ms = ms

    def submit(self, rgb, ts_ms: int) -> None:
        with contextlib.suppress(queue.Empty):
            self._in.get_nowait()  # 丢掉还没处理的旧帧
        with contextlib.suppress(queue.Full):
            self._in.put_nowait((rgb, ts_ms))

    def snapshot(self):
        """(最新结果, 已完成次数, 累计耗时 ms, 最近一次耗时 ms)"""
        with self._lock:
            return self.result, self.count, self.total_ms, self.last_ms

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=3)
        with contextlib.suppress(Exception):
            self._close()


def _mp_image(rgb):
    return mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)


def make_face_worker(max_fps: float = 0.0) -> ModelWorker:
    path = ensure_model(FACE_MODEL_URL, "face_landmarker.task")
    vision = mp.tasks.vision
    lm = vision.FaceLandmarker.create_from_options(vision.FaceLandmarkerOptions(
        base_options=mp.tasks.BaseOptions(model_asset_path=str(path)),
        running_mode=vision.RunningMode.VIDEO,
        num_faces=1, min_face_detection_confidence=0.5, min_tracking_confidence=0.5,
        output_face_blendshapes=True,                  # 52 个表情系数：情绪识别用
        output_facial_transformation_matrixes=True))   # 头部姿态矩阵：低头角度、头离摄像头的距离
    return ModelWorker("face", lambda rgb, ts: lm.detect_for_video(_mp_image(rgb), ts), lm.close, max_fps)


def make_pose_worker(max_fps: float = 0.0) -> ModelWorker:
    path = ensure_model(POSE_MODEL_URL, "pose_landmarker_lite.task")
    vision = mp.tasks.vision
    lm = vision.PoseLandmarker.create_from_options(vision.PoseLandmarkerOptions(
        base_options=mp.tasks.BaseOptions(model_asset_path=str(path)),
        running_mode=vision.RunningMode.VIDEO,
        num_poses=1, min_pose_detection_confidence=0.5, min_tracking_confidence=0.5))
    return ModelWorker("pose", lambda rgb, ts: lm.detect_for_video(_mp_image(rgb), ts), lm.close, max_fps)


def open_camera(camera: int, width: int, height: int):
    """cv2.VideoCapture(index) + 分辨率 + MJPG + FPS。"""
    cap = cv2.VideoCapture(camera)
    if not cap.isOpened():
        cap.release()
        raise RuntimeError(f"无法打开摄像头 {camera}（/dev/video{camera}）：请确认没有被其它应用占用"
                           f"（例如 03 的 App 还在运行）；序号不对会自动重扫（find_camera_index）")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FPS, 20)
    return cap


def find_camera_index(prefer: int | None = None, width: int = 640, height: int = 480) -> int:
    """找可打开的 USB 摄像头序号：先试 prefer，再扫 /dev/video*（跳过 venus 解码器/编码器）。
    返回第一个能读到帧的序号；全部失败抛 RuntimeError（未连接 / 未供电 / 被占用）。"""
    import os
    cands: list[int] = []
    if prefer is not None:
        cands.append(int(prefer))
    for i in range(10):
        if i in cands or not os.path.exists(f"/dev/video{i}"):
            continue
        try:
            with open(f"/sys/class/video4linux/video{i}/name", encoding="ascii") as f:
                if "venus" in f.read().lower():
                    continue
        except OSError:
            pass
        cands.append(i)
    for i in cands:
        cap = cv2.VideoCapture(i)
        if cap.isOpened():
            ok, _ = cap.read()
            cap.release()
            if ok:
                return i
        else:
            cap.release()
    names = "、".join(f"/dev/video{i}" for i in cands)
    raise RuntimeError(f"找不到可打开的 USB 摄像头（试过 {names}）：请检查摄像头是否插好/供电/被其它应用占用")


# ---------------------------------------------------------------- 绘制
def _draw_points(frame, landmarks, connections, pt_color, line_color) -> None:
    h, w = frame.shape[:2]
    pts = [(int(lm.x * w), int(lm.y * h)) for lm in landmarks]
    for c in connections:
        if c.start < len(pts) and c.end < len(pts):
            cv2.line(frame, pts[c.start], pts[c.end], line_color, 1)
    for p in pts:
        cv2.circle(frame, p, 1, pt_color, -1)


def draw_face(frame, landmarks, contour_color=WHITE) -> None:
    """人脸轮廓用情绪对应的颜色，虹膜用绿色。"""
    _draw_points(frame, landmarks, FaceLandmarksConnections.FACE_LANDMARKS_CONTOURS,
                 contour_color, contour_color)
    _draw_points(frame, landmarks, FaceLandmarksConnections.FACE_LANDMARKS_LEFT_IRIS
                 + FaceLandmarksConnections.FACE_LANDMARKS_RIGHT_IRIS, GREEN, GREEN)


def draw_pose(frame, landmarks) -> None:
    _draw_points(frame, landmarks, PoseLandmarksConnections.POSE_LANDMARKS, CYAN, CYAN)
