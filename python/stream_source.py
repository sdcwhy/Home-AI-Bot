"""接收网络推流（HTTP MJPEG）作为视频源，调试用：手头没有 USB 摄像头时，把笔记本摄像头推给开发板。

这个文件是独立组件，后期可以直接移除：
    1. 删除本文件和 tools/stream_sender.py
    2. 删除 main.py 里的 STREAM_URL 配置和 start_engine() 中 "if STREAM_URL" 那一段
引擎本身只认一个"能 read() / get() / release() 的对象"，不依赖这里的任何内容。

和直接用 cv2.VideoCapture(url) 的区别：后台线程不停地读流，只保留最新一帧。
推理比推流慢时，不会因为读不过来而让画面越来越滞后。
"""

from __future__ import annotations

import threading
import time
from typing import Optional

import cv2


class StreamCapture:
    """行为类似 cv2.VideoCapture 的最小子集：read() / get() / release()。

    read() 会等到有"新一帧"才返回，不会把同一帧重复交给引擎；
    超过 stale_timeout 秒没有新帧（推流停了、网络断了）就返回 (False, None)。
    """

    def __init__(self, url: str, first_frame_timeout: float = 10.0, stale_timeout: float = 5.0):
        self.url = url
        self.stale_timeout = stale_timeout
        self._cond = threading.Condition()
        self._frame = None
        self._seq = 0
        self._read_seq = 0
        self._size = (0, 0)
        self._error: Optional[str] = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True, name="stream-source")
        self._thread.start()

        # 打开 URL 可能阻塞较久，所以放在线程里；这里只等第一帧，等不到就报错让引擎稍后重试
        deadline = time.time() + first_frame_timeout
        with self._cond:
            while self._frame is None and self._error is None and time.time() < deadline:
                self._cond.wait(timeout=0.1)
            ok = self._frame is not None
            error = self._error
        if not ok:
            self.release()
            raise RuntimeError(
                error or f"{first_frame_timeout:.0f} 秒内没有收到推流画面：{url}。"
                         "请确认笔记本上的 tools/stream_sender.py 已在运行，板子和笔记本在同一网络，"
                         "防火墙允许该端口")

    # ------------------------------------------------------------ 读流线程
    def _run(self) -> None:
        cap = None
        try:
            cap = cv2.VideoCapture(self.url, cv2.CAP_FFMPEG)
            if not cap.isOpened():
                self._fail(f"无法打开推流 {self.url}（OpenCV 需要带 FFmpeg；也可能是地址或网络不通）")
                return
            while not self._stop.is_set():
                ok, frame = cap.read()
                if not ok or frame is None:
                    self._fail("推流中断")
                    return
                with self._cond:
                    self._frame = frame
                    self._size = (frame.shape[1], frame.shape[0])
                    self._seq += 1
                    self._cond.notify_all()
        except Exception as exc:  # noqa: BLE001
            self._fail(f"读取推流出错：{exc}")
        finally:
            if cap is not None:
                cap.release()

    def _fail(self, message: str) -> None:
        with self._cond:
            if self._error is None:
                self._error = message
            self._cond.notify_all()

    # ------------------------------------------------------------ 和 cv2.VideoCapture 对齐的接口
    def isOpened(self) -> bool:
        return self._error is None and not self._stop.is_set()

    def read(self):
        deadline = time.time() + self.stale_timeout
        with self._cond:
            while self._seq == self._read_seq:
                remaining = deadline - time.time()
                if self._error is not None or self._stop.is_set() or remaining <= 0:
                    return False, None
                self._cond.wait(timeout=min(remaining, 0.2))
            self._read_seq = self._seq
            return True, self._frame

    def get(self, prop: int) -> float:
        if prop == cv2.CAP_PROP_FRAME_WIDTH:
            return float(self._size[0])
        if prop == cv2.CAP_PROP_FRAME_HEIGHT:
            return float(self._size[1])
        return 0.0

    def release(self) -> None:
        self._stop.set()
        with self._cond:
            self._cond.notify_all()
        # 读流线程可能卡在阻塞的 read() 里，它是守护线程，不等它


def open_stream(url: str) -> StreamCapture:
    """引擎的"视频源工厂"：返回一个已经收到第一帧的 StreamCapture，失败抛 RuntimeError。"""
    return StreamCapture(url)
