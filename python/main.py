"""Home AI Bot（基于边缘 AI 的家庭助理智能机器人，App Lab）。

摄像头、AI 推理、健康逻辑、网页都在这一个 App Lab 应用里：
- WebUI（官方 brick）托管 assets/ 页面，页面和 Python 用 Socket.IO 通信
- 画面走 MJPEG：GET /video_feed（用 WebUI.expose_api 注册）
- 应用启动后自动开始监测（久坐、喝水等提醒需要在没人开网页时也持续计时）

模块：
- engine.py   运行引擎：摄像头 → 推理线程 → 情绪 / 姿态 / 健康逻辑 → 画面与事件
- stream_source.py  （可选，调试用）接收网络推流作为视频源，由 STREAM_URL 开启，可整体移除
- vision.py   摄像头、MediaPipe Tasks 推理线程、绘制
- emotion.py  表情系数（blendshapes）+ 规则打分的情绪识别
- posture.py  坐姿指标（低头 / 歪肩 / 前倾 / 后仰）、起身 / 舒展上肢识别、喝水手势
- health.py   久坐、喝水、情绪异常、姿态提醒
- config.py   业务阈值
"""

import os
import sys
import threading
import time
import traceback

os.environ.setdefault("GLOG_minloglevel", "2")  # 压掉 mediapipe C++ 日志

print("[app] main.py starting", flush=True)
print(f"[app] python={sys.version.split()[0]}", flush=True)

from arduino.app_bricks.web_ui import WebUI  # noqa: E402
from arduino.app_utils import App  # noqa: E402
from fastapi.responses import JSONResponse, StreamingResponse  # noqa: E402

# ============ 配置（App Lab 不能传启动参数，要调整就改这里）============
CAMERA_INDEX = 2           # UNO Q 上 /dev/video2 是 Camera；/dev/video0、/dev/video1 是 Venus 解码器 / 编码器
FRAME_WIDTH = 640          # 摄像头采集分辨率（MJPG 640x480 已验证）
FRAME_HEIGHT = 480
FACE_MAX_FPS = 0           # 人脸推理上限（次/秒），0 = 不限
POSE_MAX_FPS = 0           # 姿态推理上限（次/秒），0 = 不限
JPEG_QUALITY = 60          # 网页预览画面的 JPEG 质量
# 网页端「网络摄像头」地址默认值 = PC 上 tools/stream_sender.py 的推流地址（PC = 192.168.1.2:8554）
DEFAULT_STREAM_URL = "http://192.168.1.2:8554/stream.mjpg"
# 非空时不用本机 USB 摄像头，改为接收网络推流（stream_sender.py），上面的 CAMERA_INDEX / FRAME_* 不再生效。
# 默认 = USB 摄像头 (2026-12-08 用户定: 机器人脱机, 不插 PC)；网页 UI「摄像头源」可随时切到 PC 推流
# （默认地址 = DEFAULT_STREAM_URL）。留空 "" = 使用 USB 摄像头。
STREAM_URL = ""
# ======================================================================


def _camera_cfg() -> dict:
    return {"source": "stream" if STREAM_URL else "usb",
            "index": CAMERA_INDEX,
            "url": STREAM_URL or DEFAULT_STREAM_URL}

ui = WebUI()
print("[app] WebUI ready — open http://<board-ip>:7000", flush=True)

_engine = None
_status = {"text": "正在加载 MediaPipe / OpenCV（首次可能较慢）…", "error": None, "running": False}


def emit(event: str, data: dict) -> None:
    ui.send_message(event, data)
    if event == "health_update":
        # 健康提醒同步上 MQTT (homeai/sensor/health_alert) -> PC 桥接 TTS 朗读
        try:
            _robot.pub_health_alert(data)
        except Exception:
            pass


# ---------------- 机器人链路（电机大脑串口 + HAOS/MQTT）----------------
from robot import RobotLink  # noqa: E402

_robot = RobotLink(emit)
threading.Thread(target=_robot.run, daemon=True, name="robot").start()

# G474 看门狗: R 自动上报默认关且是【切换】开关 → 状态行长时间不到就连发两发 JR,
# 必落"开" (关→开 / 开→关→检测仍无→再开)。G474 重启/断电恢复后自愈。
def g474_watchdog() -> None:
    time.sleep(15)   # 等链路 + MediaPipe 就绪
    while True:
        try:
            if _robot.linked() and not _robot.g474_alive():
                _robot.send("JR")
                time.sleep(4)
                if not _robot.g474_alive():
                    _robot.send("JR")
        except Exception:
            pass
        time.sleep(30)
threading.Thread(target=g474_watchdog, daemon=True, name="g474-watchdog").start()


def start_engine() -> None:
    """后台线程里导入 mediapipe / OpenCV 并启动引擎，这样 WebUI 能先起来，导入失败也只影响监测。"""
    global _engine, _status
    try:
        from engine import Engine
        source = {}
        if STREAM_URL:   # 推流调试：视频源换成网络流（stream_source.py，可整体移除）
            from stream_source import open_stream
            source = {"open_source": lambda: open_stream(STREAM_URL), "source_label": "推流"}
            print(f"[app] 使用推流作为视频源：{STREAM_URL}", flush=True)
        engine = Engine(camera=CAMERA_INDEX, width=FRAME_WIDTH, height=FRAME_HEIGHT,
                        face_max_fps=FACE_MAX_FPS, pose_max_fps=POSE_MAX_FPS,
                        jpeg_quality=JPEG_QUALITY, emit=emit, robot=_robot, **source)
        engine.start()
        _engine = engine
    except Exception as exc:  # noqa: BLE001
        traceback.print_exc()
        _status = {"text": f"加载失败：{type(exc).__name__}: {exc}", "error": str(exc), "running": False}
        emit("engine_status", _status)


# ---------------- Socket.IO（网页按钮）----------------
def on_get_state(sid, data=None):
    """网页连上或刷新后，补发一份当前状态。"""
    if _engine is None:
        ui.send_message("engine_status", _status, sid)
        return
    snap = _engine.snapshot()
    ui.send_message("engine_status", snap["status"], sid)
    if snap["emotion"] is not None:
        ui.send_message("emotion_update", snap["emotion"], sid)
    ui.send_message("health_update", snap["health"], sid)
    ui.send_message("robot_state", _robot.snapshot(), sid)
    ui.send_message("camera_config", _camera_cfg(), sid)
    ui.send_message("config_values", _config_values(), sid)


def on_camera_config(sid, data=None):
    """网页端切换摄像头源（USB 本机 / 网络推流），然后热重启引擎。"""
    global CAMERA_INDEX, STREAM_URL
    data = data or {}
    try:
        if data.get("source") == "stream":
            STREAM_URL = (data.get("url") or "").strip()
        else:
            STREAM_URL = ""
            CAMERA_INDEX = int(data.get("index", CAMERA_INDEX))
    except (TypeError, ValueError):
        return
    print(f"[app] 摄像头源切换：推流={STREAM_URL or '关'} USB序号={CAMERA_INDEX}", flush=True)

    def worker():
        try:
            if _engine is not None:
                _engine.stop()
            time.sleep(0.5)
            start_engine()
            emit("engine_status", _status)
            ui.send_message("camera_config", _camera_cfg(), sid)
        except Exception:  # noqa: BLE001
            traceback.print_exc()
    threading.Thread(target=worker, daemon=True, name="camera-swap").start()


def _config_values() -> dict:
    """当前提醒阈值（分钟），给网页显示。"""
    from config import Config
    return {"sedentary_min": round(Config.SEDENTARY_THRESHOLD / 60),
            "drink_min": round(Config.DRINK_INTERVAL / 60),
            "away_min": max(1, round(Config.AWAY_RESET_TIME / 60))}


def on_config_update(sid, data=None):
    """网页调提醒阈值（分钟）：久坐 / 喝水间隔 / 离开重置，即时生效。

    久坐阈值、离开重置在 health.py 里每次 tick 直接读 Config，改类属性立即生效；
    喝水间隔在 HealthState 实例里有一份拷贝（drink_interval），需要同步。
    """
    data = data or {}
    from config import Config
    applied = []

    def apply(key, attr, lo, hi):
        if key not in data:
            return
        v = max(lo, min(hi, int(float(data[key]))))
        setattr(Config, attr, v * 60)
        applied.append(f"{key}={v}min")

    apply("sedentary_min", "SEDENTARY_THRESHOLD", 5, 240)
    apply("drink_min", "DRINK_INTERVAL", 5, 240)
    apply("away_min", "AWAY_RESET_TIME", 1, 120)
    if _engine is not None:
        _engine.health.state.drink_interval = Config.DRINK_INTERVAL
    vals = _config_values()
    print(f"[config] 提醒阈值 {' '.join(applied) or '(无变更)'} -> {vals}", flush=True)
    ui.send_message("config_values", vals)   # 广播：所有网页同步显示


def run_action(sid, action) -> None:
    """在后台线程里执行网页操作，完成后把结果发回给这个网页。"""
    def worker():
        try:
            result = action()
        except Exception as exc:  # noqa: BLE001
            traceback.print_exc()
            result = {"ok": False, "message": f"操作失败：{exc}"}
        ui.send_message("action_result", result, sid)
    threading.Thread(target=worker, daemon=True).start()


def with_engine(fn):
    """引擎还没起来时给网页一个明确的提示。"""
    def action():
        if _engine is None:
            return {"ok": False, "message": "服务尚未启动"}
        return fn(_engine)
    return action


ui.on_message("get_state", on_get_state)
ui.on_message("drink_confirmed", lambda sid, data=None: run_action(sid, with_engine(lambda e: e.confirm_drink())))
ui.on_message("recalibrate", lambda sid, data=None: run_action(sid, with_engine(lambda e: e.recalibrate())))
ui.on_message("robot_cmd", lambda sid, data=None: run_action(sid, lambda: _robot.handle_ui_cmd(data)))
ui.on_message("camera_config", on_camera_config)
ui.on_message("config_update", on_config_update)
ui.on_message("face_track", lambda sid, data=None: _robot.set_face_track(
    bool((data or {}).get("on", True))))
ui.on_message("track_dir1", lambda sid, data=None: _robot.set_track_dir1(
    (data or {}).get("dir", -(_robot.state.get("track_dir1") or -1))))
ui.on_message("track_dir2", lambda sid, data=None: _robot.set_track_dir2(
    (data or {}).get("dir", -(_robot.state.get("track_dir2") or 1))))
ui.on_message("track_center2", lambda sid, data=None: _robot.set_track_center2(
    (data or {}).get("value", 45)))


# ---------------- MJPEG 画面 ----------------
async def video_feed():
    if _engine is None:
        return JSONResponse({"error": "尚未启动"}, status_code=503)
    return StreamingResponse(_engine.mjpeg(), media_type="multipart/x-mixed-replace;boundary=frame")


ui.expose_api("GET", "/video_feed", video_feed)

threading.Thread(target=start_engine, daemon=True, name="start-engine").start()

print("[app] calling App.run()…", flush=True)
App.run()
