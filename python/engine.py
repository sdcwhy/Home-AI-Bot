"""运行引擎：摄像头 → 人脸 / 姿态推理线程 → 情绪、姿态、健康逻辑 → 画面 + 事件推送。

主循环只做三件事：读摄像头、把画面交给推理线程、取"最新结果"画图。
情绪和姿态的分析只在对应模型出了新结果时才做，健康状态每帧用真实时间更新。
"""

from __future__ import annotations

import asyncio
import threading
import time
import traceback
from typing import Callable, Optional

import cv2

from config import EMOTION_COLORS, EMOTION_NAMES, EMOTION_NEUTRAL
from emotion import EmotionDetector, blendshape_dict
from health import HealthManager
from posture import PostureAnalyzer
from vision import draw_face, draw_pose, find_camera_index, make_face_worker, make_pose_worker, open_camera

EMIT_INTERVAL = 0.4  # 推送状态给网页的最小间隔（秒）

# 人脸追踪（UI 开关，robot.state["face_track"]）：CH1 左右 + CH2 上下 双轴（保守参数, 2026-12-08）：
TRACK_MIN_INTERVAL = 0.4       # 追踪指令最小间隔（秒）
TRACK_DEADBAND = 0.06          # 人脸中心偏差死区（归一化 0~1，±0.06 内视为居中 → 回中心角）
TRACK_GAIN = 40.0              # CH1 左右：人脸偏移 → 角度增益（°，90=中心，画面边缘 ±20°）
TRACK_GAIN_V = 40.0            # CH2 上下：人脸偏移 → 偏角增益（°，画面边缘 ±20°）
TRACK_SPEED = 30               # 云台速度 %（最低档，安全）
TRACK_LO, TRACK_HI = 45, 135   # CH1 角度限幅（中心 ±45°，不碰 0/180）
TRACK_MAX_STEP = 12            # 相邻指令最大角度变化（°，防大幅跳变，舵机 30% 速追得上）
TRACK_SMOOTH = 0.4             # 人脸位置 EMA 平滑系数（抑制 landmark 抖动）
# CH2 角度几何（2026-12-08 三轮实机标定）：0°=上仰位（home），角度增大=向下转；
# 正前方角度由 robot.state["track_center2"] 校准（UI「A2 中心」, 默认 45）


class Engine:
    def __init__(self, *, camera: int, width: int, height: int, face_max_fps: float,
                 pose_max_fps: float, jpeg_quality: int, emit: Callable[[str, dict], None],
                 open_source: Optional[Callable[[], object]] = None, source_label: str = "摄像头",
                 robot=None):
        # open_source：可选的视频源工厂，返回带 read() / get() / release() 的对象；
        # 不传就用 camera 序号打开本机摄像头（见 stream_source.py，用于推流调试）
        self.camera, self.width, self.height = camera, width, height
        self._open_source, self.source_label = open_source, source_label
        self.face_max_fps, self.pose_max_fps = face_max_fps, pose_max_fps
        self.jpeg_quality = jpeg_quality
        self._emit_fn = emit

        self.detector = EmotionDetector()
        self.health = HealthManager()
        self.posture = PostureAnalyzer()

        self.latest_emotion: Optional[dict] = None
        self.face_present = False
        self.rates = {"display": 0.0, "face": 0.0, "pose": 0.0}
        self.status = {"text": "待命", "error": None, "running": False}

        self.clients = 0  # 有多少浏览器在看画面；没人看时不编码 JPEG（省 CPU）
        self._jpeg: Optional[bytes] = None
        self._seq = 0
        self._lock = threading.Lock()
        self._pending_drink: Optional[dict] = None
        self._pending_activity: Optional[dict] = None   # 起身 / 舒展上肢，推给网页提示
        self._last_emotion_payload = None
        self._last_health = None

        self.robot = robot  # robot.RobotLink（人脸追踪用；None = 不追踪）
        self._last_track_send = 0.0
        self._face_fx = None  # 人脸位置 EMA 平滑（追踪用，抑制抖动）
        self._face_fy = None
        self._stop_evt = threading.Event()
        self._thread: Optional[threading.Thread] = None

    # ------------------------------------------------------------ 生命周期
    def start(self) -> None:
        self._thread = threading.Thread(target=self._supervise, daemon=True, name="engine")
        self._thread.start()

    def stop(self) -> None:
        self._stop_evt.set()
        if self._thread:
            self._thread.join(timeout=10)

    def _supervise(self) -> None:
        """出错（摄像头断开、推理失败等）后等几秒自动重来。"""
        while not self._stop_evt.is_set():
            try:
                self._session()
            except Exception as exc:  # noqa: BLE001
                traceback.print_exc()
                self._set_status(f"出错：{exc}，5 秒后重试", error=str(exc))
                self._stop_evt.wait(5)

    def _set_status(self, text: str, error: Optional[str] = None, running: bool = False) -> None:
        self.status = {"text": text, "error": error, "running": running}
        print(f"[status] {text}", flush=True)
        self._emit("engine_status", self.status)

    def _emit(self, event: str, data: dict) -> None:
        try:
            self._emit_fn(event, data)
        except Exception:  # noqa: BLE001
            traceback.print_exc()

    # ------------------------------------------------------------ 分析
    def _update_emotion(self, face_res) -> None:
        blendshapes = getattr(face_res, "face_blendshapes", None)
        if not blendshapes:
            return
        was_calibrated = self.detector.is_calibrated
        data = self.detector.update(blendshape_dict(blendshapes[0]))
        if not was_calibrated and self.detector.is_calibrated:
            # 情绪校准完成的同一时刻，用校准期间收集的坐姿指标（取中位数）作为坐直基线
            ok = self.health.finish_posture_calibration()
            print(f"[health] 坐直基线{'已更新' if ok else '未更新（未检测到上半身）'}", flush=True)
        emotion = data["emotion"]
        self.latest_emotion = {
            "emotion": int(emotion),
            "emotion_name": EMOTION_NAMES[emotion],
            "confidence": round(float(data["confidence"]), 3),
            "blink_rate": int(data["blink_rate"]),
            "metrics": data["metrics"],   # eye_closed（眼睛闭合）、jaw_open（张嘴），0~1
            "scores": {EMOTION_NAMES[k]: round(float(v), 3) for k, v in data["scores"].items()},
            # 5 条表情线索比放松时多出的程度（0~1，1 = 满分），校准中为 None
            "cues": None if data["cues"] is None else {k: round(float(v), 3) for k, v in data["cues"].items()},
        }

    def _push_posture_features(self) -> None:
        # 正在起身（双肩已明显上移）时各项坐姿指标都不可信，起身离开的过程不能算后仰 / 歪肩
        self.health.update_posture_features({} if self.posture.is_rising else self.posture.features())

    def _update_head(self, face_res, face_lms) -> None:
        """每个人脸结果都更新头部姿态，低头 / 前倾 / 后仰不用等下一个（更慢的）姿态结果。"""
        mats = getattr(face_res, "facial_transformation_matrixes", None) if face_lms is not None else None
        self.posture.update_head(mats[0] if mats else None)
        self._push_posture_features()

    def _update_pose(self, pose_lms, w: int, h: int) -> None:
        activity = self.posture.detect_activity(pose_lms)
        feats = self.posture.extract_features(pose_lms, w, h)
        self._push_posture_features()
        if not self.detector.is_calibrated:
            self.health.add_posture_baseline_sample(feats)

        # 情绪校准完成时若没拍到上半身，坐直基线是空的；之后一出现完整上半身就补取（已有基线不覆盖）
        if self.detector.is_calibrated and self.health.state.posture_baseline is None:
            if self.health.calibrate_posture():
                print("[health] 坐直基线已补取", flush=True)

        if activity is not None:
            self.health.reset_sedentary("起身" if activity == "stand" else "舒展上肢")
            self._pending_activity = {"type": activity}

        if self.posture.detect_drink_action(pose_lms):
            self.health.confirm_drink()
            hs = self.health.state
            hold = round(self.posture.last_drink_hold, 1)
            print(f"[health] 动作识别到喝水（今日第 {hs.drinks_today} 次，手在嘴边约 {hold} 秒）", flush=True)
            self._pending_drink = {"drinks_today": hs.drinks_today, "hold_sec": hold, "ts": hs.last_drink_time}

    def _emotion_payload(self) -> Optional[dict]:
        if self.latest_emotion is None:
            return None
        return {**self.latest_emotion,
                "fps": round(self.rates["display"], 1),
                "face_fps": round(self.rates["face"], 1),
                "pose_fps": round(self.rates["pose"], 1),
                "face_present": self.face_present,
                "calibrated": self.detector.is_calibrated}

    def _update_tracking(self, face_lms) -> None:
        """人脸追踪（UI 开关）：检出人脸时自动转云台 CH1/CH2 保持人脸居中。

        方向实机标定（2026-12-08 用户多轮验证）：
        - A1 左右：90°=中心，dir1 = UI「左右反向」按钮（±1, 默认 -1）
        - A2 上下：0°=上仰位（home 位），正前方角 = track_center2（UI 校准, 默认 45），dir2 = UI「上下反向」
        保守参数（2026-12-08 用户反馈"幅度太大"后）：小增益 40 / 大死区 0.06 / 限幅 45-135 /
        单次最大 12° / EMA 平滑 / 0.4s 间隔 → 防大幅跳变与抖动。
        每次发指令打 [track] 日志（板子日志可查实际指令）。
        镜像画面里人脸与云台看起来永远反向移动，方向判断以实物摄像头为准。
        开关 OFF 或没人脸时不发任何命令（云台停在原位，不抢手动控制）。
        """
        rob = self.robot
        if rob is None:
            return
        if face_lms is None:
            self._face_fx = self._face_fy = None   # 人脸丢失：平滑值复位
            return
        n = len(face_lms)
        rx = sum(lm.x for lm in face_lms) / n
        ry = sum(lm.y for lm in face_lms) / n
        if self._face_fx is None:
            self._face_fx, self._face_fy = rx, ry
        else:  # EMA 平滑：landmark 抖动不再直接变成舵机指令
            self._face_fx = TRACK_SMOOTH * rx + (1 - TRACK_SMOOTH) * self._face_fx
            self._face_fy = TRACK_SMOOTH * ry + (1 - TRACK_SMOOTH) * self._face_fy
        fx, fy = self._face_fx, self._face_fy
        prev = rob.state.get("face_x")
        if prev is None or abs(fx - prev) >= 0.01:
            rob.state["face_x"] = round(fx, 3)
        prev = rob.state.get("face_y")
        if prev is None or abs(fy - prev) >= 0.01:
            rob.state["face_y"] = round(fy, 3)
        if not rob.state.get("face_track"):
            return
        now = time.perf_counter()
        if now - self._last_track_send < TRACK_MIN_INTERVAL:
            return
        # A1 左右（90°=中心）：大致居中 → 回 90；偏移 → 90 + dir1*偏移*GAIN
        # dir1 = UI「左右反向」按钮（±1, 默认 +1 = 2026-12-08 实机标定值, MQTT retained）
        offset = fx - 0.5
        if abs(offset) < TRACK_DEADBAND:
            target = 90
        else:
            dir1 = 1 if rob.state.get("track_dir1") == 1 else -1
            target = int(round(90 + dir1 * offset * TRACK_GAIN))
            target = max(TRACK_LO, min(TRACK_HI, target))
        last = rob.state.get("track_angle")
        if last is None or abs(target - last) >= 2:
            if last is not None:
                delta = target - last
                if abs(delta) > TRACK_MAX_STEP:
                    target = last + (TRACK_MAX_STEP if delta > 0 else -TRACK_MAX_STEP)
            self._last_track_send = now
            rob.state["track_angle"] = target
            rob.send(f"A 1 {target} {TRACK_SPEED}")
            print(f"[track] A 1 {target} fx={fx:.2f}", flush=True)
        # A2 上下（0°=上仰位/home, 正前方角 = track_center2）：大致居中 → 回 center2
        # dir2 = UI「上下反向」按钮（±1, 默认 +1, MQTT retained）
        center2 = max(0, min(150, int(rob.state.get("track_center2") or 45)))
        dir2 = 1 if rob.state.get("track_dir2") == 1 else -1
        target2 = int(round(center2 + dir2 * (fy - 0.5) * TRACK_GAIN_V))
        target2 = max(0, min(150, target2))
        last2 = rob.state.get("track_angle2")
        if last2 is None or abs(target2 - last2) >= 2:
            if last2 is not None:
                delta = target2 - last2
                if abs(delta) > TRACK_MAX_STEP:
                    target2 = last2 + (TRACK_MAX_STEP if delta > 0 else -TRACK_MAX_STEP)
            self._last_track_send = now
            rob.state["track_angle2"] = target2
            rob.send(f"A 2 {target2} {TRACK_SPEED}")
            print(f"[track] A 2 {target2} fy={fy:.2f}", flush=True)

    def _push_state(self) -> None:
        payload = self._emotion_payload()
        if payload is not None and payload != self._last_emotion_payload:
            self._last_emotion_payload = payload
            self._emit("emotion_update", payload)
        health = self.health.get_status()
        if health != self._last_health:
            self._last_health = health
            self._emit("health_update", health)
        if self._pending_drink is not None:
            pending, self._pending_drink = self._pending_drink, None
            self._emit("drink_detected", pending)
        if self._pending_activity is not None:
            pending, self._pending_activity = self._pending_activity, None
            self._emit("activity_detected", pending)

    # ------------------------------------------------------------ 主循环
    def _open_cam(self):
        """打开 USB 摄像头：先用当前序号，失败自动重扫 /dev/video*（USB 热插拔会重枚举序号）。"""
        try:
            return open_camera(self.camera, self.width, self.height)
        except RuntimeError:
            idx = find_camera_index(self.camera, self.width, self.height)
            if idx != self.camera:
                print(f"[engine] 摄像头序号变化：{self.camera} -> {idx}（自动重扫）", flush=True)
                self.camera = idx
            return open_camera(idx, self.width, self.height)

    def _session(self) -> None:
        workers = []
        cap = None
        try:
            self._set_status(f"准备{self.source_label} / 模型…")
            # 先开视频源：打不开时不用白加载模型
            cap = self._open_source() if self._open_source else self._open_cam()
            face_w = make_face_worker(self.face_max_fps)
            workers.append(face_w)
            pose_w = make_pose_worker(self.pose_max_fps)
            workers.append(pose_w)
            cam_size = f"{int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))}"
            self._set_status(f"运行中（{self.source_label} {cam_size}）", running=True)

            t_start = win_t = last_emit = time.perf_counter()
            win_n = win_face = win_pose = 0
            last_face_n = last_pose_n = 0

            while not self._stop_evt.is_set():
                ok, frame = cap.read()
                if not ok:
                    raise RuntimeError(f"读帧失败（{self.source_label}被占用、已断开或推流中断）")
                frame = cv2.flip(frame, 1)  # 镜像，画面更符合直觉
                h, w = frame.shape[:2]
                rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                ts_ms = int((time.perf_counter() - t_start) * 1000)

                # 提交后立即取"最新结果"，不等推理完成
                for wk in workers:
                    wk.submit(rgb, ts_ms)
                    if wk.error:
                        raise RuntimeError(wk.error)
                face_res, face_n, _, _ = face_w.snapshot()
                pose_res, pose_n, _, _ = pose_w.snapshot()
                face_lms = face_res.face_landmarks[0] if face_res and face_res.face_landmarks else None
                pose_lms = pose_res.pose_landmarks[0] if pose_res and pose_res.pose_landmarks else None
                self.face_present = face_lms is not None
                self._update_tracking(face_lms)

                # 只在出了新结果时才分析，避免对同一份结果重复计算
                if face_n != last_face_n:
                    last_face_n = face_n
                    self._update_head(face_res, face_lms)
                    if face_lms is not None:
                        self._update_emotion(face_res)
                if pose_n != last_pose_n:
                    last_pose_n = pose_n
                    self._update_pose(pose_lms, w, h)

                # 在场 = 人脸或姿态任一可见：低头、侧脸时人脸会丢，不能因此判成离开
                self.health.update(self.face_present or pose_lms is not None,
                                   self.latest_emotion if self.face_present else None,
                                   self.rates["display"] or 30.0,
                                   face_present=self.face_present)

                if pose_lms is not None:
                    draw_pose(frame, pose_lms)
                if face_lms is not None:
                    emotion = self.latest_emotion["emotion"] if self.latest_emotion else EMOTION_NEUTRAL
                    draw_face(frame, face_lms, EMOTION_COLORS.get(emotion, EMOTION_COLORS[EMOTION_NEUTRAL]))

                now = time.perf_counter()
                win_n += 1
                if now - win_t >= 1.0:  # 每秒更新一次各项瞬时帧率
                    dt = now - win_t
                    self.rates = {"display": win_n / dt,
                                  "face": (face_n - win_face) / dt,
                                  "pose": (pose_n - win_pose) / dt}
                    win_t, win_n, win_face, win_pose = now, 0, face_n, pose_n

                if self.clients > 0:
                    ok_enc, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
                    if ok_enc:
                        with self._lock:
                            self._jpeg = buf.tobytes()
                            self._seq += 1

                if now - last_emit >= EMIT_INTERVAL:
                    last_emit = now
                    self._push_state()
        finally:
            for wk in workers:
                wk.close()
            if cap is not None:
                cap.release()
            self.status = {**self.status, "running": False}

    # ------------------------------------------------------------ MJPEG
    async def mjpeg(self):
        """MJPEG 异步生成器（给 StreamingResponse 用）。"""
        self.clients += 1
        last = -1
        try:
            while not self._stop_evt.is_set():
                with self._lock:
                    jpeg, seq = self._jpeg, self._seq
                if jpeg is not None and seq != last:
                    last = seq
                    yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpeg + b"\r\n"
                await asyncio.sleep(0.03)
        finally:
            self.clients = max(0, self.clients - 1)

    # ------------------------------------------------------------ 网页操作（返回 {'ok','message',...}）
    def confirm_drink(self) -> dict:
        self.health.confirm_drink()
        print("[health] 网页确认喝水", flush=True)
        return {"ok": True, "message": "已记录喝水"}

    def recalibrate(self) -> dict:
        """重新校准情绪的放松水平和坐直基线：约 3 秒后完成，完成时用这段时间坐姿指标的中位数作为坐直基线。"""
        self.health.clear_posture_baseline_samples()
        self.detector.reset_baseline()
        return {"ok": True, "message": "正在校准，请正脸面对摄像头、放松表情并坐直，约 3 秒"}

    def snapshot(self) -> dict:
        """新连接的网页用：当前状态的完整快照。"""
        return {"status": self.status, "emotion": self._emotion_payload(),
                "health": self.health.get_status()}
