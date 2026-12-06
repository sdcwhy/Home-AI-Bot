"""健康状态管理：久坐（起身 / 舒展上肢可重置）、喝水次数、情绪异常、坐姿（低头 / 歪肩 / 前倾 / 后仰）。

所有判断都基于真实时间戳，和推理帧率无关。
"""

from __future__ import annotations

import statistics
import time
from collections import deque
from typing import Optional

from config import Config, EMOTION_NAMES, NEGATIVE_EMOTIONS


def _round(v: Optional[float]) -> Optional[float]:
    return None if v is None else round(v, 3)


# 不良姿态类型（显示顺序）；同时成立时提醒偏离最严重的那个
POSTURE_TYPES = ("tilt", "shoulder_tilt", "lean_forward", "lean_back")


class HealthState:
    def __init__(self):
        # 久坐
        self.sedentary_start_time: Optional[float] = None
        self.last_face_detected_time: Optional[float] = None
        self.is_sedentary_warning = False
        self.total_sedentary_time = 0.0
        self.last_sedentary_accum_time: Optional[float] = None
        self.consecutive_away_frames = 0

        # 喝水
        self.last_drink_time: Optional[float] = None
        self.drink_interval = Config.DRINK_INTERVAL
        self.drinks_today = 0                          # 今天喝水的次数（喝一口算一次，不是杯数）
        self.drink_day = time.strftime("%Y-%m-%d")     # 跨天时清零
        self.is_drink_warning = False

        # 情绪
        self.negative_emotion_start: Optional[float] = None
        self.total_negative_time = 0.0
        self.emotion_scores = {name: 0.0 for name in EMOTION_NAMES.values()}
        self.is_emotion_warning = False
        self.emotion_reminder_text: Optional[str] = None
        self.emotion_window_ratio = 0.0

        # 工作时间
        self.work_start_time: Optional[float] = None
        self.total_work_time = 0.0
        self.last_work_accum_time: Optional[float] = None

        # 姿态
        self.posture_features: dict = {}                  # 本帧坐姿指标，见 PostureAnalyzer.extract_features
        self.posture_baseline: Optional[dict] = None      # 校准时记下的坐直指标；未校准为 None
        self.posture_bad_start: dict = {}                 # 不良姿态类型 -> 开始时间
        self.posture_ok_since: dict = {}                  # 正在计时的姿态 -> 开始恢复的时间（恢复不够久不清零）
        self.posture_metrics: dict = {}                   # 姿态类型 -> 当前偏离量 / 阈值 / 严重程度，给网页显示
        self.is_posture_warning = False
        self.posture_warning_type: Optional[str] = None   # POSTURE_TYPES 之一或 None
        self.neck_baseline = Config.NECK_RATIO_DEFAULT

    def get_status(self) -> dict:
        now = time.time()
        warning_type = self.posture_warning_type
        active_warnings = []
        if warning_type:
            active_warnings.append(f"posture:{warning_type}")
        if self.is_sedentary_warning and not warning_type:
            active_warnings.append("sedentary")
        if self.is_drink_warning:
            active_warnings.append("drink")
        if self.is_emotion_warning:
            active_warnings.append("emotion")
        # 前端一次只显示一个提醒：低头 > 久坐 > 喝水 > 情绪
        priority = [f"posture:{t}" for t in POSTURE_TYPES] + ["sedentary", "drink", "emotion"]
        primary_warning = next((w for w in priority if w in active_warnings), None)

        return {
            "sedentary": {
                "status": "warning" if self.is_sedentary_warning else "normal",
                "current_time": int(now - self.sedentary_start_time) if self.sedentary_start_time else 0,
                "total_today": int(self.total_sedentary_time),
                "warning_shown": self.is_sedentary_warning,
            },
            "hydration": {
                "last_drink_ago": int(now - self.last_drink_time) if self.last_drink_time else 999999,
                "drinks_today": self.drinks_today,
                "interval": self.drink_interval,
                "warning_shown": self.is_drink_warning,
            },
            "emotion": {
                "negative_ratio": self.total_negative_time / max(1, self.total_work_time),
                "scores": {k: round(v, 1) for k, v in self.emotion_scores.items()},
                "warning": self.is_emotion_warning,
                "reminder_text": self.emotion_reminder_text,
                "window_ratio": round(self.emotion_window_ratio, 3),
            },
            "work": {
                "start_time": time.strftime("%H:%M", time.localtime(self.work_start_time)) if self.work_start_time else "--:--",
                "total_time": int(self.total_work_time),
                "status": "active" if self.last_face_detected_time and (now - self.last_face_detected_time < 30) else "away",
            },
            "posture": {
                "neck_ratio": _round(self.posture_features.get("neck_ratio")),
                "neck_baseline": round(self.neck_baseline, 3),
                # 回正后的容错期（POSTURE_RECOVER_SEC）里计时在后台保留，但界面上立即显示为正常
                "head_low_seconds": int(now - self.posture_bad_start["tilt"])
                                    if "tilt" in self.posture_bad_start and "tilt" not in self.posture_ok_since else 0,
                "bad_seconds": {t: int(now - s) for t, s in self.posture_bad_start.items()
                                if t not in self.posture_ok_since},
                "baseline_ready": self.posture_baseline is not None,
                "metrics": self.posture_metrics,
                "features": {k: _round(v) for k, v in self.posture_features.items()},
                "warning": self.is_posture_warning,
                "warning_type": warning_type,
            },
            "active_warnings": active_warnings,
            "primary_warning": primary_warning,
        }


class HealthManager:
    def __init__(self):
        self.state = HealthState()
        self._emotion_history: deque = deque(maxlen=20000)  # 情绪滑动窗口：(时间, 名称, 是否负向)
        self._last_emotion_sample = 0.0                     # 按 1 Hz 采样
        self._baseline_samples: deque = deque(maxlen=60)    # 校准期间的坐姿指标，校准完成时取中位数

    @property
    def neck_baseline(self) -> float:
        """坐直时的 neck_ratio，可通过校准更新。"""
        return self.state.neck_baseline

    def update(self, present: bool, emotion_data: Optional[dict], fps_estimate: float = 30.0,
               face_present: Optional[bool] = None) -> None:
        """present：人在不在场（人脸或姿态任一可见）。低头、侧脸时人脸会丢，但姿态通常还在。
        face_present：人脸是否可见，不传就当作和 present 一样。"""
        self._roll_day()
        self._check_sedentary(present, fps_estimate)
        self._check_drink(present)
        self._check_emotion(emotion_data)
        self._check_posture(present if face_present is None else face_present)

    # ------------------------------------------------------------ 久坐
    def _check_sedentary(self, present: bool, fps_estimate: float) -> None:
        now = time.time()
        hs = self.state
        # 离开多久算真正离开：按当前帧率换算成"连续不在场的帧数"
        away_reset_frames = max(1, int(Config.AWAY_RESET_TIME * max(fps_estimate, 5.0)))

        if present:
            hs.consecutive_away_frames = 0
            hs.last_face_detected_time = now

            if hs.work_start_time is None:
                hs.work_start_time = now
            if hs.last_work_accum_time is None:
                hs.last_work_accum_time = now
            else:
                hs.total_work_time += now - hs.last_work_accum_time
                hs.last_work_accum_time = now

            if hs.last_sedentary_accum_time is None:
                hs.last_sedentary_accum_time = now
            else:
                hs.total_sedentary_time += now - hs.last_sedentary_accum_time
                hs.last_sedentary_accum_time = now

            # 首次在场时开始计时；短暂离开不会重置
            if hs.sedentary_start_time is None:
                hs.sedentary_start_time = now

            duration = now - hs.sedentary_start_time
            if duration > Config.SEDENTARY_THRESHOLD and not hs.is_sedentary_warning:
                hs.is_sedentary_warning = True
                print(f"[health] 久坐提醒：已连续 {duration / 60:.1f} 分钟", flush=True)
        else:
            hs.consecutive_away_frames += 1
            if hs.consecutive_away_frames >= away_reset_frames:
                if hs.sedentary_start_time is not None and hs.last_sedentary_accum_time is not None:
                    hs.total_sedentary_time += now - hs.last_sedentary_accum_time
                hs.sedentary_start_time = None
                hs.last_sedentary_accum_time = None
                hs.is_sedentary_warning = False
                hs.consecutive_away_frames = 0
                hs.last_work_accum_time = None

    def reset_sedentary(self, reason: str) -> None:
        """起身或舒展上肢后重新开始久坐计时（reason 只用于日志）。"""
        hs = self.state
        now = time.time()
        if hs.sedentary_start_time is not None and hs.last_sedentary_accum_time is not None:
            hs.total_sedentary_time += now - hs.last_sedentary_accum_time
            hs.last_sedentary_accum_time = now
        hs.sedentary_start_time = now if hs.sedentary_start_time is not None else None
        hs.is_sedentary_warning = False
        print(f"[health] 久坐计时已重置（{reason}）", flush=True)

    # ------------------------------------------------------------ 喝水
    def _roll_day(self) -> None:
        today = time.strftime("%Y-%m-%d")
        if today != self.state.drink_day:
            self.state.drink_day = today
            self.state.drinks_today = 0

    def _check_drink(self, present: bool) -> None:
        """第一次检测到人在场时开始计时，超过间隔就提醒。"""
        now = time.time()
        hs = self.state
        if hs.last_drink_time is None:
            if not present:
                return
            hs.last_drink_time = now
        if now - hs.last_drink_time > hs.drink_interval and not hs.is_drink_warning:
            hs.is_drink_warning = True
            print("[health] 该喝水了", flush=True)

    # ------------------------------------------------------------ 情绪
    def _check_emotion(self, emotion_data: Optional[dict]) -> None:
        """30 分钟滑动窗口内负向情绪占比过高就提醒；按 1 Hz 采样。"""
        if not emotion_data:
            return
        now = time.time()
        hs = self.state

        emotion = emotion_data.get("emotion")
        emotion_name = EMOTION_NAMES.get(emotion, "Neutral")
        hs.emotion_scores[emotion_name] = hs.emotion_scores.get(emotion_name, 0) + 0.1
        is_negative = emotion in NEGATIVE_EMOTIONS

        if now - self._last_emotion_sample >= 1.0:
            self._last_emotion_sample = now
            self._emotion_history.append((now, emotion_name, is_negative))
            while now - self._emotion_history[0][0] > Config.EMOTION_WINDOW_SEC:
                self._emotion_history.popleft()

            total = len(self._emotion_history)
            ratio = sum(1 for _, _, neg in self._emotion_history if neg) / total
            hs.emotion_window_ratio = ratio

            if total >= Config.EMOTION_MIN_SAMPLES and ratio > Config.EMOTION_NEGATIVE_RATIO:
                if not hs.is_emotion_warning:
                    hs.emotion_reminder_text = Config.EMOTION_REMINDER_TEXT
                    hs.is_emotion_warning = True
                    print(f"[health] 情绪提醒：负向占比 {ratio:.0%}，样本 {total}", flush=True)
            else:
                if hs.is_emotion_warning:
                    print(f"[health] 情绪已恢复（负向占比 {ratio:.0%}）", flush=True)
                hs.is_emotion_warning = False
                hs.emotion_reminder_text = None

        # 连续负向情绪的持续时间（界面兼容字段）
        if is_negative:
            if hs.negative_emotion_start is None:
                hs.negative_emotion_start = now
            hs.total_negative_time = now - hs.negative_emotion_start
        else:
            hs.negative_emotion_start = None
            hs.total_negative_time = 0.0

    # ------------------------------------------------------------ 姿态
    def _posture_metrics(self, face_present: bool) -> dict:
        """每种姿态相对坐直基线的偏离量。severity = 偏离量 / 阈值，>= 1 表示不良；看不清或没有基线的不出现。

        四种姿态各用自己的指标，互不干扰：
        - 低头：头部俯仰角（只转动头部，前倾 / 后仰时几乎不变）；人脸丢失（低头太多）或还没有角度基线时用颈部比
        - 前倾 / 后仰：头到摄像头的距离（单纯低头时几乎不变）
        - 歪肩：左右肩高度差
        除低头外都要求看得到人脸：人走出画面时人脸先丢、肩膀变小，不能当成后仰。
        """
        hs = self.state
        f = hs.posture_features
        b = hs.posture_baseline or {}
        out = {}

        def put(t, value, threshold, unit, source=None):
            out[t] = {"value": round(value, 3), "threshold": round(threshold, 4), "unit": unit,
                      "severity": round(value / threshold, 3), "source": source}

        if face_present and f.get("head_pitch") is not None and b.get("head_pitch") is not None:
            put("tilt", f["head_pitch"] - b["head_pitch"], Config.HEAD_PITCH_DEG, "deg", "pitch")
        elif f.get("neck_ratio") is not None and hs.neck_baseline > 0:
            # 颈部比下降的比例；阈值 = 1 - HEAD_TILT_RATIO
            put("tilt", 1 - f["neck_ratio"] / hs.neck_baseline, 1 - Config.HEAD_TILT_RATIO, "pct", "neck")

        if not face_present:
            return out
        if f.get("head_dist") is not None and b.get("head_dist"):
            closer = (b["head_dist"] - f["head_dist"]) / b["head_dist"]   # 正 = 变近
            put("lean_forward", closer, Config.LEAN_FORWARD_RATIO, "pct")
            put("lean_back", -closer, Config.LEAN_BACK_RATIO, "pct")
        if f.get("shoulder_tilt") is not None and b.get("shoulder_tilt") is not None:
            put("shoulder_tilt", f["shoulder_tilt"] - b["shoulder_tilt"], Config.SHOULDER_TILT, "")
        return out

    def _check_posture(self, face_present: bool = True) -> None:
        """某种不良姿态持续 POSTURE_BAD_MINUTES 分钟 → 提醒；同时有多种时报最严重的那个。

        进入用阈值、退出用阈值 × POSTURE_EXIT_FACTOR（滞回）；回正不足 POSTURE_RECOVER_SEC 不清零计时，
        否则幅度接近阈值时指标一抖动，1 分钟就永远攒不满。
        回正（低于退出线）之后，要重新达到进入线（100%）才算再次偏离；只回到退出线以上不算，
        否则偏离量在退出线附近抖动时，提醒条会一下出现一下消失（闪烁）。
        """
        now = time.time()
        hs = self.state
        metrics = self._posture_metrics(face_present)
        hs.posture_metrics = metrics
        for t in POSTURE_TYPES:
            sev = metrics[t]["severity"] if t in metrics else None
            tracking = t in hs.posture_bad_start
            recovering = t in hs.posture_ok_since
            if sev is not None and sev >= (Config.POSTURE_EXIT_FACTOR if tracking and not recovering else 1.0):
                hs.posture_bad_start.setdefault(t, now)
                hs.posture_ok_since.pop(t, None)
            elif tracking:
                since = hs.posture_ok_since.setdefault(t, now)
                if now - since >= Config.POSTURE_RECOVER_SEC:
                    hs.posture_bad_start.pop(t, None)
                    hs.posture_ok_since.pop(t, None)

        limit = Config.POSTURE_BAD_MINUTES * 60
        eligible = [t for t, s in hs.posture_bad_start.items()
                    if t not in hs.posture_ok_since and now - s >= limit]
        if hs.posture_warning_type in eligible:
            warning = hs.posture_warning_type      # 已在提醒的保持不变，避免两种姿态之间来回切换
        else:
            warning = max(eligible, key=lambda t: metrics[t]["severity"], default=None)
        if warning != hs.posture_warning_type:
            print(f"[health] 姿态提醒：{warning}", flush=True)
        hs.posture_warning_type = warning
        hs.is_posture_warning = warning is not None

    def update_posture_features(self, features: dict) -> None:
        self.state.posture_features = features or {}

    def _set_posture_baseline(self, baseline: dict) -> None:
        hs = self.state
        hs.neck_baseline = baseline["neck_ratio"]
        hs.posture_baseline = baseline
        hs.posture_bad_start.clear()   # 基线换了，之前的计时不再有意义
        hs.posture_ok_since.clear()

    def calibrate_posture(self) -> bool:
        """把当前一帧的坐姿指标记为坐直基线（颈部比同时作为低头基线），成功返回 True。"""
        feats = self.state.posture_features
        if feats.get("neck_ratio") is None:
            return False
        self._set_posture_baseline(dict(feats))
        return True

    def add_posture_baseline_sample(self, features: dict) -> None:
        """校准期间收集坐姿指标（看不到肩膀的帧不要）。"""
        if features and features.get("neck_ratio") is not None:
            self._baseline_samples.append(dict(features))

    def clear_posture_baseline_samples(self) -> None:
        self._baseline_samples.clear()

    def finish_posture_calibration(self) -> bool:
        """校准完成：样本够多就取每项指标的中位数做基线（个别异常帧不影响），否则退回只取当前一帧。"""
        samples = list(self._baseline_samples)
        self._baseline_samples.clear()
        if len(samples) < Config.POSTURE_BASELINE_MIN_SAMPLES:
            return self.calibrate_posture()
        baseline = {}
        for k in samples[0]:
            vals = [s[k] for s in samples if s.get(k) is not None]
            baseline[k] = statistics.median(vals) if vals else None
        self._set_posture_baseline(baseline)
        return True

    def confirm_drink(self) -> None:
        """记一次喝水（手势识别或网页按钮）。"""
        self._roll_day()
        hs = self.state
        hs.last_drink_time = time.time()
        hs.drinks_today += 1
        hs.is_drink_warning = False

    def get_status(self) -> dict:
        return self.state.get_status()
