"""情绪识别：FaceLandmarker 自带的表情系数（blendshapes）+ 规则打分，输出负向 / 中性 / 正向。

不训练模型、不需要数据集。表情系数是模型直接给出的 0~1 的值（52 个，比如 mouthSmileLeft、browDownLeft），
这里把它们归成 5 条表情线索。校准时（约 3 秒，放松表情）记下每条线索在自己放松时的水平，
之后只看"比放松时多出来的部分"：有人天生眯眼、嘴角下垂，放松时某些系数就不为 0，不减掉会被误判。
"""

from __future__ import annotations

import statistics
import time
from collections import deque
from typing import Optional

from config import (
    Config, CUE_KEYS, EMOTION_NEGATIVE, EMOTION_NEUTRAL, EMOTION_POSITIVE, NEGATIVE_CUES, POSITIVE_CUES,
)
from posture import TimeSmoothFilter


def blendshape_dict(categories) -> dict:
    """FaceLandmarker 结果里的 face_blendshapes[0]（Category 列表）→ {名称: 分数}。"""
    return {c.category_name: float(c.score) for c in categories}


def _avg(bs: dict, *names: str) -> float:
    return sum(bs.get(n, 0.0) for n in names) / len(names)


def cue_values(bs: dict) -> dict:
    """把表情系数归成 5 条表情线索（原始值，0~1）。"""
    return {
        "smile": _avg(bs, "mouthSmileLeft", "mouthSmileRight"),
        "frown": _avg(bs, "mouthFrownLeft", "mouthFrownRight"),
        "brow_down": _avg(bs, "browDownLeft", "browDownRight"),
        # 眉心上扬是难过 / 担忧的特征；惊讶时整条眉毛一起抬，减掉一半眉梢上扬，避免把惊讶当成负向
        "brow_up": max(0.0, bs.get("browInnerUp", 0.0) - 0.5 * _avg(bs, "browOuterUpLeft", "browOuterUpRight")),
        "lower_lip": _avg(bs, "mouthLowerDownLeft", "mouthLowerDownRight"),
    }


class EmotionDetector:
    def __init__(self):
        self.reset_baseline()

    def reset_baseline(self) -> None:
        """重新开始放松校准，判定状态和眨眼统计一起清零。"""
        self.is_calibrated = False
        self.baseline = {k: 0.0 for k in CUE_KEYS}
        self._calib: list[dict] = []
        self._calib_start: Optional[float] = None
        self._filters = {k: TimeSmoothFilter(Config.EMOTION_SMOOTH_SEC) for k in CUE_KEYS}
        self._emotion = EMOTION_NEUTRAL
        self._eye_closed = False
        self._blinks: deque = deque()

    # ------------------------------------------------------------ 校准
    def _calibrate(self, raw: dict, now: float) -> None:
        if self._calib_start is None:
            self._calib_start = now
        self._calib.append(raw)
        if now - self._calib_start >= Config.EMOTION_CALIB_SEC and len(self._calib) >= Config.EMOTION_CALIB_MIN_FRAMES:
            # 中位数：校准期间偶尔眨眼、说话不会把放松水平拉偏
            self.baseline = {k: statistics.median(r[k] for r in self._calib) for k in CUE_KEYS}
            self._calib = []
            self.is_calibrated = True
            print("[emotion] 放松校准完成：" + "，".join(f"{k} {v:.2f}" for k, v in self.baseline.items()), flush=True)

    # ------------------------------------------------------------ 眨眼
    def _update_blink(self, eye_closed: float, now: float) -> int:
        """闭眼（> BLINK_CLOSE）后再睁眼（< BLINK_OPEN）记一次眨眼，返回最近 BLINK_HISTORY_WINDOW 秒的次数。"""
        if not self._eye_closed and eye_closed > Config.BLINK_CLOSE:
            self._eye_closed = True
        elif self._eye_closed and eye_closed < Config.BLINK_OPEN:
            self._eye_closed = False
            self._blinks.append(now)
        while self._blinks and now - self._blinks[0] > Config.BLINK_HISTORY_WINDOW:
            self._blinks.popleft()
        return len(self._blinks)

    # ------------------------------------------------------------ 判定
    def _decide(self, pos: float, neg: float) -> int:
        scores = {EMOTION_POSITIVE: pos, EMOTION_NEGATIVE: neg}
        top = max(scores, key=scores.get)
        cur = self._emotion
        # 滞回：已经是某种情绪时，分数降到 EXIT 以下才退回中性；另一种情绪超过 ENTER 且更强时直接切换
        if cur != EMOTION_NEUTRAL and scores[cur] >= Config.EMOTION_EXIT and not (
                top != cur and scores[top] >= Config.EMOTION_ENTER and scores[top] > scores[cur]):
            return cur
        return top if scores[top] >= Config.EMOTION_ENTER else EMOTION_NEUTRAL

    def update(self, bs: dict) -> dict:
        """输入一帧的表情系数（blendshape_dict 的结果），返回情绪结果。校准完成前返回中性。"""
        now = time.time()
        raw = cue_values(bs)
        eye_closed = _avg(bs, "eyeBlinkLeft", "eyeBlinkRight")
        metrics = {"eye_closed": round(eye_closed, 3), "jaw_open": round(bs.get("jawOpen", 0.0), 3)}
        blink_rate = self._update_blink(eye_closed, now)   # 眨眼很快，用未平滑的值
        smooth = {k: self._filters[k].update(raw[k]) for k in CUE_KEYS}

        if not self.is_calibrated:
            self._calibrate(raw, now)
            return {"emotion": EMOTION_NEUTRAL, "confidence": 1.0, "blink_rate": blink_rate,
                    "scores": {EMOTION_NEGATIVE: 0.0, EMOTION_NEUTRAL: 1.0, EMOTION_POSITIVE: 0.0},
                    "cues": None, "metrics": metrics}

        cues = {k: min(1.0, max(0.0, (smooth[k] - self.baseline[k]) / Config.EMOTION_CUE_FULL[k]))
                for k in CUE_KEYS}
        pos = max(cues[k] for k in POSITIVE_CUES)
        neg = max(cues[k] for k in NEGATIVE_CUES)
        neutral = 1.0 - max(pos, neg)
        self._emotion = emotion = self._decide(pos, neg)
        scores = {EMOTION_NEGATIVE: neg, EMOTION_NEUTRAL: neutral, EMOTION_POSITIVE: pos}
        return {"emotion": emotion, "confidence": scores[emotion], "blink_rate": blink_rate,
                "scores": scores, "cues": cues, "metrics": metrics}
