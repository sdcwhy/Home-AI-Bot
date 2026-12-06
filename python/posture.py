"""姿态分析：坐姿指标（低头 / 前倾 / 后仰 / 歪肩）、起身 / 舒展上肢（重置久坐）、喝水动作（上-停-下轨迹）。

输入的 landmarks 是 MediaPipe Tasks 的 PoseLandmarker 结果（`result.pose_landmarks[0]`），
共 33 个点，索引和旧版 Pose 一致。坐标是归一化的：x 向右、y 向下，取值 0~1。
头部姿态来自 FaceLandmarker 的 `facial_transformation_matrixes[0]`（4x4，单位约为厘米）。
"""

from __future__ import annotations

import math
import time
from collections import deque
from typing import Optional

from config import Config


def _vis(lm) -> float:
    v = getattr(lm, "visibility", None)
    return 0.0 if v is None else float(v)


class TimeSmoothFilter:
    """按真实时间的指数平滑：跟上一次变化的速度只由 tau（秒）决定，和推理帧率无关。

    按"每个结果"平滑时，板子上姿态每秒只有约 5 个结果，要 1 秒多才跟上动作；帧率越低越慢。
    """

    def __init__(self, tau: float):
        self.tau = tau
        self.value: Optional[float] = None
        self._t = 0.0

    def update(self, v: float) -> float:
        now = time.time()
        if self.value is None:
            self.value = v
        elif now > self._t:
            a = 1.0 - math.exp(-(now - self._t) / self.tau)
            self.value += a * (v - self.value)
        self._t = now
        return self.value


def head_pose(matrix) -> tuple[Optional[float], Optional[float]]:
    """从人脸变换矩阵得到 (俯仰角 度, 头到摄像头的距离 厘米)。

    人脸模型坐标 y 向上、z 指向脸的正前方；矩阵的第 3 列是脸朝向在相机坐标里的方向。
    脸朝向往下偏 = 低头，俯仰角为正。距离取平移的 -z（相机看向 -z）。
    """
    if matrix is None:
        return None, None
    m = [[float(matrix[r][c]) for c in range(4)] for r in range(3)]
    pitch = math.degrees(math.atan2(-m[1][2], m[2][2]))
    dist = -m[2][3]
    return pitch, (dist if dist > 1 else None)


class PostureAnalyzer:
    NOSE = 0
    L_SHOULDER, R_SHOULDER = 11, 12
    L_ELBOW, R_ELBOW = 13, 14
    L_WRIST, R_WRIST = 15, 16

    def __init__(self):
        tau = Config.POSTURE_SMOOTH_SEC
        self._neck_filter = TimeSmoothFilter(tau)
        self._tilt_filter = TimeSmoothFilter(tau)
        self._width_filter = TimeSmoothFilter(tau)
        self._pitch_filter = TimeSmoothFilter(tau)
        self._dist_filter = TimeSmoothFilter(tau)
        self._pose_feats = {"neck_ratio": None, "shoulder_w": None, "shoulder_tilt": None}
        self._head = {"head_pitch": None, "head_dist": None}
        # 喝水
        self._wrist_y_history: deque = deque(maxlen=200)
        self._last_drink_time: Optional[float] = None
        self._last_drink_hold = 0.0
        # 起身
        self._seated_y: Optional[float] = None      # 坐着时双肩中点的 y（慢速跟随）
        self._rise_start: Optional[float] = None
        # 舒展上肢
        self._arms_up_start: Optional[float] = None
        self._stretch_fired = False

    @property
    def is_rising(self) -> bool:
        """双肩正比坐姿位置高出 STAND_RISE（可能正在起身），此时肩宽、颈部比都不可信，不该判断坐姿。"""
        return self._rise_start is not None

    # ------------------------------------------------------------ 低头
    def extract_neck_ratio(self, lms, w: int, h: int) -> Optional[float]:
        """鼻尖到双肩中点的竖直距离 / 肩宽（像素）。坐直时较大，低头时变小；关键点不可见时返回 None。"""
        if not lms or w <= 0 or h <= 0:
            return None
        nose, l_sh, r_sh = lms[self.NOSE], lms[self.L_SHOULDER], lms[self.R_SHOULDER]
        shoulder_w = abs(l_sh.x - r_sh.x) * w
        if min(_vis(nose), _vis(l_sh), _vis(r_sh)) < Config.VISIBILITY_THRESHOLD or shoulder_w <= 1:
            return None
        raw = ((l_sh.y + r_sh.y) / 2.0 - nose.y) * h / shoulder_w
        return self._neck_filter.update(raw)

    def _any_arm_raised(self, lms) -> bool:
        """任一只手腕或手肘举到肩膀以上。抬手会带动肩膀，此时肩宽、肩高差、颈部比都不可信。"""
        th = Config.VISIBILITY_THRESHOLD
        for sh_i, elbow_i, wrist_i in ((self.L_SHOULDER, self.L_ELBOW, self.L_WRIST),
                                       (self.R_SHOULDER, self.R_ELBOW, self.R_WRIST)):
            sh = lms[sh_i]
            if _vis(sh) < th:
                continue
            for p in (lms[elbow_i], lms[wrist_i]):
                if _vis(p) >= th and sh.y - p.y > Config.POSTURE_ARM_RAISED:
                    return True
        return False

    def update_head(self, face_matrix) -> None:
        """每出一个人脸结果调用一次（板子上约 20 次/秒，比姿态的约 5 次/秒快得多）。

        低头、前倾、后仰只用头部指标，所以它们的反应速度跟人脸帧率走，不被姿态帧率拖慢。
        """
        pitch, dist = head_pose(face_matrix)
        if pitch is None:
            self._pitch_filter.value = self._dist_filter.value = None
            self._head = {"head_pitch": None, "head_dist": None}
            return
        self._head = {"head_pitch": self._pitch_filter.update(pitch),
                      "head_dist": self._dist_filter.update(dist) if dist is not None else None}

    def features(self) -> dict:
        """当前的坐姿指标（最近一次姿态结果 + 最近一次头部姿态）。看不到双肩或抬手时全部为 None（不判断）。

        - head_pitch：头部俯仰角（度，低头为正）→ 低头。只转动头部，和身体远近无关
        - head_dist：头到摄像头的距离（厘米）→ 前倾（变近）/ 后仰（变远）。单纯低头距离几乎不变
        - shoulder_tilt：左右肩高度差 / 肩宽 → 歪肩
        - neck_ratio：鼻尖到双肩中点的竖直距离 / 肩宽 → 人脸丢失（低头太多）时备用的低头指标
        - shoulder_w：肩宽像素，只用于显示
        """
        if self._pose_feats["shoulder_w"] is None:
            return {**self._pose_feats, "head_pitch": None, "head_dist": None}
        return {**self._pose_feats, **self._head}

    def extract_features(self, lms, w: int, h: int) -> dict:
        """用新的姿态结果更新肩膀相关指标，返回合并后的 features()。"""
        none = {"neck_ratio": None, "shoulder_w": None, "shoulder_tilt": None}
        self._pose_feats = none
        if not lms or w <= 0 or h <= 0:
            self._reset_pose_filters()
            return self.features()
        th = Config.VISIBILITY_THRESHOLD
        l_sh, r_sh = lms[self.L_SHOULDER], lms[self.R_SHOULDER]
        shoulder_w = abs(l_sh.x - r_sh.x) * w
        if min(_vis(l_sh), _vis(r_sh)) < th or shoulder_w <= 1 or self._any_arm_raised(lms):
            # 清空平滑值：手放下后从新数据开始，不带着抬手时的数值
            self._reset_pose_filters()
            return self.features()

        self._pose_feats = {"shoulder_w": self._width_filter.update(shoulder_w),
                            "neck_ratio": self.extract_neck_ratio(lms, w, h),
                            "shoulder_tilt": self._tilt_filter.update(abs(l_sh.y - r_sh.y) * h / shoulder_w)}
        return self.features()

    def _reset_pose_filters(self) -> None:
        for f in (self._tilt_filter, self._neck_filter, self._width_filter):
            f.value = None

    # ------------------------------------------------------------ 起身 / 舒展
    def _arms_up(self, lms) -> bool:
        """双肘都举到肩膀以上（双手举过头顶时肘部会高过肩膀）。"""
        th = Config.VISIBILITY_THRESHOLD
        pairs = ((lms[self.L_ELBOW], lms[self.L_SHOULDER]), (lms[self.R_ELBOW], lms[self.R_SHOULDER]))
        return all(min(_vis(e), _vis(s)) >= th and s.y - e.y > Config.STRETCH_ELBOW_ABOVE
                   for e, s in pairs)

    def detect_activity(self, lms) -> Optional[str]:
        """返回 'stand'（起身：肩膀上移后紧接着离开画面）/ 'stretch'（舒展上肢）/ None。每次动作只触发一次。"""
        now = time.time()
        th = Config.VISIBILITY_THRESHOLD
        shoulders = None
        if lms:
            l_sh, r_sh = lms[self.L_SHOULDER], lms[self.R_SHOULDER]
            if min(_vis(l_sh), _vis(r_sh)) >= th:
                shoulders = (l_sh.y + r_sh.y) / 2.0

        # 起身：双肩中点比坐着时明显上移，并且在 STAND_LEAVE_SEC 内人离开了画面。
        # 桌面摄像头拍不到髋部，只看肩膀位置会把坐直、伸懒腰、前后挪动当成起身，所以必须"上移后紧接着离开"。
        activity = None
        if shoulders is None:
            if self._rise_start is not None and now - self._rise_start <= Config.STAND_LEAVE_SEC:
                activity = "stand"
            self._rise_start = None
            self._seated_y = None   # 人回来后重新学习坐姿位置
        elif self._seated_y is None:
            self._seated_y = shoulders
        elif self._seated_y - shoulders > Config.STAND_RISE:
            if self._rise_start is None:
                self._rise_start = now
            elif now - self._rise_start > Config.STAND_LEAVE_SEC:
                # 上移后一直没离开：不是起身（换了坐姿、伸懒腰、摄像头被挪动），把当前位置当作新的坐姿位置
                self._seated_y, self._rise_start = shoulders, None
        else:
            self._rise_start = None
            self._seated_y += Config.STAND_REF_ALPHA * (shoulders - self._seated_y)

        # 舒展上肢：双肘举过肩膀并保持一段时间
        if lms and self._arms_up(lms):
            if self._arms_up_start is None:
                self._arms_up_start = now
            if not self._stretch_fired and now - self._arms_up_start >= Config.STRETCH_HOLD_SEC:
                self._stretch_fired = True
                activity = activity or "stretch"
        else:
            self._arms_up_start, self._stretch_fired = None, False
        return activity

    # ------------------------------------------------------------ 喝水
    @property
    def last_drink_hold(self) -> float:
        """最近一次喝水时，手在嘴边停留的秒数（近似值）。"""
        return self._last_drink_hold

    def detect_drink_action(self, lms) -> bool:
        """检测"一只手抬到肩上方 → 停留 → 放下"的完整轨迹，判定为喝了一次水（一次性触发）。

        用手腕相对肩膀的 y 坐标做归一化，不依赖人脸（杯子遮脸也能识别），和相机距离无关；
        必须完整走完抬起、停留、放下三步才触发，并带冷却时间防重复。
        双手举起（舒展）或手举过头顶时不算喝水。
        """
        if not lms:
            self._wrist_y_history.clear()
            return False

        l_wrist, r_wrist = lms[self.L_WRIST], lms[self.R_WRIST]
        l_sh, r_sh = lms[self.L_SHOULDER], lms[self.R_SHOULDER]
        nose = lms[self.NOSE]

        # 在可见的手里取位置更高的那只（喝水时手会抬到最高）；两只都看不清时不判断
        candidates = []
        if min(_vis(l_wrist), _vis(l_sh)) >= 0.5:
            candidates.append((l_wrist.y - l_sh.y, l_wrist, l_sh))
        if min(_vis(r_wrist), _vis(r_sh)) >= 0.5:
            candidates.append((r_wrist.y - r_sh.y, r_wrist, r_sh))
        if not candidates:
            self._wrist_y_history.clear()
            return False
        _, wrist, shoulder = min(candidates, key=lambda c: c[0])

        # 舒展上肢、手举过头顶（高过鼻尖较多）都不是喝水
        above_head = _vis(nose) >= Config.VISIBILITY_THRESHOLD and nose.y - wrist.y > Config.DRINK_ABOVE_HEAD
        if self._arms_up(lms) or above_head:
            self._wrist_y_history.clear()
            return False

        now = time.time()
        self._wrist_y_history.append((now, wrist.y - shoulder.y))  # 负值 = 手腕在肩膀上方
        while self._wrist_y_history and now - self._wrist_y_history[0][0] > Config.DRINK_PATTERN_WINDOW_SEC:
            self._wrist_y_history.popleft()
        if len(self._wrist_y_history) < 5:
            return False

        raise_th = Config.DRINK_PATTERN_RAISE_TH
        # 抬起：窗口内最高点必须高过阈值
        if min(y for _, y in self._wrist_y_history) >= raise_th:
            return False
        # 停留：抬起状态累计时长不少于 hold
        total = self._wrist_y_history[-1][0] - self._wrist_y_history[0][0]
        if total <= 0:
            return False
        raised = sum(1 for _, y in self._wrist_y_history if y < raise_th)
        hold = raised / len(self._wrist_y_history) * total
        if hold < Config.DRINK_PATTERN_HOLD_SEC:
            return False
        # 放下：当前手腕已回到肩膀附近
        if self._wrist_y_history[-1][1] < Config.DRINK_PATTERN_LOWER_TH:
            return False

        triggered = (self._last_drink_time is None
                     or now - self._last_drink_time > Config.DRINK_PATTERN_COOLDOWN_SEC)
        if triggered:
            self._last_drink_time = now
            self._last_drink_hold = hold
        self._wrist_y_history.clear()  # 触发或在冷却中都清空，避免重复判断
        return triggered
