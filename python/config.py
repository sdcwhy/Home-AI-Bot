"""常量与阈值（情绪、健康提醒、姿态、喝水手势）。

运行参数（摄像头序号、分辨率、限速等）在 main.py 顶部，这里只放业务阈值。
"""

# ---------------------------------------------------------------- 情绪类别（3 类）
# 健康提醒只需要区分"负向"，所以只输出 3 类：负向 / 中性 / 正向
EMOTION_NEGATIVE = 0
EMOTION_NEUTRAL = 1
EMOTION_POSITIVE = 2

EMOTION_NAMES = {
    EMOTION_NEGATIVE: "Negative",
    EMOTION_NEUTRAL: "Neutral",
    EMOTION_POSITIVE: "Positive",
}

# 画面上人脸轮廓的颜色（BGR）
EMOTION_COLORS = {
    EMOTION_NEGATIVE: (0, 0, 255),
    EMOTION_NEUTRAL: (180, 180, 180),
    EMOTION_POSITIVE: (0, 255, 0),
}

# 属于负向情绪的类别（健康提醒统计用）
NEGATIVE_EMOTIONS = {EMOTION_NEGATIVE}

# 表情线索：由 FaceLandmarker 的表情系数（blendshapes，0~1）组合而成，计算方式见 emotion.cue_values()。
# 正向只看微笑；负向取几条线索里最强的一条
POSITIVE_CUES = ("smile",)
# 抿嘴（press）不作为负向线索：笑的时候嘴唇会同时收紧，它会在微笑时冒到判定线附近，导致负向和正向来回跳
# 皱鼻、下巴上提、睁大眼睛已去掉：下巴和眼睛的系数受脸的位置、五官形状影响大，不稳定
NEGATIVE_CUES = ("frown", "brow_down", "brow_up", "lower_lip")
CUE_KEYS = POSITIVE_CUES + NEGATIVE_CUES


class Config:
    # ---- 情绪检测
    EMOTION_CALIB_SEC = 3.0           # 放松校准时长（秒）：记下每条线索在自己放松时的水平
    EMOTION_CALIB_MIN_FRAMES = 15     # 且至少要这么多个人脸结果
    # 每条线索比放松时多出多少算满分 1.0。初始值，按 MediaPipe 表情系数的常见幅度估计，需要真人实测后调整：
    # 某条线索做足了表情也到不了 1.0 就调小，平时就容易冒高就调大
    EMOTION_CUE_FULL = {
        "smile": 0.45,       # 微笑：mouthSmileLeft / Right
        "frown": 0.15,       # 嘴角下垂：mouthFrownLeft / Right。实测皱眉瞪眼时系数整体偏弱，满分需要较小
        "brow_down": 0.15,   # 皱眉：browDownLeft / Right。实测皱眉瞪眼的原始值只比放松时高约 0.1，满分 0.35 时远达不到 0.5
        "brow_up": 0.35,     # 眉心上扬（难过 / 担忧）：browInnerUp 减去一半眉梢上扬，避免把惊讶算进来
        "lower_lip": 0.25,   # 下唇下压（撇嘴）：mouthLowerDownLeft / Right。初始值，未实测
    }
    EMOTION_ENTER = 0.5               # 线索分数达到该值才判为正向 / 负向
    EMOTION_EXIT = 0.35               # 已判为某种情绪后，分数降到该值以下才退回中性（防止阈值附近来回翻转）
    EMOTION_SMOOTH_SEC = 0.15         # 线索平滑的时间常数（秒），按真实时间计算，和推理帧率无关
    BLINK_CLOSE = 0.5                 # 眨眼系数（eyeBlinkLeft / Right 平均）超过该值算闭眼
    BLINK_OPEN = 0.3                  # 低于该值算睁眼；闭眼 → 睁眼记一次眨眼
    BLINK_HISTORY_WINDOW = 60         # 眨眼率统计窗口（秒）

    # ---- 久坐 / 喝水
    SEDENTARY_THRESHOLD = 45 * 60     # 久坐阈值（秒）
    AWAY_RESET_TIME = 60              # 离开多久算真正离开，重置久坐计时（秒）；初始值，需实测调整
    DRINK_INTERVAL = 30 * 60          # 喝水提醒间隔（秒）

    # ---- 情绪异常（滑动窗口）
    EMOTION_WINDOW_SEC = 30 * 60      # 窗口时长（秒）
    EMOTION_NEGATIVE_RATIO = 0.4      # 窗口内负向情绪占比阈值
    EMOTION_MIN_SAMPLES = 60          # 最小样本数（按 1 Hz 采样，即至少 1 分钟）
    EMOTION_REMINDER_TEXT = "深呼吸 3 次，起身走动片刻"

    # ---- 喝水手势（上-停-下 轨迹）
    DRINK_PATTERN_WINDOW_SEC = 3.0    # 轨迹历史窗口（秒）
    DRINK_PATTERN_RAISE_TH = -0.05    # wrist.y 比 shoulder.y 高出该值算"抬起"
    DRINK_PATTERN_LOWER_TH = 0.02     # wrist.y 回到 shoulder.y + 该值算"放下"
    DRINK_PATTERN_HOLD_SEC = 0.5      # 抬手后至少停留的秒数
    DRINK_PATTERN_COOLDOWN_SEC = 5.0  # 触发后冷却时间（防重复）
    DRINK_ABOVE_HEAD = 0.05           # 手腕高过鼻尖超过该值 → 是举手不是喝水

    # ---- 起身 / 舒展上肢（都会重置久坐计时）
    STAND_RISE = 0.12                 # 双肩中点比坐着时上移超过画面高度的该比例，才开始计"起身"
    STAND_LEAVE_SEC = 5.0             # 上移后必须在这么多秒内离开画面才算起身；超时则当作换了坐姿
    STAND_REF_ALPHA = 0.02            # 坐姿参考位置的跟随速度（每个姿态结果）
    STRETCH_ELBOW_ABOVE = 0.03        # 双肘都高过各自肩膀该值 → 双手举过头顶
    STRETCH_HOLD_SEC = 3.0            # 举过头顶要保持的秒数

    # ---- 姿态
    VISIBILITY_THRESHOLD = 0.5        # 关键点可见度下限，低于则视为不可用
    NECK_RATIO_DEFAULT = 0.5          # 未校准时的颈部基线（坐直时的 neck_ratio）
    POSTURE_BAD_MINUTES = 1           # 任一不良姿态持续该分钟数 → 提醒
    POSTURE_ARM_RAISED = 0.03         # 任一手腕或手肘高过同侧肩膀该值（归一化）→ 视为抬手，暂停姿态判断
    # 以下阈值都相对坐直基线计算，属于初始值，需要实机测试后调整。四种姿态各用自己的指标，调一个不影响另外三个
    # 第一次实测（15 度 / 12% / 10% / 0.08）偏灵敏，统一调高约 1/3
    HEAD_PITCH_DEG = 20.0             # 低头：头部俯仰角比基线往下超过该角度（度）
    HEAD_TILT_RATIO = 0.80            # 低头（人脸丢失时备用）：颈部比低于基线的该比例
    LEAN_FORWARD_RATIO = 0.16         # 前倾：头到摄像头的距离比基线近超过该比例
    LEAN_BACK_RATIO = 0.13            # 后仰：头到摄像头的距离比基线远超过该比例
    SHOULDER_TILT = 0.10              # 歪肩：左右肩高度差（以肩宽为单位）比基线增加超过该值
    POSTURE_EXIT_FACTOR = 0.8         # 已在计时的姿态，偏离量回到阈值的该比例以内才算恢复（防止阈值附近来回跳）
    POSTURE_RECOVER_SEC = 3.0         # 恢复要持续这么久才清零计时；短暂回正不打断 1 分钟的累计
    POSTURE_BASELINE_MIN_SAMPLES = 10 # 校准期间至少收集这么多帧坐姿指标才用中位数做基线，否则只取当前一帧
    POSTURE_SMOOTH_SEC = 0.3          # 坐姿指标平滑的时间常数（秒）：约 0.7 秒跟上 90% 的变化；越小越快，抖动越大
