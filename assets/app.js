/*
 * SPDX-FileCopyrightText: Copyright (C) Arduino s.r.l. and/or its affiliated companies
 * SPDX-License-Identifier: MPL-2.0
 */

const emotionColors = {
    'Positive': '#00C853',
    'Neutral': '#B4B4B4',
    'Negative': '#FF6B6B'
};

// 情绪翻译字典
const emotionTranslations = {
    'Positive': '正向',
    'Neutral': '中性',
    'Negative': '负向'
};

// 情绪图标映射
const emotionIcons = {
    'Positive': '😊',
    'Neutral': '😐',
    'Negative': '😟'
};

// 页面、Socket.IO、视频流都和 Python 在同一个地址下（App Lab WebUI），不需要再配置 IP 和端口
const socket = io();
let videoReconnectTimer = null;
let engineStatus = { text: '正在连接…', error: null, running: false };

document.addEventListener('DOMContentLoaded', () => {
    initVideoStream();
});

function wireVideo(imgId, phId) {
    const videoImg = document.getElementById(imgId);
    const placeholder = document.getElementById(phId);
    videoImg.onload = function() {
        if (placeholder) placeholder.classList.add('hidden');
        if (videoReconnectTimer) {
            clearTimeout(videoReconnectTimer);
            videoReconnectTimer = null;
        }
    };
    videoImg.onerror = function() {
        if (placeholder) placeholder.classList.remove('hidden');
        // 视频流还没准备好或断开，3秒后自动重连
        if (!videoReconnectTimer) {
            videoReconnectTimer = setTimeout(() => {
                videoImg.src = `/video_feed?t=${Date.now()}`;
                videoReconnectTimer = null;
            }, 3000);
        }
    };
    return videoImg;
}

function initVideoStream() {
    const video = wireVideo('video', 'video-placeholder');
    wireVideo('video-m', 'video-placeholder-m');
    routeVideo(video);
}

// 视频路由：电脑版用大窗口 #video，手机版用机器人区的小窗口 #video-m（常显），同时只有一个 MJPEG 连接
function routeVideo() {
    const v = document.getElementById('video');
    const vm = document.getElementById('video-m');
    const pc = document.body.classList.contains('view-pc');
    if (pc) {
        if (!v.getAttribute('src')) v.src = '/video_feed';
        vm.removeAttribute('src');
    } else {
        v.removeAttribute('src');
        if (!vm.getAttribute('src')) vm.src = '/video_feed';
    }
}

// 状态徽标 = 连接状态 + 引擎状态
function renderStatus() {
    const statusEl = document.getElementById('status');
    const errorEl = document.getElementById('error-container');
    if (!socket.connected) {
        statusEl.textContent = '连接断开';
        statusEl.className = 'emotion-status disconnected';
        errorEl.style.display = 'none';
        return;
    }
    if (engineStatus.error) {
        statusEl.textContent = '服务异常';
        statusEl.className = 'emotion-status disconnected';
        errorEl.textContent = engineStatus.text;
        errorEl.style.display = 'block';
        return;
    }
    errorEl.style.display = 'none';
    statusEl.textContent = engineStatus.running ? '运行中' : engineStatus.text;
    statusEl.className = engineStatus.running ? 'emotion-status connected' : 'emotion-status';
}

socket.on('connect', () => {
    socket.emit('get_state', {});   // 刷新页面后同步当前状态
    renderStatus();
});

socket.on('disconnect', () => {
    renderStatus();
});

socket.on('engine_status', (data) => {
    const wasRunning = engineStatus.running;
    engineStatus = data;
    renderStatus();
    // 页面先连上、引擎后启动（比如应用刚重启）时，补要一次状态
    if (data.running && !wasRunning) socket.emit('get_state', {});
});

socket.on('emotion_update', (data) => {
    updateUI(data);
});

socket.on('health_update', (data) => {
    updateHealthUI(data);
});

socket.on('drink_detected', (data) => {
    showToast(`识别到喝水，今日第 ${data.drinks_today} 次`);
});

socket.on('activity_detected', (data) => {
    showToast(data.type === 'stand' ? '检测到起身，久坐计时已重置' : '检测到舒展上肢，久坐计时已重置');
});

socket.on('action_result', (res) => {
    showToast((res && res.message) || '完成');
});

function updateUI(d) {
    if (!d || d.error) return;

    const placeholder = document.getElementById('video-placeholder');
    const videoImg = document.getElementById('video');

    if (placeholder && !videoImg.src) {
        placeholder.classList.add('hidden');
    }

    // 更新"当前状态"面板 - 情绪
    const emotionEl = document.getElementById('status-emotion');
    if (!d.face_present) {
        document.getElementById('status-emotion-icon').textContent = '😐';
        emotionEl.textContent = '未检测到人脸';
        emotionEl.style.color = '#B4B4B4';
    } else if (d.calibrated === false) {
        document.getElementById('status-emotion-icon').textContent = '😐';
        emotionEl.textContent = '校准中…';
        emotionEl.style.color = '#B4B4B4';
    } else {
        document.getElementById('status-emotion-icon').textContent = emotionIcons[d.emotion_name] || '😐';
        emotionEl.textContent = emotionTranslations[d.emotion_name] || '--';
        emotionEl.style.color = emotionColors[d.emotion_name] || '#B4B4B4';
    }

    // 更新条形图
    if (d.scores) {
        for (const [name, val] of Object.entries(d.scores)) {
            const bar = document.getElementById('bar-' + name);
            if (bar) bar.style.width = (val * 100).toFixed(0) + '%';
        }
    }

    renderCues(d);

    // 更新底层参数面板
    if (d.metrics) {
        document.getElementById('m-eye').textContent = (d.metrics.eye_closed || 0).toFixed(2);
        document.getElementById('m-jaw').textContent = (d.metrics.jaw_open || 0).toFixed(2);
    }
    document.getElementById('m-blink').textContent = d.blink_rate ?? '--';
    document.getElementById('m-fps').textContent =
        `${(d.face_fps || 0).toFixed(1)} / ${(d.pose_fps || 0).toFixed(1)}`;
    document.getElementById('fps').textContent = '帧率: ' + (d.fps || 0).toFixed(1);
}

// 表情线索：顺序与后端 CUE_KEYS 一致
const cueLabels = [
    ['smile', '微笑（正向）'],
    ['frown', '嘴角下垂'],
    ['brow_down', '皱眉'],
    ['brow_up', '眉心上扬'],
    ['lower_lip', '下唇下压'],
];
const CUE_ENTER = 0.5;   // 与后端 Config.EMOTION_ENTER 一致：轨道中线 = 判定阈值

function renderCues(d) {
    const list = document.getElementById('feature-list');
    if (!d.cues) return;

    if (list.childElementCount === 0) {  // 第一次收到数据时生成行
        for (const [key, label] of cueLabels) {
            list.insertAdjacentHTML('beforeend',
                `<div class="feature-row">
                    <span class="f-name">${label}</span>
                    <div class="f-track"><div class="f-fill" id="f-${key}-fill"></div><div class="f-mark"></div></div>
                    <span class="f-val" id="f-${key}-val">--</span>
                 </div>`);
        }
    }
    for (const [key] of cueLabels) {
        const v = d.cues[key] ?? 0;
        const fill = document.getElementById(`f-${key}-fill`);
        // 分数 0 ~ 1 映射到整条轨道，中线是判定阈值 0.5；超过阈值变橙色
        fill.style.width = (Math.min(Math.max(v, 0), 1) * 100).toFixed(0) + '%';
        fill.style.background = v >= CUE_ENTER ? '#FFA000' : '';
        document.getElementById(`f-${key}-val`).textContent = v.toFixed(2);
    }
}

// 不良姿态：名称、提醒文字（与后端 POSTURE_TYPES 一致）
const postureLabels = {
    tilt: '低头',
    shoulder_tilt: '歪肩',
    lean_forward: '前倾',
    lean_back: '后仰',
};
const postureTips = {
    tilt: '请抬起头，保持颈部自然伸直',
    shoulder_tilt: '请调整坐姿，让双肩保持水平',
    lean_forward: '请往后坐，拉开与屏幕的距离',
    lean_back: '请坐直，不要靠后仰或滑坐',
};
const postureWarnings = Object.fromEntries(Object.keys(postureLabels).map(t =>
    [`posture:${t}`, ['🧍', `${postureLabels[t]}提醒`, () => postureTips[t]]]));

const warningTexts = {
    ...postureWarnings,
    'sedentary': ['🪑', '久坐提醒', (h) => `已连续坐了 ${toMinutes(h.sedentary.current_time)} 分钟，请起身活动，或双手缓慢举过头顶舒展 3 秒`],
    'drink': ['💧', '该喝水了', (h) => `距离上次喝水已超过 ${Math.round(h.hydration.interval / 60)} 分钟`],
    'emotion': ['💭', '情绪关怀', (h) => `${h.emotion.reminder_text || '建议稍作休息'}（最近 30 分钟负向占比 ${Math.round((h.emotion.window_ratio || 0) * 100)}%）`],
};
let dismissedWarning = null;

function toMinutes(seconds) {
    return Math.floor(seconds / 60);
}

function updateHealthUI(h) {
    if (!h || !h.posture) return;

    // 久坐、喝水
    document.getElementById('h-sedentary').textContent = toMinutes(h.sedentary.current_time);
    document.getElementById('h-drink').textContent = h.hydration.last_drink_ago >= 999999 ? '--' : toMinutes(h.hydration.last_drink_ago);
    document.getElementById('h-cups').textContent = h.hydration.drinks_today;

    // 姿态：提醒（持续达到 POSTURE_BAD_MINUTES）> 不良姿态计时中 > 正常
    const warningType = h.posture.warning_type;
    const bad = h.posture.bad_seconds || {};
    let postureText = '正常';
    let postureColor = '#4CAF50';
    if (warningType) {
        postureText = `${postureLabels[warningType]}过久`;
        postureColor = '#FF6B6B';
    } else if (Object.keys(bad).length) {
        // 还没到提醒时长：显示持续时间最长的那种不良姿态
        const [t, sec] = Object.entries(bad).sort((a, b) => b[1] - a[1])[0];
        postureText = `${postureLabels[t]} ${sec < 60 ? sec + ' 秒' : toMinutes(sec) + ' 分钟'}`;
        postureColor = '#FFA000';
    }
    document.getElementById('status-posture-icon').textContent = warningType ? '⚠️' : '🧘';
    for (const id of ['status-posture', 'p-posture-status']) {
        const el = document.getElementById(id);
        el.textContent = postureText;
        el.style.color = postureColor;
    }
    // 坐直基线没取到时（校准那一刻双肩不在画面里），歪肩/前倾/后仰不会判断，要明确告诉用户
    const baseReady = h.posture.baseline_ready;
    const hint = document.getElementById('posture-base-hint');
    hint.textContent = baseReady
        ? '坐直基线：已取得（点「重新校准」可更新）'
        : '坐直基线：未取得，请坐直并让双肩入镜；歪肩 / 前倾 / 后仰暂不判断';
    hint.style.color = baseReady ? '' : '#FFA000';
    renderPostureMetrics(h.posture.metrics || {});

    showBanner(h);
}

// 四种姿态各自的偏离量：条形长度 = 偏离量 / 阈值，中间竖线 = 阈值，超过变橙色
function formatPostureValue(m) {
    if (m.unit === 'deg') return `${m.value >= 0 ? '+' : ''}${m.value.toFixed(1)}° / ${m.threshold}°`;
    if (m.unit === 'pct') return `${Math.round(m.value * 100)}% / ${Math.round(m.threshold * 100)}%`;
    return `${m.value.toFixed(2)} / ${m.threshold}`;
}

function renderPostureMetrics(metrics) {
    const list = document.getElementById('posture-list');
    list.innerHTML = Object.keys(postureLabels).map(t => {
        const m = metrics[t];
        const name = postureLabels[t] + (m && m.source === 'neck' ? '（颈部比）' : '');
        if (!m) {
            return `<div class="feature-row"><span class="f-name">${name}</span>` +
                `<div class="f-track"><div class="f-mark"></div></div><span class="f-val">--</span></div>`;
        }
        const width = Math.max(0, Math.min(m.severity, 2)) * 50;
        const color = m.severity >= 1 ? '#FFA000' : '#008184';
        return `<div class="feature-row"><span class="f-name">${name}</span>` +
            `<div class="f-track"><div class="f-fill" style="width:${width}%;background:${color}"></div><div class="f-mark"></div></div>` +
            `<span class="f-val">${formatPostureValue(m)}</span></div>`;
    }).join('');
}

// 统一提醒条：只显示后端判定的最高优先级提醒；关闭后同一提醒不再弹出
function showBanner(h) {
    const banner = document.getElementById('emotion-warning-banner');
    if (!remindEnabled) {
        banner.style.display = 'none';
        pipWarning = null;
        return;
    }
    const key = h.primary_warning;
    if (!key) {
        dismissedWarning = null;
    }
    if (!key || key === dismissedWarning) {
        banner.style.display = 'none';
        pipWarning = null;
        return;
    }
    const [icon, title, message] = warningTexts[key];
    const text = message(h);
    document.getElementById('banner-icon').textContent = icon;
    document.getElementById('banner-title').textContent = title;
    document.getElementById('banner-msg').textContent = text;
    banner.dataset.key = key;
    banner.style.display = 'block';
    pipWarning = `${title}：${text}`;   // 画布上不用 emoji 图标，字体显示不稳定
}

function dismissBanner() {
    const banner = document.getElementById('emotion-warning-banner');
    dismissedWarning = banner.dataset.key || null;
    banner.style.display = 'none';
    pipWarning = null;
}

// 按钮：通过 Socket.IO 事件触发后端动作，结果由 action_result 事件带回提示文字
function emitAction(event, payload) {
    if (!socket.connected) {
        showToast('未连接到服务');
        return;
    }
    socket.emit(event, payload || {});
}

function showToast(text) {
    pipToast = { text, until: Date.now() + 2500 };
    const toast = document.getElementById('toast');
    toast.textContent = text;
    toast.classList.add('show');
    clearTimeout(showToast.timer);
    showToast.timer = setTimeout(() => toast.classList.remove('show'), 2500);
}

// 小窗里看不到主页面的提醒条和 toast，所以把它们的文字同步到这里，叠加画在小窗画面底部
let pipWarning = null;   // 当前显示中的提醒条文字（久坐 / 喝水 / 姿态 / 情绪），没有提醒时为 null
let pipToast = null;     // 临时提示（识别到喝水、起身等），{ text, until }

// 提醒开关（默认开，保存在浏览器）
let remindEnabled = localStorage.getItem('remindEnabled') !== '0';
function setRemindEnabled(on) {
    remindEnabled = on;
    const cb = document.getElementById('toggle-remind');
    if (cb) cb.checked = on;
    localStorage.setItem('remindEnabled', on ? '1' : '0');
    if (!on) {
        document.getElementById('emotion-warning-banner').style.display = 'none';
        pipWarning = null;
    }
}
document.getElementById('toggle-remind').addEventListener('change', e => setRemindEnabled(e.target.checked));
setRemindEnabled(remindEnabled);

function drawPipOverlay(ctx, w, h) {
    const lines = [];
    if (pipWarning) lines.push({ text: pipWarning, color: '#FFD180' });
    if (pipToast && Date.now() < pipToast.until) lines.push({ text: pipToast.text, color: '#FFFFFF' });
    if (!lines.length) return;

    const fs = Math.max(14, Math.round(h / 16));
    const barH = fs + 12;
    ctx.font = `600 ${fs}px "PingFang SC", "Microsoft YaHei", sans-serif`;
    ctx.textBaseline = 'middle';
    lines.forEach((ln, i) => {
        const y = h - (lines.length - i) * barH;
        ctx.fillStyle = 'rgba(0, 0, 0, 0.6)';
        ctx.fillRect(0, y, w, barH);
        ctx.fillStyle = ln.color;
        ctx.fillText(ln.text, 10, y + barH / 2, w - 20);   // maxWidth：超长时压缩，不溢出画面
    });
}

// 画中画功能
async function togglePiP() {
    const videoImg = document.getElementById('video');

    if (!document.pictureInPictureEnabled) {
        alert('您的浏览器不支持画中画功能');
        return;
    }

    if (!videoImg.naturalWidth || !videoImg.naturalHeight) {
        alert('视频流尚未加载，请稍后再试');
        return;
    }

    try {
        if (document.pictureInPictureElement) {
            await document.exitPictureInPicture();
            return;
        }

        // 创建一个 canvas 来显示视频流
        const canvas = document.createElement('canvas');
        canvas.width = videoImg.naturalWidth || 640;
        canvas.height = videoImg.naturalHeight || 480;

        const ctx = canvas.getContext('2d');
        ctx.drawImage(videoImg, 0, 0, canvas.width, canvas.height);

        // 创建一个 video 元素用于画中画
        const video = document.createElement('video');
        video.srcObject = canvas.captureStream(30);
        video.muted = true;

        // 定时更新 canvas
        let animationId = null;
        const updateCanvas = () => {
            if (document.pictureInPictureElement === video) {
                ctx.drawImage(videoImg, 0, 0, canvas.width, canvas.height);
                drawPipOverlay(ctx, canvas.width, canvas.height);
                animationId = requestAnimationFrame(updateCanvas);
            }
        };

        await video.play();
        await video.requestPictureInPicture();

        updateCanvas();

        // 监听画中画关闭事件
        video.addEventListener('leavepictureinpicture', () => {
            if (animationId) {
                cancelAnimationFrame(animationId);
            }
            video.srcObject = null;
        });

    } catch (error) {
        alert('无法进入画中画模式: ' + error.message);
    }
}

// ================= 机器人控制（电机大脑 + HAOS）=================
const R = { a1: 90, a2: 90, arm: 0, a1st: 10, a2st: 10, spd: 30, armst: 2, g4rpm: 300, thr: 100, ms: 500 };
const clampR = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
function robotSend(cmd) {
    if (!socket.connected) { showToast('未连接，命令未发送'); return; }
    socket.emit('robot_cmd', { cmd });
}
// 人脸追踪开关（桌面 ft-toggle + 手机 m-ft 共用状态；默认开，robot_state 到达后以服务端为准）
let ftOn = true;
function ftSet(on) {
    ftOn = !!on;
    const b = document.getElementById('ft-toggle');
    if (b) { b.textContent = '人脸追踪: ' + (ftOn ? '开' : '关'); b.classList.toggle('go', ftOn); }
    const mb = document.getElementById('m-ft');
    if (mb) mb.classList.toggle('go', ftOn);
}
function ftToggle() {
    ftSet(!ftOn);
    if (!socket.connected) { showToast('未连接，开关未下发'); return; }
    socket.emit('face_track', { on: ftOn });
}
// CH1 左右方向标定（默认 +1 = 2026-12-08 实机标定值）：追反了点「左右反向」翻转，重启保留
let ftDir = 1;
function ftDirSet(d) {
    ftDir = (d === 1 ? 1 : -1);
    const b = document.getElementById('ft-dir');
    if (b) b.textContent = '左右反向: ' + (ftDir === 1 ? '开' : '关');
}
function ftDirToggle() {
    const nd = -ftDir;
    ftDirSet(nd);
    if (!socket.connected) { showToast('未连接，方向未下发'); return; }
    socket.emit('track_dir1', { dir: nd });
}
// CH2 上下方向 ±1（默认 +1）+ A2 中心角（默认 45，±5 调）
let ftDir2 = 1;
function ftDir2Set(d) {
    ftDir2 = (d === -1 ? -1 : 1);
    const b = document.getElementById('ft-dir2');
    if (b) b.textContent = '上下反向: ' + (ftDir2 === -1 ? '开' : '关');
}
function ftDir2Toggle() {
    const nd = -ftDir2;
    ftDir2Set(nd);
    if (!socket.connected) { showToast('未连接，方向未下发'); return; }
    socket.emit('track_dir2', { dir: nd });
}
let ftc2 = 45;
function ftc2Set(v) {
    ftc2 = Math.max(0, Math.min(150, v | 0));
    document.getElementById('ftc2-v').value = ftc2;
    if (!socket.connected) { showToast('未连接，A2中心未下发'); return; }
    socket.emit('track_center2', { value: ftc2 });
}
function selectRobotPart(k) {
    document.querySelectorAll('.robot-tab').forEach(t => t.classList.toggle('on', t.dataset.rp === k));
    document.querySelectorAll('.robot-panel').forEach(p => p.classList.toggle('on', p.id === 'rp-' + k));
}
document.querySelectorAll('.robot-tab').forEach(t =>
    t.addEventListener('click', () => selectRobotPart(t.dataset.rp)));
// 点按 = 一次，按住 = 320ms 连动
function holdR(el, fn) {
    let iv = null;
    el.addEventListener('pointerdown', e => { e.preventDefault(); fn(); iv = setInterval(fn, 320); });
    ['pointerup', 'pointercancel', 'pointerleave'].forEach(ev =>
        el.addEventListener(ev, () => { if (iv) { clearInterval(iv); iv = null; } }));
}
function tapR(el, fn) {
    el.addEventListener('pointerdown', e => { e.preventDefault(); fn(); });
}
// 底盘
document.querySelectorAll('#rp-chassis .robot-btns button[data-cmd]').forEach(b =>
    tapR(b, () => robotSend(b.dataset.cmd + ' ' + R.ms)));
// 云台 / 大臂
holdR(document.getElementById('a1-l'), () => { R.a1 = clampR(R.a1 - R.a1st, 0, 180); document.getElementById('a1-v').value = R.a1; robotSend(`A 1 ${R.a1} ${R.spd}`); });
holdR(document.getElementById('a1-r'), () => { R.a1 = clampR(R.a1 + R.a1st, 0, 180); document.getElementById('a1-v').value = R.a1; robotSend(`A 1 ${R.a1} ${R.spd}`); });
holdR(document.getElementById('a2-u'), () => { R.a2 = clampR(R.a2 - R.a2st, 0, 180); document.getElementById('a2-v').value = R.a2; robotSend(`A 2 ${R.a2} ${R.spd}`); });
holdR(document.getElementById('a2-d'), () => { R.a2 = clampR(R.a2 + R.a2st, 0, 180); document.getElementById('a2-v').value = R.a2; robotSend(`A 2 ${R.a2} ${R.spd}`); });
holdR(document.getElementById('arm-u'), () => { R.arm = clampR(R.arm - R.armst, -90, 90); document.getElementById('arm-v').textContent = R.arm; robotSend(`R 3 -${R.armst} ${R.spd}`); });
holdR(document.getElementById('arm-d'), () => { R.arm = clampR(R.arm + R.armst, -90, 90); document.getElementById('arm-v').textContent = R.arm; robotSend(`R 3 ${R.armst} ${R.spd}`); });
tapR(document.getElementById('arm-s'), () => { robotSend('S 3'); R.arm = 0; document.getElementById('arm-v').textContent = 0; });
// 小臂 G474（实测协议：O 开环 / S 速环 / T 位环 / I 流环 / OFF 停 / CLR 清故障；J = 主固件透传前缀）
const G4 = { o: 10, s: 100, t: 90, i: 0.01 };
const clampG4 = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
const g4Adj = (idBase, k, delta, lo, hi, isFloat) => {
    const val = document.getElementById(idBase + '-v');
    const show = () => { val.value = isFloat ? G4[k].toFixed(2) : G4[k]; };
    tapR(document.getElementById(idBase + '-m'), () => { G4[k] = clampG4(G4[k] - delta, lo, hi); show(); });
    tapR(document.getElementById(idBase + '-p'), () => { G4[k] = clampG4(G4[k] + delta, lo, hi); show(); });
};
g4Adj('g4o', 'o', 10, 0, 1000, false);   // 开环 rpm
g4Adj('g4s', 's', 10, 0, 1000, false);   // 速度闭环 rpm
g4Adj('g4t', 't', 5, 0, 180, false);     // 位置闭环 °（T 0 = 回零, 5° 步进）
g4Adj('g4i', 'i', 0.01, 0.001, 1.0, true);  // 电流闭环 A（0.01 = 10mA）
tapR(document.getElementById('g4o-go'), () => robotSend(`JO 1 ${G4.o}`));
tapR(document.getElementById('g4-stop'), () => robotSend('JOFF'));
tapR(document.getElementById('g4s-go'), () => robotSend(`JS ${G4.s}`));
tapR(document.getElementById('g4-clr'), () => robotSend('JCLR'));
tapR(document.getElementById('g4t-go'), () => robotSend(`JT ${G4.t}`));
tapR(document.getElementById('g4-q'), () => robotSend('J'));
tapR(document.getElementById('g4i-go'), () => robotSend(`JI ${G4.i.toFixed(2)}`));
// G474 原始命令（自动补 J 透传前缀, 回车/点按发送）+ 串口日志显示
const g4jIn = document.getElementById('g4j-v');
const g4log = document.getElementById('g4-log');
function g4jSend() {
    let v = g4jIn.value.trim();
    if (!v) return;
    if (!/^J/i.test(v)) v = 'J' + v;   // 固件 J 前缀 = 原样透传给 G474 串口
    g4log.textContent += '> ' + v + '\n';
    robotSend(v);
    g4jIn.value = '';
    g4log.scrollTop = g4log.scrollHeight;
}
tapR(document.getElementById('g4j-go'), g4jSend);
g4jIn.addEventListener('keydown', e => { if (e.key === 'Enter') { e.preventDefault(); g4jSend(); } });
tapR(document.getElementById('g4log-clear'), () => { g4log.textContent = ''; });
// robot.py 每行串口输出都 emit robot_log（含 G474 应答 / state= 状态行）
socket.on('robot_log', d => {
    g4log.textContent += (d.line || '') + '\n';
    const lines = g4log.textContent.split('\n');
    if (lines.length > 80) g4log.textContent = lines.slice(-60).join('\n');
    g4log.scrollTop = g4log.scrollHeight;
});
// 超声波
tapR(document.getElementById('thr-m'), () => { R.thr = clampR(R.thr - 10, 10, 2000); document.getElementById('thr-v').value = R.thr; robotSend('U ' + R.thr); });
tapR(document.getElementById('thr-p'), () => { R.thr = clampR(R.thr + 10, 10, 2000); document.getElementById('thr-v').value = R.thr; robotSend('U ' + R.thr); });
tapR(document.getElementById('ft-toggle'), ftToggle);
tapR(document.getElementById('m-ft'), ftToggle);
tapR(document.getElementById('ft-dir'), ftDirToggle);
tapR(document.getElementById('ft-dir2'), ftDir2Toggle);
tapR(document.getElementById('ftc2-m'), () => ftc2Set(ftc2 - 5));
tapR(document.getElementById('ftc2-p'), () => ftc2Set(ftc2 + 5));
// 超声波通道模式 (Y 4=中间4列 默认 / Y 8=全8列)
document.querySelectorAll('input[name="sen-ch"]').forEach(r =>
    r.addEventListener('change', () => robotSend('Y ' + r.value)));
// 步进 / 速度 / rpm / ms
const adj = (id, k, delta, lo, hi, cmdFn) => tapR(document.getElementById(id), () => {
    R[k] = clampR(R[k] + delta, lo, hi);
    document.getElementById(id.replace(/-m$/, '-v').replace(/-p$/, '-v')).value = R[k];
    if (cmdFn) cmdFn();
});
adj('ms-m', 'ms', -50, 100, 2000); adj('ms-p', 'ms', 50, 100, 2000);
adj('a1-step-m', 'a1st', -5, 5, 60); adj('a1-step-p', 'a1st', 5, 5, 60);
adj('a2-step-m', 'a2st', -5, 5, 60); adj('a2-step-p', 'a2st', 5, 5, 60);
adj('spd-m', 'spd', -5, 10, 100); adj('spd-p', 'spd', 5, 10, 100);
adj('arm-step-m', 'armst', -1, 1, 30); adj('arm-step-p', 'armst', 1, 1, 30);
// 键盘输入: 值框可直接键入范围内任意值, 回车/失焦自动钳位; 角度/阈值/G474 值回车后立即下发
function bindValueInput(id, get, set, lo, hi, onApply, digits) {
    const el = document.getElementById(id);
    el.addEventListener('change', () => {
        let v = parseFloat(el.value);
        if (isNaN(v)) { el.value = String(get()); return; }
        v = Math.max(lo, Math.min(hi, v));
        set(v);
        el.value = digits ? v.toFixed(digits) : String(Math.round(v * 1000) / 1000);
        if (onApply) onApply();
    });
}
bindValueInput('ms-v', () => R.ms, v => R.ms = v, 100, 2000);
bindValueInput('a1-step-v', () => R.a1st, v => R.a1st = v, 5, 60);
bindValueInput('a2-step-v', () => R.a2st, v => R.a2st = v, 5, 60);
bindValueInput('spd-v', () => R.spd, v => R.spd = v, 10, 100);
bindValueInput('arm-step-v', () => R.armst, v => R.armst = v, 1, 30);
bindValueInput('a1-v', () => R.a1, v => R.a1 = v, 0, 180, () => robotSend(`A 1 ${R.a1} ${R.spd}`));
bindValueInput('a2-v', () => R.a2, v => R.a2 = v, 0, 180, () => robotSend(`A 2 ${R.a2} ${R.spd}`));
bindValueInput('thr-v', () => R.thr, v => R.thr = v, 10, 2000, () => robotSend('U ' + R.thr));
bindValueInput('g4o-v', () => G4.o, v => G4.o = v, 0, 1000, () => robotSend(`JO 1 ${G4.o}`));
bindValueInput('g4s-v', () => G4.s, v => G4.s = v, 0, 1000, () => robotSend(`JS ${G4.s}`));
bindValueInput('g4t-v', () => G4.t, v => G4.t = v, 0, 180, () => robotSend(`JT ${G4.t}`));
bindValueInput('g4i-v', () => G4.i, v => G4.i = v, 0.001, 1.0, () => robotSend(`JI ${G4.i.toFixed(2)}`), 2);
// 急停
tapR(document.getElementById('btn-estop'), () => robotSend('S'));
// 底盘摇杆: 推动幅度 = 速度（当前档位内）, 松手 = 停（固件 500ms 自动停）—— PC 大 / 手机小 双实例
// 硬件: MX1508 3.3V 直驱 = 固定转速, 无调速脚 → 档位用【占空比】实现:
//   慢 = 25% 占空 / 中 = 50% / 快 = 100%（持续）, 推动幅度在档位内线性调占空比
//   固件 F <ms> 只控时长, 所以按 400ms 周期切发短脉冲 (< 500ms 自动停)
const JOY_DUTY = { slow: 0.25, mid: 0.50, fast: 1.00 };
const JOY_PERIOD = 400;   // 切发周期 ms
let joyLevel = 'mid';
function bindJoy(padId, knobId) {
    const pad = document.getElementById(padId);
    const knob = document.getElementById(knobId);
    const j = { x: 0, y: 0 };
    let dragging = false;
    function send() {
        const mag = Math.min(1, Math.hypot(j.x, j.y));
        if (mag < 0.25) return;
        const cmd = Math.abs(j.x) > Math.abs(j.y) ? (j.x > 0 ? 'E' : 'N') : (j.y < 0 ? 'F' : 'B');
        const duty = JOY_DUTY[joyLevel] * Math.max(0, (mag - 0.25) / 0.75);
        if (duty <= 0.02) return;
        const on = Date.now() % JOY_PERIOD < JOY_PERIOD * duty;   // 周期内"开"相位
        if (on) robotSend(cmd + ' ' + Math.min(300, Math.round(JOY_PERIOD * duty)));
    }
    function move(e) {
        const r = pad.getBoundingClientRect();
        let dx = e.clientX - (r.left + r.width / 2), dy = e.clientY - (r.top + r.height / 2);
        const m = r.width / 2 - 8;
        const d = Math.hypot(dx, dy);
        if (d > m) { dx = dx / d * m; dy = dy / d * m; }
        knob.style.transform = `translate(calc(-50% + ${dx}px), calc(-50% + ${dy}px))`;
        j.x = dx / m; j.y = dy / m;
        send();
    }
    pad.addEventListener('pointerdown', e => {
        dragging = true; pad.setPointerCapture(e.pointerId); lastCmd = ''; move(e);
    });
    pad.addEventListener('pointermove', e => { if (dragging) move(e); });
    ['pointerup', 'pointercancel'].forEach(ev => pad.addEventListener(ev, () => {
        dragging = false; knob.style.transform = 'translate(-50%, -50%)'; j.x = 0; j.y = 0;
    }));
    setInterval(send, 250);   // 按住保持: 固件 500ms 自动停, 需持续补发
}
bindJoy('joy-pad', 'joy-knob');
bindJoy('m-joy-pad', 'm-joy-knob');
// 速度档位 慢/中/快 (PC + 手机 共用, 摇杆推动幅度在档位内映射速度)
document.querySelectorAll('.jl-btn').forEach(b => b.addEventListener('click', () => {
    joyLevel = b.dataset.jl;
    document.querySelectorAll('.jl-btn').forEach(x => x.classList.toggle('on', x.dataset.jl === joyLevel));
}));
// 手机版右侧: 设备滑块 (云台/大臂/小臂) + 四向键, 每次最小步幅: 云台±5° 大臂±1° 小臂±10°
const mDev = { cur: 'a', g4ma: null };
function g4Step(deg) {
    const ma = (mDev.g4ma !== null && mDev.g4ma !== undefined) ? mDev.g4ma : G4.t;
    let tgt = ((ma + deg) % 360 + 360) % 360;
    G4.t = Math.round(tgt);
    document.getElementById('g4t-v').value = G4.t;
    robotSend('JT ' + G4.t);
}
const m4info = {
    a: { l: true, r: true, hint: '云台: ◀▶ A1 左右 ±5° · ▲▼ A2 上下 ±5°',
        fn: {
            l: () => { R.a1 = clampR(R.a1 - 5, 0, 180); document.getElementById('a1-v').value = R.a1; robotSend(`A 1 ${R.a1} ${R.spd}`); },
            r: () => { R.a1 = clampR(R.a1 + 5, 0, 180); document.getElementById('a1-v').value = R.a1; robotSend(`A 1 ${R.a1} ${R.spd}`); },
            u: () => { R.a2 = clampR(R.a2 - 5, 0, 180); document.getElementById('a2-v').value = R.a2; robotSend(`A 2 ${R.a2} ${R.spd}`); },
            d: () => { R.a2 = clampR(R.a2 + 5, 0, 180); document.getElementById('a2-v').value = R.a2; robotSend(`A 2 ${R.a2} ${R.spd}`); },
        } },
    arm: { l: false, r: false, hint: '大臂: ▲▼ 每次 ±1°',
        fn: {
            u: () => { R.arm = clampR(R.arm + 1, -90, 90); document.getElementById('arm-v').textContent = R.arm; robotSend('R 3 1 ' + R.spd); },
            d: () => { R.arm = clampR(R.arm - 1, -90, 90); document.getElementById('arm-v').textContent = R.arm; robotSend('R 3 -1 ' + R.spd); },
        } },
    g4: { l: false, r: false, hint: '小臂: ▲▼ 位环 当前角 ±10°',
        fn: { u: () => g4Step(10), d: () => g4Step(-10) } },
};
function m4Show() {
    const d = m4info[mDev.cur];
    // 单轴设备（大臂/小臂）：左右键保留占位但禁用（灰色），十字布局不变
    for (const [id, on] of [['m4-l', d.l], ['m4-r', d.r]]) {
        const el = document.getElementById(id);
        el.disabled = !on;
        el.classList.toggle('off', !on);
    }
    document.getElementById('m4-hint').textContent = d.hint;
    const i = ['a', 'arm', 'g4'].indexOf(mDev.cur);
    document.querySelector('#m-dev .m-dev-thumb').style.transform = `translateX(${i * 100}%)`;
}
document.querySelectorAll('#m-dev .m-dev-btn').forEach(b => b.addEventListener('click', () => {
    mDev.cur = b.dataset.dev;
    document.querySelectorAll('#m-dev .m-dev-btn').forEach(x => x.classList.toggle('on', x.dataset.dev === mDev.cur));
    m4Show();
}));
[['m4-l', 'l'], ['m4-u', 'u'], ['m4-d', 'd'], ['m4-r', 'r']].forEach(([id, k]) =>
    tapR(document.getElementById(id), () => { const d = m4info[mDev.cur]; if (d.fn[k]) d.fn[k](); }));
m4Show();
/* ---------- 提醒阈值 (分钟): 久坐 / 喝水间隔 / 离开重置, 即时生效 ---------- */
const TH = { sed: 45, dri: 30, awy: 1 };
const thSyncUI = () => {
    for (const [id, k] of [['sed-v', 'sed'], ['dri-v', 'dri'], ['awy-v', 'awy'], ['m-sed-v', 'sed'], ['m-dri-v', 'dri']]) {
        const el = document.getElementById(id);
        if (!el) continue;
        if (el.tagName === 'INPUT') el.value = TH[k]; else el.textContent = TH[k];
    }
};
const thSend = () => emitAction('config_update', { sedentary_min: TH.sed, drink_min: TH.dri, away_min: TH.awy });
const thAdj = (id, k, delta, lo, hi) => tapR(document.getElementById(id), () => {
    TH[k] = Math.max(lo, Math.min(hi, TH[k] + delta));
    thSyncUI(); thSend();
});
thAdj('sed-m', 'sed', -5, 5, 240); thAdj('sed-p', 'sed', 5, 5, 240);
thAdj('dri-m', 'dri', -5, 5, 240); thAdj('dri-p', 'dri', 5, 5, 240);
thAdj('awy-m', 'awy', -1, 1, 120); thAdj('awy-p', 'awy', 1, 1, 120);
thAdj('m-sed-m', 'sed', -5, 5, 240); thAdj('m-sed-p', 'sed', 5, 5, 240);
thAdj('m-dri-m', 'dri', -5, 5, 240); thAdj('m-dri-p', 'dri', 5, 5, 240);
bindValueInput('sed-v', () => TH.sed, v => TH.sed = v, 5, 240, thSend);
bindValueInput('dri-v', () => TH.dri, v => TH.dri = v, 5, 240, thSend);
bindValueInput('awy-v', () => TH.awy, v => TH.awy = v, 1, 120, thSend);
socket.on('config_values', (d) => {
    if (!d) return;
    if (d.sedentary_min) TH.sed = d.sedentary_min;
    if (d.drink_min) TH.dri = d.drink_min;
    if (d.away_min) TH.awy = d.away_min;
    thSyncUI();
});
// 手机版急停
tapR(document.getElementById('m-estop'), () => robotSend('S'));
// 全动作：各机构按顺序各动作一遍
const sleepR = ms => new Promise(r => setTimeout(r, ms));
let demoBusy = false;
async function demoRun() {
    if (demoBusy) return;
    if (!socket.connected) { showToast('未连接，无法执行'); return; }
    demoBusy = true;
    const btns = [document.getElementById('btn-demo'), document.getElementById('btn-demo-pc')];
    btns.forEach(b => b.disabled = true);
    showToast('🎬 自检开始：底盘→云台→大臂→小臂');
    const seq = [
        ['F ' + R.ms, 1000], ['S', 350],
        ['B ' + R.ms, 1000], ['S', 350],
        ['A 1 95 ' + R.spd, 800], ['A 1 90 ' + R.spd, 800],
        ['A 2 95 ' + R.spd, 800], ['A 2 90 ' + R.spd, 800],
        ['R 3 3 ' + R.spd, 950], ['R 3 -3 ' + R.spd, 950],
        ['JO 1 10', 1800], ['JOFF', 500], ['J', 500],
        ['S', 350],
    ];
    for (const [cmd, wait] of seq) { robotSend(cmd); await sleepR(wait); }
    showToast('🎬 自检完成');
    btns.forEach(b => b.disabled = false);
    demoBusy = false;
}
tapR(document.getElementById('btn-demo'), demoRun);
tapR(document.getElementById('btn-demo-pc'), demoRun);
// 手机版 / 电脑版 切换（默认手机版）
const btnView = document.getElementById('btn-view');
let curView = localStorage.getItem('hbot_view') || 'mobile';
function applyView() {
    document.body.classList.toggle('view-mobile', curView === 'mobile');
    document.body.classList.toggle('view-pc', curView === 'pc');
    btnView.textContent = curView === 'mobile' ? '🖥 电脑版' : '📱 手机版';
    routeVideo();
}
btnView.addEventListener('click', () => {
    curView = curView === 'mobile' ? 'pc' : 'mobile';
    localStorage.setItem('hbot_view', curView);
    applyView();
});
applyView();
// 显示详情 / 隐藏详情（默认收起；手机版摄像头窗口在详情内）
const btnDetails = document.getElementById('btn-details');
const detailsSection = document.getElementById('details-section');
btnDetails.addEventListener('click', () => {
    const open = detailsSection.classList.toggle('open');
    btnDetails.textContent = open ? '📋 隐藏详情' : '📋 显示详情';
    routeVideo();
});
// 摄像头源选择（USB / 网络推流）
const camUrlRow = document.getElementById('cam-url-row');
const camUsbRow = document.getElementById('cam-usb-row');
function syncCamRows() {
    const stream = document.querySelector('input[name="cam-src"]:checked').value === 'stream';
    camUrlRow.style.display = stream ? '' : 'none';
    camUsbRow.style.display = stream ? 'none' : '';
}
document.querySelectorAll('input[name="cam-src"]').forEach(r => r.addEventListener('change', syncCamRows));
syncCamRows();
document.getElementById('cam-apply').addEventListener('click', () => {
    const stream = document.querySelector('input[name="cam-src"]:checked').value === 'stream';
    const cfg = stream
        ? { source: 'stream', url: document.getElementById('cam-url').value.trim() }
        : { source: 'usb', index: parseInt(document.getElementById('cam-idx').value, 10) || 0 };
    socket.emit('camera_config', cfg);
    showToast('正在切换摄像头源…');
});
socket.on('camera_config', (d) => {
    const stream = d.source === 'stream';
    const rb = document.querySelector(`input[name="cam-src"][value="${stream ? 'stream' : 'usb'}"]`);
    if (rb) rb.checked = true;
    if (d.index !== undefined) document.getElementById('cam-idx').value = d.index;
    if (d.url) document.getElementById('cam-url').value = d.url;
    syncCamRows();
});
// 机器人状态（Python robot.py 每 5s + 每次解析推送）
socket.on('robot_state', (d) => {
    const link = document.getElementById('robot-link');
    link.textContent = d.serial ? (d.mqtt ? '机器人: 已连接' : '机器人: 已连接 (HAOS 未连)') : '机器人: 未连接';
    link.style.color = d.serial ? '#1b7a3d' : '#d32f2f';
    const dist = d.distance, blocked = !!d.blocked;
    const chipD = document.getElementById('chip-dist');
    if (chipD) {
        chipD.textContent = 'D ' + (dist === null || dist === undefined ? '--' : dist) + (blocked ? ' 被拦' : '') + (d.sen_mode ? '·' + d.sen_mode + 'ch' : '');
        chipD.classList.toggle('warn', blocked);
    }
    const chipThr = document.getElementById('chip-thr');
    if (chipThr) chipThr.textContent = '阈值 ' + d.threshold;
    const armStateTxt = d.arm_state === null || d.arm_state === undefined ? '--' : (['停止', '运行', '故障'][d.arm_state] ?? d.arm_state);
    const armAng = d.arm_ma !== null && d.arm_ma !== undefined ? d.arm_ma + '°' : '--';
    const armRpm = d.arm_rpm !== null && d.arm_rpm !== undefined ? d.arm_rpm : null;
    const chipArm = document.getElementById('chip-arm');
    if (chipArm) chipArm.textContent = '小臂 ' + armStateTxt + ' ' + armAng + (armRpm !== null ? ' ' + armRpm + 'rpm' : '');
    const g4s = document.getElementById('g4-state');
    g4s.textContent = armStateTxt;
    g4s.style.color = d.arm_state === 2 ? '#d32f2f' : (d.arm_state === 1 ? '#1b7a3d' : '');
    document.getElementById('g4-ang').textContent = d.arm_ma === null || d.arm_ma === undefined ? '--' : d.arm_ma;
    document.getElementById('g4-tgt').textContent = d.arm_tgt === null || d.arm_tgt === undefined ? '--' : d.arm_tgt;
    document.getElementById('g4-rpm').textContent = d.arm_rpm === null || d.arm_rpm === undefined ? '--' : d.arm_rpm;
    document.getElementById('g4-amp').textContent = d.arm_current === null || d.arm_current === undefined ? '--' : d.arm_current;
    if (d.arm_ma !== null && d.arm_ma !== undefined) mDev.g4ma = d.arm_ma;   // 小臂实际角 → 手机端 ±10° 基准
    // 超声波各通道 (4ch = c2-c5, 8ch = c0-c7)
    const chs = d.sen_channels;
    if (Array.isArray(chs) && chs.length) {
        const start = (8 - (d.sen_mode || 4)) / 2;
        document.getElementById('sen-ch').textContent =
            '各通道 c' + start + '-c' + (start + chs.length - 1) + ': ' + chs.join(', ');
    }
    const bd = document.getElementById('sen-dist');
    bd.textContent = dist === null || dist === undefined ? '--' : dist;
    bd.classList.toggle('warn', blocked);
    document.getElementById('sen-note').textContent =
        dist === null || dist === undefined ? '未检测到数据 (避障停用)'
        : (blocked ? `拦截中! < 阈值 ${d.threshold}` : `正常 (阈值 ${d.threshold})`);
    ftSet(d.face_track);   // 人脸追踪开关状态同步
    ftDirSet(d.track_dir1);
    ftDir2Set(d.track_dir2);
    if (d.track_center2 !== undefined && d.track_center2 !== null) {
        ftc2 = d.track_center2;
        document.getElementById('ftc2-v').value = ftc2;
    }
    const ftX = document.getElementById('ft-x');
    if (ftX) ftX.textContent = (d.face_x === null || d.face_x === undefined) ? '--' : d.face_x;
    const ftY = document.getElementById('ft-y');
    if (ftY) ftY.textContent = (d.face_y === null || d.face_y === undefined) ? '--' : d.face_y;
    const ftA = document.getElementById('ft-angle');
    if (ftA) ftA.textContent = (d.track_angle === null || d.track_angle === undefined) ? '--' : d.track_angle;
    const ftA2 = document.getElementById('ft-angle2');
    if (ftA2) ftA2.textContent = (d.track_angle2 === null || d.track_angle2 === undefined) ? '--' : d.track_angle2;
});
