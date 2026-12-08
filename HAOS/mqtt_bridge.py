#!/usr/bin/env python3
"""HOME_AI_BOT <-> HAOS/MQTT 桥接 (PC 上运行)

UNO Q 串口 (D0/D1 USB 适配器口) <-> MQTT broker (HAOS 192.168.1.14:1883)

下行 (HA -> 机器人):
  订阅 homeai/cmd  -> payload 整行写串口, 如 "F 500" / "A 1 90 30" / "JS 300" / "S" / "JP"
上行 (机器人 -> HA):
  homeai/log                所有串口 RX 行 (不保留)
  homeai/sensor/distance    超声波最小距离 (retained)
  homeai/sensor/threshold   避障阈值
  homeai/blocked            前进是否被拦 (0/1)
  homeai/sensor/arm_state   小臂 G474 state
  homeai/sensor/arm_rpm     小臂转速 (目标 rpm)
  homeai/sensor/arm_current 小臂电流 (A)
  homeai/status             在线=1 / 离线=0 (LWT, retained)
每 2 秒自动发 "I" 刷新状态行。

HA 自动发现控制实体 (无需 YAML):
  select  "HomeAI 命令"   下拉=按钮组, 选项 -> 安全命令 (最低速/最短时间/最小角度):
      forward=F 100  back=B 100  left=N 100  right=E 100  stop=S
      arm_start=JS 100 (最低速)  arm_stop=JP  arm_query=J
      (纯数字 payload -> U <值>, 来自阈值滑条)
  number  "HomeAI 阈值设定"  homeai/sensor/threshold 显示当前值, 设定发 "U <值>"

运行:
  python mqtt_bridge.py --port COMxx
  可选: --baud 115200 --broker 192.168.1.14 --mqtt-port 1883

语音报警 (2026-12-07):
  homeai/blocked 0->1          -> "超声波距离过近，前进被拦截，请注意。"
  homeai/sensor/health_alert   (板子健康提醒 1久坐/2喝水/3情绪/4姿态, 上升沿)
  TTS: 离线 SAPI 晓慧 (pyttsx3) 优先, 在线 edge-tts 晓晓兜底 -> mp3
  播放: DLNA/UPnP 推小爱音箱 192.168.1.4:9999 (音源 http://192.168.1.2:8890)
  限速: 同类 60s 不重复; 桥重启首条消息只记录不触发 (防读残留值)
"""
import argparse
import json
import re
import threading
import time

import serial
import paho.mqtt.client as pmqtt

# ---------------- 配置 (参考 serial-mqtt-webui.py) ----------------
BROKER = "192.168.1.14"
MQTT_PORT = 1883
MQTT_USER = "sdcwhy"
MQTT_PASS = "cdcatest"
BASE = "homeai"
DEV = {"identifiers": ["homeai-bot"], "name": "HOME_AI_BOT"}

# HA select 选项 -> 安全命令 (2026-12-07 铁律: 全部最低速 / 最短时间 / 最小角度, 防意外)
CMD_MAP = {
    "forward": "F 100",    # 底盘最短时间 100ms
    "back": "B 100",
    "left": "N 100",
    "right": "E 100",
    "stop": "S",           # 全停 (电机 + 舵机安全位 + 小臂)
    "arm_start": "JS 100", # 小臂最低速 100rpm (固件默认 300)
    "arm_stop": "JP",
    "arm_query": "J",
}

# ---------------- 语音报警 (2026-12-07): 事件 -> 离线 TTS (SAPI 晓慧, 在线 edge-tts 兜底) -> 小爱 UPnP ----------------
PC_HOST = "192.168.1.2"          # 本 PC, 音箱从这里拉音频
AUDIO_DIR = r"G:\tmp\audio"
AUDIO_PORT = 8890
SPEAKER_CTL = "http://192.168.1.4:9999/AVTransport/control"   # 小爱音箱-8638 (DLNA AVTransport)
SPEAKER_NS = "urn:schemas-upnp-org:service:AVTransport:1"
ALERT_COOLDOWN = 60.0            # 同类提醒 60s 内不重复读
HEALTH_ALERT_TEXT = {
    "1": "您已连续久坐，请起身活动一会儿。",
    "2": "该喝水了，喝口水放松一下。",
    "3": "检测到情绪异常，休息一下放松吧。",
    "4": "坐姿不太好，请调整一下姿势。",
}
_alert_ts = {}                   # {类别: 上次朗读时刻}
_alert_last = {}                 # {类别: 上次值 (None=未见, 首条只记录不触发)}
_alert_busy = threading.Lock()

mqtt = None
ser = None
ser_lock = threading.Lock()
state = {"distance": "none", "threshold": "100", "blocked": "0",
         "arm_state": "none", "arm_rpm": "0", "arm_current": "0.000"}


def pub(topic, payload, retain=False):
    if mqtt:
        mqtt.publish(f"{BASE}/{topic}", payload, retain=retain)


def on_connect(client, userdata, flags, rc, properties=None):
    print(f"[mqtt] 已连接 {BROKER}:{MQTT_PORT} rc={rc}")
    client.subscribe(f"{BASE}/cmd")
    client.subscribe(f"{BASE}/blocked")              # 前进被拦 -> TTS 朗读
    client.subscribe(f"{BASE}/sensor/health_alert")  # 久坐/喝水/情绪/姿态 -> TTS 朗读
    # LWT: 断线 -> 离线
    client.publish(f"{BASE}/status", "0", qos=1, retain=True)
    # 自动发现 (HA 无需手工建 sensor)
    def disc(kind, uid, name, topic, unit="", dev=DEV):
        cfg = {"name": name, "state_topic": topic, "unique_id": uid, "device": dev}
        if unit:
            cfg["unit_of_measurement"] = unit
        if kind == "binary_sensor":
            cfg["value_template"] = "{{ 1 if value in ('1','true','on') else 0 }}"
            cfg["payload_on"], cfg["payload_off"] = "1", "0"
        else:
            cfg["value_template"] = "{{ value if value and value != 'none' else '' }}"
        client.publish(f"homeassistant/{kind}/{uid}/config",
                       json.dumps(cfg, ensure_ascii=False), retain=True)
    disc("sensor", "homeai_distance", "HomeAI 最小距离", f"{BASE}/sensor/distance", "mm")
    disc("sensor", "homeai_threshold", "HomeAI 避障阈值", f"{BASE}/sensor/threshold")
    disc("binary_sensor", "homeai_blocked", "HomeAI 前进被拦", f"{BASE}/blocked")
    disc("sensor", "homeai_arm_state", "HomeAI 小臂 state", f"{BASE}/sensor/arm_state")
    disc("sensor", "homeai_arm_rpm", "HomeAI 小臂转速", f"{BASE}/sensor/arm_rpm", "rpm")
    disc("sensor", "homeai_arm_current", "HomeAI 小臂电流", f"{BASE}/sensor/arm_current", "A")
    # 控制实体: select (下拉按钮组) -> homeai/cmd, 选项名映射 CMD_MAP
    sel_cfg = {
        "name": "HomeAI 命令", "unique_id": "homeai_cmd", "device": DEV,
        "command_topic": f"{BASE}/cmd",
        "state_topic": f"{BASE}/sensor/cmd_state",
        "value_template": "{{ value if value else 'idle' }}",
        "options": ["idle"] + list(CMD_MAP.keys()),
        "icon": "mdi:remote",
    }
    client.publish(f"homeassistant/select/homeai_cmd/config",
                   json.dumps(sel_cfg, ensure_ascii=False), retain=True)
    # 控制实体: number (阈值滑条) -> homeai/cmd 发 "U <n>"
    num_cfg = {
        "name": "HomeAI 阈值设定", "unique_id": "homeai_threshold_set", "device": DEV,
        "command_topic": f"{BASE}/cmd",
        "state_topic": f"{BASE}/sensor/threshold",
        "value_template": "{{ value if value and value != 'none' else '' }}",
        "min": 0, "max": 10000, "step": 10,
        "unit_of_measurement": "mm", "icon": "mdi:arrow-left-right",
    }
    client.publish(f"homeassistant/number/homeai_threshold_set/config",
                   json.dumps(num_cfg, ensure_ascii=False), retain=True)
    pub("status", "1", retain=True)
    pub("sensor/cmd_state", "idle", retain=True)


def on_message(client, userdata, msg):
    if msg.topic == f"{BASE}/cmd":
        raw = msg.payload.decode("utf-8", "replace").strip()
        if not raw:
            return
        if raw == "idle":                        # select 复位, 不发串口
            pub("sensor/cmd_state", "idle", retain=True)
            return
        if raw in CMD_MAP:                       # select 选项 -> 安全命令
            cmd = CMD_MAP[raw]
            print(f"[cmd] HA select {raw!r} -> {cmd!r}")
            pub("sensor/cmd_state", "idle", retain=True)   # 发完回 idle
        elif re.fullmatch(r"\d+", raw):         # number 滑条 -> U <val>
            cmd = f"U {raw}"
            print(f"[cmd] HA 阈值滑条 -> {cmd!r}")
        else:                                    # 原始串口命令 (mosquitto_pub 等)
            cmd = raw
            print(f"[cmd] HA -> {cmd!r}")
        with ser_lock:
            ser.write((cmd + "\n").encode())
        pub("log", f"<< {cmd}")
    elif msg.topic == f"{BASE}/blocked":
        # 前进被拦 (0/1): 只在 0->1 上升沿朗读 (1->0 只记录状态)
        v = msg.payload.decode("utf-8", "replace").strip()
        if v == "1":
            _alert_rise("blocked", v, lambda: _alert_say("blocked", "超声波距离过近，前进被拦截，请注意。"))
        else:
            _alert_last["blocked"] = v
    elif msg.topic == f"{BASE}/sensor/health_alert":
        # 健康提醒 (板子上报): 值变化且非 0 时朗读
        code = msg.payload.decode("utf-8", "replace").strip()
        if code in HEALTH_ALERT_TEXT:
            _alert_rise("health_" + code, code,
                        lambda: _alert_say("health_" + code, HEALTH_ALERT_TEXT[code]))


def _alert_rise(category, value, fire):
    """类别值上升沿触发 (首条消息只记录不触发, 避免桥重启时读残留 retained 值)。"""
    first = category not in _alert_last
    changed = _alert_last.get(category) != value
    _alert_last[category] = value
    if not first and changed:
        fire()


def _alert_say(category, text):
    """限速 + 后台线程朗读 (TTS 合成 1-2s + 推送, 不阻塞 MQTT 回调)。"""
    now = time.time()
    if now - _alert_ts.get(category, 0) < ALERT_COOLDOWN:
        print(f"[tts] {category} 冷却中, 跳过")
        return
    _alert_ts[category] = now
    print(f"[tts] {category}: {text}")
    threading.Thread(target=_speak_thread, args=(category, text), daemon=True,
                     name="tts-speak").start()


def _speak_thread(category, text):
    if not _alert_busy.acquire(timeout=30):
        print("[tts] 上一条还在播, 跳过")
        return
    try:
        mp3 = _tts_mp3(text)
        if mp3:
            _upnp_play(mp3)
    except Exception as e:
        print(f"[tts] 朗读失败: {e}")
    finally:
        _alert_busy.release()


def _tts_mp3(text):
    """离线 SAPI (Huihui 晓慧) 优先, 失败兜底 edge-tts (在线晓晓); 返回 mp3 路径, 失败 None。"""
    import os
    import subprocess
    os.makedirs(AUDIO_DIR, exist_ok=True)
    wav = os.path.join(AUDIO_DIR, "alert.wav")
    mp3 = os.path.join(AUDIO_DIR, "alert.mp3")
    if os.path.exists(wav):
        os.remove(wav)
    try:
        import pyttsx3
        e = pyttsx3.init()
        e.setProperty("rate", 180)
        e.save_to_file(text, wav)
        e.runAndWait()
        if not (os.path.exists(wav) and os.path.getsize(wav) > 0):
            raise RuntimeError("SAPI 未产出音频")
    except Exception as ex:
        print(f"[tts] SAPI 失败 {ex}, 试 edge-tts (需联网)")
        try:
            import asyncio
            import edge_tts
            asyncio.run(edge_tts.Communicate(text, "zh-CN-XiaoxiaoNeural").save(mp3))
            return mp3
        except Exception as ex2:
            print(f"[tts] edge-tts 也失败: {ex2}")
            return None
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", wav,
                    "-ar", "16000", "-ac", "1", "-b:a", "64k", mp3],
                   check=False, timeout=30)
    return mp3 if os.path.exists(mp3) else None


def _upnp_soap(url, action, body):
    import urllib.request
    env = (f'<?xml version="1.0"?>'
           f'<SOAP-ENV:Envelope xmlns:SOAP-ENV="http://schemas.xmlsoap.org/soap/envelope/">'
           f'<SOAP-ENV:Body><u:{action} xmlns:u="{SPEAKER_NS}">{body}</u:{action}>'
           f'</SOAP-ENV:Body></SOAP-ENV:Envelope>')
    req = urllib.request.Request(url, data=env.encode(), headers={
        "Content-Type": 'text/xml; charset="utf-8"',
        "SOAPACTION": f'"{SPEAKER_NS}#{action}"'})
    return urllib.request.urlopen(req, timeout=10).status


def _upnp_play(mp3):
    """小爱音箱播放 mp3 (音箱从 PC :8890 拉取; 保持 :8890 音源服务常驻)。
    先 SetPlayMode NONE: 音箱默认 repeat-all 会循环, 报警只播一次。"""
    import os
    name = os.path.basename(mp3)
    try:
        _upnp_soap(SPEAKER_CTL, "Stop", "<InstanceID>0</InstanceID>")
        _upnp_soap(SPEAKER_CTL, "SetPlayMode",
                   "<InstanceID>0</InstanceID><NewPlayMode>NONE</NewPlayMode>")
    except Exception:
        pass
    uri = f"http://{PC_HOST}:{AUDIO_PORT}/{name}"
    _upnp_soap(SPEAKER_CTL, "SetAVTransportURI",
               f"<InstanceID>0</InstanceID><CurrentURI>{uri}</CurrentURI><CurrentURIMetaData></CurrentURIMetaData>")
    _upnp_soap(SPEAKER_CTL, "Play", "<InstanceID>0</InstanceID><Speed>1</Speed>")
    print(f"[tts] 已推音箱 {uri}")


def _audio_server():
    """常驻 HTTP :8890 服务 AUDIO_DIR, 供音箱拉取 TTS 音频。"""
    import functools
    import http.server
    import os
    os.makedirs(AUDIO_DIR, exist_ok=True)
    handler = functools.partial(http.server.SimpleHTTPRequestHandler, directory=AUDIO_DIR)
    try:
        srv = http.server.ThreadingHTTPServer(("0.0.0.0", AUDIO_PORT), handler)
    except OSError as e:
        print(f"[audio] :{AUDIO_PORT} 占用 {e}, 音箱无法拉取音频, 朗读将无声")
        return
    print(f"[audio] 音源服务 http://{PC_HOST}:{AUDIO_PORT} (dir={AUDIO_DIR})")
    srv.serve_forever()


def parse_line(line):
    """解析固件状态行 -> 更新 state 并发布"""
    m = re.search(r"最小距离=(\d+)", line)
    if m:
        state["distance"] = m.group(1)
        pub("sensor/distance", m.group(1), retain=True)
        if "前进被拦" not in line:
            if state["blocked"] != "0":
                state["blocked"] = "0"
                pub("blocked", "0", retain=True)
        return
    if "未检测到" in line:
        if state["distance"] != "none":
            state["distance"] = "none"
            pub("sensor/distance", "none", retain=True)
    if "前进被拦" in line:
        if state["blocked"] != "1":
            state["blocked"] = "1"
            pub("blocked", "1", retain=True)
    m = re.search(r"阈值=(\d+)", line)
    if m:
        state["threshold"] = m.group(1)
        pub("sensor/threshold", m.group(1), retain=True)
    m = re.search(r"小臂G474: state=(\d+) flt=(\d+) tgt=(\d+) rpm cur=(-?\d+)A cur=(\d+)\.(\d+)", line)
    if m:
        vals = (m.group(1), m.group(4), f"{m.group(5)}.{m.group(6)}")
        if vals != (state["arm_state"], state["arm_rpm"], state["arm_current"]):
            state["arm_state"], state["arm_rpm"], state["arm_current"] = vals
            pub("sensor/arm_state", vals[0], retain=True)
            pub("sensor/arm_rpm", vals[1], retain=True)
            pub("sensor/arm_current", vals[2], retain=True)
    if "=== HOME_AI_BOT" in line:
        print("[ok] 机器人固件 banner 已出现")


def serial_reader():
    global ser
    buf = b""
    while True:
        try:
            buf += ser.readline()
        except serial.SerialException:
            print("[ser] 串口断开, 5 秒后重连...")
            time.sleep(5)
            try:
                ser = serial.Serial(port=ser.port, baudrate=ser.baudrate, timeout=0.1)
            except Exception as e:
                print(f"[ser] 重连失败: {e}")
                time.sleep(5)
                continue
            continue
        i = buf.find(b"\n")
        while i >= 0:
            line = buf[:i].decode("utf-8", "replace").strip()
            buf = buf[i + 1:]
            if line:
                pub("log", line)
                parse_line(line)
            i = buf.find(b"\n")


def main():
    global mqtt, ser
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", required=True, help="UNO Q D0/D1 适配器的 COM 口, 如 COM32")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--broker", default=BROKER)
    ap.add_argument("--mqtt-port", type=int, default=MQTT_PORT)
    a = ap.parse_args()
    globals().update(BROKER=a.broker, MQTT_PORT=a.mqtt_port)

    ser = serial.Serial(port=a.port, baudrate=a.baud, timeout=0.1)
    print(f"[ser] {a.port} @{a.baud}")

    mqtt = pmqtt.Client(pmqtt.CallbackAPIVersion.VERSION2, client_id="homeai-bridge")
    mqtt.username_pw_set(MQTT_USER, MQTT_PASS)
    mqtt.on_connect = on_connect
    mqtt.on_message = on_message
    mqtt.connect_async(a.broker, a.mqtt_port, keepalive=60)
    mqtt.loop_start()

    t = threading.Thread(target=serial_reader, daemon=True)
    t.start()
    threading.Thread(target=_audio_server, daemon=True, name="audio").start()
    print("[run] 运行中 (Ctrl+C 退出)")
    last_i = 0
    try:
        while True:
            if time.time() - last_i >= 2.0:
                last_i = time.time()
                with ser_lock:
                    ser.write(b"I\n")
    except KeyboardInterrupt:
        pass
    finally:
        pub("status", "0", retain=True)
        try:
            mqtt.loop_stop()
            ser.close()
        except Exception:
            pass
        print("[exit] 已退出")


if __name__ == "__main__":
    main()
