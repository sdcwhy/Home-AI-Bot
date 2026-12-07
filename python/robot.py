"""机器人链路：AI 大脑 (QRB2210) <-> 电机大脑 (HOME_AI_BOT, STM32U585) + HAOS/MQTT。

- 脑间链路: 命令整行下发 (F 500 / A 1 90 30 / JS 300 / S ...)，每 2s 自动发 I 刷新状态
  默认走 arduino-router 的 MCU monitor 代理: TCP 127.0.0.1:7500 (直连 STM32U585 串口,
  已实测命中 HOME_AI_BOT 状态块)。可用 ROBOT_TCP_HOST/ROBOT_TCP_PORT 改。
- MQTT: HAOS 192.168.1.14:1883 (sdcwhy/cdcatest)
  订阅 homeai/cmd -> 写串口; 上行 homeai/log (全部行) + homeai/sensor/* (retained)
  + homeassistant 自动发现 (6 sensor + LWT homeai/status) — HAOS 侧零配置
- Socket.IO: 网页 robot_cmd 下发; 上行 robot_log / robot_state
- 人脸追踪: 网页 face_track 事件 / MQTT homeai/cmd 'FT 1'/'FT 0' 开 -> engine 自动转
  云台 CH1 保持人脸居中 (A 1 <角> 30); 上行 homeai/sensor/face_track (retained)
"""

import json
import re
import socket
import threading
import time

try:
    import paho.mqtt.client as pmqtt
except ImportError:
    pmqtt = None

# ---------------- 配置 ----------------
# 脑间链路 = arduino-router 的 MCU monitor 代理 (QRB2210 <-> STM32U585, /dev/ttyHS1 @115200)
# 按运行环境依次尝试: 宿主 127.0.0.1 / 容器内 docker 网关 172.17.0.1 / 板子 LAN IP
ROBOT_LINK_CANDIDATES = [
    ("127.0.0.1", 7500),
    ("172.17.0.1", 7500),
    ("192.168.1.30", 7500),
]
MQTT_BROKER = "192.168.1.14"
MQTT_PORT = 1883
MQTT_USER = "sdcwhy"
MQTT_PASS = "cdcatest"
BASE = "homeai"
DEV = {"identifiers": ["homeai-bot"], "name": "HOME_AI_BOT"}
I_POLL_SEC = 2.0
STATE_HB_SEC = 5.0


class RobotLink:
    def __init__(self, emit):
        self.emit = emit          # emit(event, data) -> 网页广播
        self.link = None          # socket 到 127.0.0.1:7500 (arduino-router monitor 代理)
        self.link_lock = threading.Lock()
        self.mqtt = None
        self.mqtt_ok = False
        self.state = {"distance": None, "threshold": 100, "blocked": False,
                      "sen_mode": 4, "sen_channels": None,
                      "arm_state": None, "arm_rpm": None, "arm_current": None,
                      "arm_ma": None, "arm_tgt": None, "arm_ref_rpm": None,
                      "arm_running": None,
                      "face_track": True, "face_x": None, "face_y": None,
                      "track_angle": None, "track_angle2": None, "track_dir1": 1,
                      "track_center2": 45, "track_dir2": 1}
        self._g474_last_seen = 0.0   # 最近一次收到 G474 状态行的时刻 (看门狗用)
        self._cmd_q = []          # 待发命令 (MQTT/网页来源统一走这里)
        self._cmd_q_lock = threading.Lock()

    # ---------------- 脑间链路 (TCP -> arduino-router monitor 代理) ----------------
    def _open_link(self):
        for host, port in ROBOT_LINK_CANDIDATES:
            try:
                s = socket.create_connection((host, port), timeout=5)
                s.settimeout(0.5)
                with self.link_lock:
                    self.link = s
                print(f"[robot] 脑间链路已连接 {host}:{port} (arduino-router MCU monitor 代理)", flush=True)
                return True
            except Exception:
                continue
        print(f"[robot] 脑间链路全部候选连接失败: {ROBOT_LINK_CANDIDATES}", flush=True)
        return False

    def _read_loop(self):
        buf = b""
        while True:
            with self.link_lock:
                s = self.link
            if s is None:
                time.sleep(2)
                if not self._open_link():
                    continue
                continue
            try:
                chunk = s.recv(4096)
            except socket.timeout:
                continue
            except Exception:
                print("[robot] 链路断开, 2s 后重连", flush=True)
                time.sleep(2)
                continue
            if not chunk:
                print("[robot] 链路对端关闭, 2s 后重连", flush=True)
                time.sleep(2)
                continue
            buf += chunk
            i = buf.find(b"\n")
            while i >= 0:
                text = buf[:i].decode("utf-8", "replace").strip()
                buf = buf[i + 1:]
                if text:
                    self._on_line(text)
                i = buf.find(b"\n")

    def _on_line(self, line):
        self.emit("robot_log", {"line": line})
        # 新格式: SEN0628: min=158 mode=4ch ch=158,200,180,255 阈值=100 (前进OK/被拦)
        m = re.search(r"SEN0628: min=(\d+) mode=(\d)ch ch=([\d,]+) 阈值=(\d+)", line)
        if m:
            self.state["distance"] = int(m.group(1))
            self.state["blocked"] = "前进被拦" in line
            self.state["sen_mode"] = int(m.group(2))
            self.state["sen_channels"] = [int(x) for x in m.group(3).split(",")]
            self.state["threshold"] = int(m.group(4))
            self._pub_state()
            return
        m = re.search(r"最小距离=(\d+)", line)
        if m:
            self.state["distance"] = int(m.group(1))
            self.state["blocked"] = "前进被拦" in line or "拦截" in line
            self._pub_state()
            return
        if "未检测到" in line:
            self.state["distance"] = None
            self.state["blocked"] = False
            self._pub_state()
            return
        m = re.search(r"拦截[:：]\s*最小距离\s*(\d+)\s*<\s*阈值\s*(\d+)", line)
        if m:
            self.state["distance"], self.state["threshold"], self.state["blocked"] = \
                int(m.group(1)), int(m.group(2)), True
            self._pub_state()
            return
        m = re.search(r"阈值=(\d+)", line)
        if m:
            self.state["threshold"] = int(m.group(1))
            self._pub_state()
            return
        # 主固件 I 块小臂行: state=0停止/1运行/2故障 flt=故障码 ma=实际角° tgt=目标角° spd=指令/实际 rpm irm=总电流mA(RMS)
        m = re.search(r"小臂G474: state=(\d+) flt=(\d+) ma=(-?\d+)° tgt=(-?\d+)° spd=(-?\d+)/(-?\d+) rpm irm=(-?\d+) mA", line)
        if m:
            running = (int(m.group(1)) == 1)
            self.state["arm_state"] = int(m.group(1))
            self.state["arm_running"] = running
            self.state["arm_ma"] = int(m.group(3))
            self.state["arm_tgt"] = int(m.group(4))
            self.state["arm_ref_rpm"] = int(m.group(5))
            self.state["arm_rpm"] = int(m.group(6))
            # 不运行时电流显示 0 (静止仍有几十 mA 底噪, 归零去干扰); 运行显示实际值 (mA)
            self.state["arm_current"] = int(m.group(7)) if running else 0
            self._g474_last_seen = time.time()
            self._pub_state()
            return

    def _pub_state(self):
        self.emit("robot_state", self.snapshot())
        s = self.state
        if self.mqtt is not None:
            if s["distance"] is None:
                self.mqtt.publish(f"{BASE}/sensor/distance", "none", retain=True)
            else:
                self.mqtt.publish(f"{BASE}/sensor/distance", str(s["distance"]), retain=True)
            self.mqtt.publish(f"{BASE}/sensor/threshold", str(s["threshold"]), retain=True)
            self.mqtt.publish(f"{BASE}/blocked", "1" if s["blocked"] else "0", retain=True)
            if s["arm_state"] is not None:
                self.mqtt.publish(f"{BASE}/sensor/arm_state", str(s["arm_state"]), retain=True)
            if s["arm_rpm"] is not None:
                self.mqtt.publish(f"{BASE}/sensor/arm_rpm", str(s["arm_rpm"]), retain=True)
            if s["arm_current"] is not None:
                self.mqtt.publish(f"{BASE}/sensor/arm_current", f"{s['arm_current'] / 1000:.3f}", retain=True)
            if s["arm_ma"] is not None:
                self.mqtt.publish(f"{BASE}/sensor/arm_angle", str(s["arm_ma"]), retain=True)

    def linked(self):
        with self.link_lock:
            return self.link is not None

    def g474_alive(self, timeout=8.0):
        """G474 状态行是否在 timeout 秒内到达过 (R 自动上报开着且链路通)"""
        return (time.time() - self._g474_last_seen) < timeout

    def send(self, cmd):
        """命令整行下发 (串口未连时进队列, 连上即发)"""
        cmd = cmd.strip()
        if not cmd:
            return False
        with self.link_lock:
            if self.link is not None:
                try:
                    self.link.sendall((cmd + "\n").encode())
                    self._tell(f"<< {cmd}")
                    return True
                except Exception as e:
                    print(f"[robot] 链路写失败: {e}", flush=True)
        with self._cmd_q_lock:
            self._cmd_q.append(cmd)
            self._cmd_q = self._cmd_q[-20:]
        self._tell(f"<< {cmd} (排队, 串口未连)")
        return False

    def set_face_track(self, on: bool) -> dict:
        """人脸追踪开关（WebUI face_track 事件 / MQTT homeai/cmd 'FT 1'/'FT 0'）。
        ON 时 engine 每检出人脸就把云台 CH1 转到人脸中心 (A 1 <角> 30 最慢速);
        OFF 时不发送任何云台命令 (云台停在原位)。"""
        on = bool(on)
        if self.state["face_track"] == on:
            return {"ok": True, "face_track": on, "unchanged": True}
        self.state["face_track"] = on
        print(f"[robot] 人脸追踪 {'开' if on else '关'}", flush=True)
        self.emit("robot_state", self.snapshot())
        if self.mqtt is not None:
            self.mqtt.publish(f"{BASE}/sensor/face_track", "1" if on else "0", retain=True)
        return {"ok": True, "face_track": on}

    def set_track_center2(self, value: int) -> dict:
        """CH2 正前方角度校准（UI「A2 中心」±5；retained homeai/sensor/track_center2，重启恢复）。
        人脸居中时云台转到该角度；调到人正对时摄像头平视即对。"""
        try:
            v = int(value)
        except (TypeError, ValueError):
            v = 45
        v = max(0, min(150, v))
        if self.state["track_center2"] == v:
            return {"ok": True, "track_center2": v, "unchanged": True}
        self.state["track_center2"] = v
        print(f"[robot] A2 中心角 = {v}", flush=True)
        self.emit("robot_state", self.snapshot())
        if self.mqtt is not None:
            self.mqtt.publish(f"{BASE}/sensor/track_center2", str(v), retain=True)
        return {"ok": True, "track_center2": v}

    def set_track_dir2(self, dir2: int) -> dict:
        """CH2 追踪方向 ±1（UI「上下反向」按钮；retained homeai/sensor/track_dir2，重启恢复）。"""
        try:
            d = int(dir2)
        except (TypeError, ValueError):
            d = 1
        d = d if d in (1, -1) else 1
        if self.state["track_dir2"] == d:
            return {"ok": True, "track_dir2": d, "unchanged": True}
        self.state["track_dir2"] = d
        print(f"[robot] CH2 追踪方向 = {d}", flush=True)
        self.emit("robot_state", self.snapshot())
        if self.mqtt is not None:
            self.mqtt.publish(f"{BASE}/sensor/track_dir2", str(d), retain=True)
        return {"ok": True, "track_dir2": d}

    def set_track_dir1(self, dir1: int) -> dict:
        """CH1 追踪方向标定 ±1（UI「左右反向」按钮；retained homeai/sensor/track_dir1，重启恢复）。默认 +1（2026-12-08 标定）。"""
        try:
            d = int(dir1)
        except (TypeError, ValueError):
            d = -1
        d = d if d in (1, -1) else -1
        if self.state["track_dir1"] == d:
            return {"ok": True, "track_dir1": d, "unchanged": True}
        self.state["track_dir1"] = d
        print(f"[robot] CH1 追踪方向 = {d}", flush=True)
        self.emit("robot_state", self.snapshot())
        if self.mqtt is not None:
            self.mqtt.publish(f"{BASE}/sensor/track_dir1", str(d), retain=True)
        return {"ok": True, "track_dir1": d}

    def pub_health_alert(self, health: dict) -> None:
        """健康提醒 -> MQTT homeai/sensor/health_alert (retained):
        0=无 1=久坐 2=喝水 3=情绪 4=姿态。PC 端桥接消费做 TTS 语音朗读。
        提醒消失时回 0 (PC 端只做上升沿触发, 不会重复读)。"""
        if self.mqtt is None:
            return
        pw = (health or {}).get("primary_warning")
        code = "0"
        if pw == "sedentary":
            code = "1"
        elif pw == "drink":
            code = "2"
        elif pw == "emotion":
            code = "3"
        elif isinstance(pw, str) and pw.startswith("posture"):
            code = "4"
        self.mqtt.publish(f"{BASE}/sensor/health_alert", code, retain=True)

    def _tell(self, line):
        self.emit("robot_log", {"line": line})
        if self.mqtt is not None:
            self.mqtt.publish(f"{BASE}/log", line)

    def _cmd_flush(self):
        with self._cmd_q_lock:
            q, self._cmd_q = self._cmd_q, []
        with self.link_lock:
            s = self.link
            if s is None or not q:
                return
            try:
                s.sendall(("\n".join(q) + "\n").encode())
            except Exception:
                pass

    # ---------------- 主循环 ----------------
    def run(self):
        threading.Thread(target=self._read_loop, daemon=True, name="robot-rx").start()
        threading.Thread(target=self._mqtt_loop, daemon=True, name="robot-mqtt").start()
        last_i = 0.0
        last_hb = 0.0
        while True:
            time.sleep(0.5)
            now = time.time()
            with self.link_lock:
                s = self.link
            if s is not None:
                if now - last_i >= I_POLL_SEC:
                    last_i = now
                    try:
                        s.sendall(b"I\n")
                    except Exception:
                        pass
            if now - last_hb >= STATE_HB_SEC:
                last_hb = now
                self.emit("robot_state", self.snapshot())
                if self.mqtt is not None:
                    self.mqtt.publish(f"{BASE}/status", "1", retain=True)
            self._cmd_flush()

    def snapshot(self):
        d = dict(self.state)
        d["serial"] = self.link is not None
        d["mqtt"] = self.mqtt_ok
        return d

    # ---------------- MQTT ----------------
    def _mqtt_loop(self):
        if pmqtt is None:
            print("[robot] 缺 paho-mqtt, MQTT 禁用 (pip3 install paho-mqtt)", flush=True)
            return
        c = pmqtt.Client(pmqtt.CallbackAPIVersion.VERSION2, client_id="homeai-mpu")
        c.username_pw_set(MQTT_USER, MQTT_PASS)
        c.on_connect = self._on_mqtt_connect
        c.on_message = self._on_mqtt_msg
        c.will_set(f"{BASE}/status", "0", retain=True)
        self.mqtt = c
        try:
            c.connect_async(MQTT_BROKER, MQTT_PORT, keepalive=60)
            c.loop_start()
        except Exception as e:
            print(f"[robot] MQTT 连接失败: {e} (后台自动重试)", flush=True)

    def _on_mqtt_connect(self, client, userdata, flags, rc, properties=None):
        self.mqtt_ok = True
        print(f"[robot] MQTT 已连接 {MQTT_BROKER}:{MQTT_PORT}", flush=True)
        client.subscribe(f"{BASE}/cmd")
        client.subscribe(f"{BASE}/sensor/track_dir1")   # 回读 retained 方向/中心角/追踪开关（用户最后设置优先于默认）
        client.subscribe(f"{BASE}/sensor/track_dir2")
        client.subscribe(f"{BASE}/sensor/track_center2")
        client.subscribe(f"{BASE}/sensor/face_track")
        client.publish(f"{BASE}/status", "1", retain=True)
        for kind, uid, name, topic, unit in (
            ("sensor", "homeai_distance", "HomeAI 最小距离", f"{BASE}/sensor/distance", "mm"),
            ("sensor", "homeai_threshold", "HomeAI 避障阈值", f"{BASE}/sensor/threshold", ""),
            ("binary_sensor", "homeai_blocked", "HomeAI 前进被拦", f"{BASE}/blocked", ""),
            ("sensor", "homeai_arm_state", "HomeAI 小臂 state", f"{BASE}/sensor/arm_state", ""),
            ("sensor", "homeai_arm_rpm", "HomeAI 小臂转速", f"{BASE}/sensor/arm_rpm", "rpm"),
            ("sensor", "homeai_arm_current", "HomeAI 小臂电流", f"{BASE}/sensor/arm_current", "A"),
            ("sensor", "homeai_arm_angle", "HomeAI 小臂角度", f"{BASE}/sensor/arm_angle", "°"),
            ("sensor", "homeai_health_alert", "HomeAI 健康提醒", f"{BASE}/sensor/health_alert", ""),
            ("binary_sensor", "homeai_face_track", "HomeAI 人脸追踪", f"{BASE}/sensor/face_track", ""),
        ):
            cfg = {"name": name, "state_topic": topic, "unique_id": uid, "device": DEV}
            if unit:
                cfg["unit_of_measurement"] = unit
            if kind == "binary_sensor":
                cfg["value_template"] = "{{ 1 if value in ('1','true','on') else 0 }}"
                cfg["payload_on"], cfg["payload_off"] = "1", "0"
            else:
                cfg["value_template"] = "{{ value if value and value != 'none' else '' }}"
            client.publish(f"homeassistant/{kind}/{uid}/config",
                           json.dumps(cfg, ensure_ascii=False), retain=True)

    def _on_mqtt_msg(self, client, userdata, msg):
        if msg.topic == f"{BASE}/sensor/face_track":   # 重启时 retained 值回读同步（用户最后设置）
            v = msg.payload.decode("utf-8", "replace").strip().lower()
            if v in ("1", "true", "on"):
                self.state["face_track"] = True
            elif v in ("0", "false", "off"):
                self.state["face_track"] = False
            else:
                return
            self.emit("robot_state", self.snapshot())
            return
        if msg.topic == f"{BASE}/sensor/track_dir1":   # 重启时 retained 值回读同步
            v = msg.payload.decode("utf-8", "replace").strip()
            if v in ("1", "-1"):
                self.state["track_dir1"] = int(v)
            return
        if msg.topic == f"{BASE}/sensor/track_dir2":
            v = msg.payload.decode("utf-8", "replace").strip()
            if v in ("1", "-1"):
                self.state["track_dir2"] = int(v)
            return
        if msg.topic == f"{BASE}/sensor/track_center2":
            v = msg.payload.decode("utf-8", "replace").strip()
            try:
                iv = int(v)
            except ValueError:
                return
            if 0 <= iv <= 150:
                self.state["track_center2"] = iv
            return
        if msg.topic == f"{BASE}/cmd":
            cmd = msg.payload.decode("utf-8", "replace").strip()
            if not cmd:
                return
            if cmd.upper() in ("FT 1", "FT 0"):   # 人脸追踪开关 (HA: homeai/cmd 发 FT 1 / FT 0)
                self.set_face_track(cmd.upper() == "FT 1")
                return
            print(f"[robot] HA -> {cmd!r}", flush=True)
            self.send(cmd)

    def handle_ui_cmd(self, data):
        """网页 robot_cmd 事件入口"""
        cmd = ""
        if isinstance(data, dict):
            cmd = str(data.get("cmd", ""))
        elif isinstance(data, str):
            cmd = data
        return {"ok": self.send(cmd), "cmd": cmd}
