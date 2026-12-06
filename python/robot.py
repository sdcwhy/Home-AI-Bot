"""机器人链路：AI 大脑 (QRB2210) <-> 电机大脑 (HOME_AI_BOT, STM32U585) + HAOS/MQTT。

- 串口: 命令整行下发 (F 500 / A 1 90 30 / JS 300 / S ...)，每 2s 自动发 I 刷新状态
  设备名: ROBOT_SERIAL 非空则直接用；为空则自动探测 (对每个 /dev/tty* 发 I,
  回 === HOME_AI_BOT / 最小距离 的那个就是, 同 tools/probe_link.py)
- MQTT: HAOS 192.168.1.14:1883 (sdcwhy/cdcatest)
  订阅 homeai/cmd -> 写串口; 上行 homeai/log (全部行) + homeai/sensor/* (retained)
  + homeassistant 自动发现 (6 sensor + LWT homeai/status) — HAOS 侧零配置
- Socket.IO: 网页 robot_cmd 下发; 上行 robot_log / robot_state
"""

import glob
import json
import re
import threading
import time

try:
    import serial
except ImportError:
    serial = None

try:
    import paho.mqtt.client as pmqtt
except ImportError:
    pmqtt = None

# ---------------- 配置 ----------------
ROBOT_SERIAL = ""            # 脑间链路设备名, 空 = 自动探测
ROBOT_BAUD = 115200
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
        self.ser = None
        self.ser_lock = threading.Lock()
        self.mqtt = None
        self.mqtt_ok = False
        self.state = {"distance": None, "threshold": 100, "blocked": False,
                      "arm_state": None, "arm_rpm": None, "arm_current": None}
        self._cmd_q = []          # 待发命令 (MQTT/网页来源统一走这里)
        self._cmd_q_lock = threading.Lock()

    # ---------------- 串口 ----------------
    def _candidates(self):
        out = []
        for p in glob.glob("/dev/tty*"):
            n = p.rsplit("/", 1)[-1]
            if n.startswith(("ttyS", "ttyACM", "ttyUSB", "ttyMSM")):
                out.append(p)
        return sorted(out)

    def detect_link(self):
        """I-ping 自动找脑间链路 (同 tools/probe_link.py)"""
        if serial is None:
            print("[robot] 缺 pyserial, 串口禁用 (pip3 install pyserial)")
            return None
        for port in self._candidates():
            try:
                s = serial.Serial(port, ROBOT_BAUD, timeout=1.0)
                time.sleep(0.3)
                try:
                    s.reset_input_buffer()
                except Exception:
                    pass
                s.write(b"I\r\n")
                time.sleep(0.8)
                rx = s.read(s.in_waiting)
                s.close()
                if b"HOME_AI_BOT" in rx or "距离".encode() in rx:
                    print(f"[robot] 脑间链路 = {port} (I 命中)", flush=True)
                    return port
            except Exception:
                pass
        print("[robot] 未找到脑间链路 (可先跑 tools/probe_link.py 排查)", flush=True)
        return None

    def _open_serial(self):
        port = ROBOT_SERIAL or self.detect_link()
        if not port or serial is None:
            return False
        try:
            s = serial.Serial(port, ROBOT_BAUD, timeout=0.5)
            with self.ser_lock:
                self.ser = s
            print(f"[robot] 串口已连接 {port} @{ROBOT_BAUD}", flush=True)
            return True
        except Exception as e:
            print(f"[robot] 串口打开失败 {port}: {e}", flush=True)
            return False

    def _read_loop(self):
        while True:
            with self.ser_lock:
                s = self.ser
            if s is None:
                time.sleep(2)
                if not self._open_serial():
                    continue
                continue
            try:
                line = s.readline()
            except Exception:
                print("[robot] 串口断开, 2s 后重连", flush=True)
                time.sleep(2)
                continue
            if not line:
                continue
            text = line.decode("utf-8", "replace").strip()
            if text:
                self._on_line(text)

    def _on_line(self, line):
        self.emit("robot_log", {"line": line})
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
        m = re.search(r"小臂G474: state=(\d+) flt=(\d+) tgt=(\d+) rpm cur=(-?\d+)A cur=(\d+)", line)
        if m:
            self.state["arm_state"] = int(m.group(1))
            self.state["arm_rpm"] = int(m.group(3))
            self.state["arm_current"] = float(m.group(4))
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
                self.mqtt.publish(f"{BASE}/sensor/arm_current", str(s["arm_current"]), retain=True)

    def send(self, cmd):
        """命令整行下发 (串口未连时进队列, 连上即发)"""
        cmd = cmd.strip()
        if not cmd:
            return False
        with self.ser_lock:
            if self.ser is not None:
                try:
                    self.ser.write((cmd + "\n").encode())
                    self._tell(f"<< {cmd}")
                    return True
                except Exception as e:
                    print(f"[robot] 串口写失败: {e}", flush=True)
        with self._cmd_q_lock:
            self._cmd_q.append(cmd)
            self._cmd_q = self._cmd_q[-20:]
        self._tell(f"<< {cmd} (排队, 串口未连)")
        return False

    def _tell(self, line):
        self.emit("robot_log", {"line": line})
        if self.mqtt is not None:
            self.mqtt.publish(f"{BASE}/log", line)

    def _cmd_flush(self):
        with self._cmd_q_lock:
            q, self._cmd_q = self._cmd_q, []
        with self.ser_lock:
            s = self.ser
            if s is None or not q:
                return
            try:
                s.write(("\n".join(q) + "\n").encode())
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
            with self.ser_lock:
                s = self.ser
            if s is not None:
                if now - last_i >= I_POLL_SEC:
                    last_i = now
                    try:
                        s.write(b"I\n")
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
        d["serial"] = self.ser is not None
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
        client.publish(f"{BASE}/status", "1", retain=True)
        for kind, uid, name, topic, unit in (
            ("sensor", "homeai_distance", "HomeAI 最小距离", f"{BASE}/sensor/distance", "mm"),
            ("sensor", "homeai_threshold", "HomeAI 避障阈值", f"{BASE}/sensor/threshold", ""),
            ("binary_sensor", "homeai_blocked", "HomeAI 前进被拦", f"{BASE}/blocked", ""),
            ("sensor", "homeai_arm_state", "HomeAI 小臂 state", f"{BASE}/sensor/arm_state", ""),
            ("sensor", "homeai_arm_rpm", "HomeAI 小臂转速", f"{BASE}/sensor/arm_rpm", "rpm"),
            ("sensor", "homeai_arm_current", "HomeAI 小臂电流", f"{BASE}/sensor/arm_current", "A"),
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
        if msg.topic == f"{BASE}/cmd":
            cmd = msg.payload.decode("utf-8", "replace").strip()
            if cmd:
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
