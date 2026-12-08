#!/usr/bin/env python3
"""HOME_AI_BOT 手机/局域网控制服务器 (纯 stdlib + pyserial, 无 web 框架)

PC 上运行, 手机浏览器开 http://<PC_IP>:8765 即用 (横屏操作)。
  GET  /          -> 手机控制页 (mobile.html)
  POST /cmd       -> body 整行写串口 (如 "F 500" / "A 1 90 30" / "JS 300" / "S")
  GET  /stream    -> SSE: 所有串口 RX 行 (含服务器每 2s 自动发 I 的响应)

运行:
  python homeai_server.py --port COMxx [--baud 115200] [--http-port 8765]
"""
import argparse
import json
import queue
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import serial

clients = []          # 每个 SSE 客户端一个 queue.Queue
clients_lock = threading.Lock()
ser = None
ser_lock = threading.Lock()
WEB_DIR = Path(__file__).parent


def broadcast(line):
    with clients_lock:
        dead = []
        for q in clients:
            try:
                q.put_nowait(line)
            except Exception:
                dead.append(q)
        for q in dead:
            clients.remove(q)


TARGET_PORT = None
BAUD = 115200


def serial_manager():
    """开串口 + 断开/未插自动重连 (服务器可先启动, 插口后自动连)"""
    global ser
    while True:
        s = None
        try:
            s = serial.Serial(port=TARGET_PORT, baudrate=BAUD, timeout=0.1)
            ser = s
            print(f"[ser] {TARGET_PORT} @{BAUD} 已连接")
            buf = b""
            while True:
                buf += s.readline()
                i = buf.find(b"\n")
                while i >= 0:
                    line = buf[:i].decode("utf-8", "replace").strip()
                    buf = buf[i + 1:]
                    if line:
                        broadcast(line)
                    i = buf.find(b"\n")
        except serial.SerialException as e:
            print(f"[ser] 断开 ({e}), 5 秒后重连")
            time.sleep(5)
        except Exception as e:
            print(f"[ser] 打开 {TARGET_PORT} 失败: {e}, 5 秒后重试")
            time.sleep(5)
        finally:
            if s is not None:
                try:
                    s.close()
                except Exception:
                    pass
            if ser is s:
                ser = None


def heartbeat():
    """每 2s 发 I 刷新状态; 每 3s 给 SSE 发心跳注释"""
    last_i, last_hb = 0.0, 0.0
    while True:
        time.sleep(0.5)
        now = time.time()
        if now - last_i >= 2.0:
            last_i = now
            try:
                if ser is not None:
                    with ser_lock:
                        ser.write(b"I\n")
            except Exception:
                pass
        if now - last_hb >= 3.0:
            last_hb = now
            broadcast(":hb")


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="text/html; charset=utf-8"):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path in ("/", "/mobile", "/mobile.html"):
            self._send(200, (WEB_DIR / "mobile.html").read_bytes())
        elif self.path == "/stream":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            q = queue.Queue()
            with clients_lock:
                clients.append(q)
            try:
                while True:
                    line = q.get()
                    if line == ":hb":
                        self.wfile.write(b":hb\n\n")
                    else:
                        self.wfile.write(f"data: {line}\n\n".encode())
                    self.wfile.flush()
            except Exception:
                pass
            finally:
                with clients_lock:
                    if q in clients:
                        clients.remove(q)
        elif self.path == "/status":
            ok = ser is not None
            self._send(200, json.dumps({"serial": ok}).encode(), "application/json")
        else:
            self._send(404, b"not found", "text/plain")

    def do_POST(self):
        if self.path == "/cmd":
            n = int(self.headers.get("Content-Length", 0))
            cmd = self.rfile.read(n).decode("utf-8", "replace").strip()
            if cmd and ser is not None:
                with ser_lock:
                    ser.write((cmd + "\n").encode())
                broadcast(f"<< {cmd}")
            self._send(200, b"ok", "text/plain")
        else:
            self._send(404, b"not found", "text/plain")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", required=True, help="UNO Q D0/D1 适配器的 COM 口")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--http-port", type=int, default=8765)
    a = ap.parse_args()
    global TARGET_PORT, BAUD
    TARGET_PORT, BAUD = a.port, a.baud
    print(f"[ser] 等待 {a.port} @{a.baud} (可先启动, 插口/口就绪后自动连)")
    for t in (serial_manager, heartbeat):
        threading.Thread(target=t, daemon=True).start()
    httpd = ThreadingHTTPServer(("0.0.0.0", a.http_port), Handler)
    print(f"[http] http://0.0.0.0:{a.http_port}  (手机开 http://<PC_IP>:{a.http_port})")
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("[exit]")


if __name__ == "__main__":
    main()
