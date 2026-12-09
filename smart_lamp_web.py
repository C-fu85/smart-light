"""Local phone controller. Standard library only; GPIO stays on the lamp thread."""
import argparse
import hmac
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import secrets
import threading
import time
from urllib.parse import urlsplit


def parse_web_command(text):
    from smart_lamp_pi import parse_keyboard_command

    if not isinstance(text, str) or not 1 <= len(text) <= 20:
        raise ValueError("請傳送一條有效指令。")
    text = text.strip().lower()
    if text in ("on", "off"):
        return ("power", text == "on")
    command = parse_keyboard_command(text)
    if command is None or command[0] not in ("preset", "temperature"):
        raise ValueError("支援 on、off、1、2、3 或 2500–6500 K。")
    return command


class WebControl:
    def __init__(self, commands, host="0.0.0.0", port=8080, demo=False):
        self.commands = commands
        self.demo = demo
        self.token = secrets.token_urlsafe(32)
        self.lock = threading.Lock()
        self.state = {"ready": False, "demo": demo}
        self.updated_at = None
        self.html = Path(__file__).with_name("smart_lamp_app.html").read_text(encoding="utf-8")
        self.html = self.html.replace("__CONTROL_TOKEN__", self.token).encode("utf-8")
        owner = self

        class Handler(BaseHTTPRequestHandler):
            def setup(self):
                super().setup()
                self.connection.settimeout(5)

            def log_message(self, *args):
                pass

            def send(self, status, value, content_type="application/json; charset=utf-8"):
                data = value if isinstance(value, bytes) else json.dumps(
                    value, ensure_ascii=False, allow_nan=False).encode("utf-8")
                self.send_response(status)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.send_header("X-Frame-Options", "DENY")
                self.end_headers()
                self.wfile.write(data)

            def do_GET(self):
                path = urlsplit(self.path).path
                if path == "/":
                    self.send(200, owner.html, "text/html; charset=utf-8")
                elif path == "/api/status":
                    self.send(200, owner.snapshot())
                else:
                    self.send(404, {"error": "找不到頁面"})

            def do_POST(self):
                if self.path != "/api/command":
                    self.send(404, {"error": "找不到指令端點"})
                    return
                # JSON + a page token prevent cross-site form/script commands.
                token = self.headers.get("X-Control-Token", "")
                origin = self.headers.get("Origin")
                if (not hmac.compare_digest(token, owner.token)
                        or (origin and origin != "http://" + self.headers.get("Host", ""))):
                    self.send(403, {"error": "頁面已過期，請重新整理。"})
                    return
                if self.headers.get("Content-Type", "").split(";")[0].strip() != "application/json":
                    self.send(415, {"error": "請使用 JSON 指令"})
                    return
                try:
                    length = int(self.headers.get("Content-Length", "0"))
                    if not 0 < length <= 256:
                        raise ValueError("指令長度不正確")
                    payload = json.loads(self.rfile.read(length))
                    if not isinstance(payload, dict):
                        raise ValueError("指令格式不正確")
                    command = parse_web_command(payload.get("command"))
                except (ValueError, UnicodeError) as exc:
                    self.send(400, {"error": str(exc)})
                    return
                if not owner.demo and not owner.snapshot().get("online"):
                    self.send(503, {"error": "檯燈尚未就緒，請稍後重試。"})
                    return
                if owner.demo:
                    owner.apply_demo(command)
                else:
                    owner.commands.put(("web-command", command))
                self.send(202, {"accepted": True})

        self.server = ThreadingHTTPServer((host, port), Handler)
        self.server.daemon_threads = True
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        try:
            self.thread.start()
        except BaseException:
            self.server.server_close()
            raise

    def update_status(self, **state):
        clean = {key: None if isinstance(value, float) and not math.isfinite(value) else value
                 for key, value in state.items()}
        with self.lock:
            self.state = {**clean, "ready": True, "demo": self.demo}
            self.updated_at = time.monotonic()

    def snapshot(self):
        with self.lock:
            age = None if self.updated_at is None else time.monotonic() - self.updated_at
            return {**self.state, "online": bool(self.state["ready"] and
                    (self.demo or age is not None and age <= 5)), "age": age}

    def apply_demo(self, command):
        from smart_lamp_pi import LIGHTING_PRESETS
        state = self.snapshot()
        for key in ("ready", "demo", "online", "age"):
            state.pop(key, None)
        action, value = command
        if action == "power":
            state["power"] = value
        elif action == "preset":
            preset = LIGHTING_PRESETS[value]
            state.update(mode=preset["number"], target_lux=preset["target_lux"],
                         target_k=preset["target_k"], custom_k=False)
        elif action == "temperature":
            state.update(target_k=value, custom_k=True)
        # Demo readings are deliberately absent: never present simulated lux as live.
        self.update_status(**state)

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demo", action="store_true", required=True,
                        help="Preview only; does not use GPIO, sensor or BLE")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--host", default="127.0.0.1")
    args = parser.parse_args()
    web = WebControl(None, host=args.host, port=args.port, demo=True)
    web.update_status(power=True, mode=1, target_lux=700, target_k=5500,
                      custom_k=False, lux=None, cct=None, duty=None, warning="")
    print(f"介面示範：http://{args.host}:{web.server.server_port}（不控制硬體）", flush=True)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        web.close()
