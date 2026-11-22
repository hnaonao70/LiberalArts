"""Local control server for the tabletop CoreXY hockey prototype."""
from __future__ import annotations

import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

ROOT = Path(__file__).resolve().parent
CONFIG_PATH = ROOT / "config.json"
DEFAULTS_PATH = ROOT / "defaults.json"
HTML_PATH = ROOT / "index.html"


def load_config():
    return json.loads(CONFIG_PATH.read_text(encoding="utf-8"))


def validate_config(c):
    # Reject unsafe or nonsensical values before replacing the active config.
    f, b, p, m, g, pos = (c[k] for k in ("field", "ball", "paddle", "motion", "game", "positions"))
    if not (100 <= f["width_mm"] <= 2000 and 100 <= f["height_mm"] <= 3000):
        raise ValueError("フィールド寸法は幅100–2000 mm、高さ100–3000 mmです")
    if not (1 <= b["radius_mm"] <= 100 and 1 <= b["speed_mm_s"] <= b["max_speed_mm_s"] <= 3000):
        raise ValueError("ボール半径または速度の設定が範囲外です")
    if not (5 <= p["width_mm"] <= f["width_mm"] and 2 <= p["thickness_mm"] <= 100):
        raise ValueError("受け板寸法が範囲外です")
    if p["width_mm"] + 2 * p["edge_margin_mm"] > f["width_mm"]:
        raise ValueError("受け板幅と端の余白がフィールド幅を超えています")
    if not (0 <= p["edge_margin_mm"] < f["width_mm"] / 2 and 0 < p["y_offset_mm"] < f["height_mm"] / 2 and 1 <= p["speed_mm_s"] <= 3000):
        raise ValueError("受け板の位置・余白・速度が範囲外です")
    if not (0 <= g["max_bounce_angle_deg"] <= 85):
        raise ValueError("最大反射角度は0–85度です")
    controller = c["controller"]
    if not (0 <= controller["deadzone"] <= 0.3 and 0.2 <= controller["sensitivity"] <= 3.0):
        raise ValueError("レバーのデッドゾーンまたは感度が範囲外です")
    if any(int(m[k]) not in (-1, 1) for k in ("x_sign", "y_sign", "paddle1_sign", "paddle2_sign")):
        raise ValueError("各軸の符号は1または-1です")
    if not isinstance(m.get("swap_paddle_motors", False), bool):
        raise ValueError("swap_paddle_motors は true または false です")
    if not isinstance(controller.get("swap_levers", False), bool):
        raise ValueError("swap_levers は true または false です")
    if not (0 <= pos["serve_x_mm"] <= f["width_mm"] and
            0 <= pos["serve_y_player1_mm"] <= f["height_mm"] and
            0 <= pos["serve_y_player2_mm"] <= f["height_mm"]):
        raise ValueError("ボールの初期・サーブ座標がフィールド外です")
    min_x = p["width_mm"] / 2 + p["edge_margin_mm"]
    max_x = f["width_mm"] - min_x
    if any(not (min_x <= pos[k] <= max_x) for k in ("paddle1_x_mm", "paddle2_x_mm")):
        raise ValueError("受け板の初期座標が可動範囲外です")
    if any(not (1 <= float(m[k]) <= 10000) for k in ("corexy_steps_per_mm_a", "corexy_steps_per_mm_b", "paddle1_steps_per_mm", "paddle2_steps_per_mm")):
        raise ValueError("steps/mm は1–10000の範囲です")
    if not (100 <= int(m["max_speed_steps_s"]) <= 10000 and 100 <= int(m["acceleration_steps_s2"]) <= 20000 and 1000 <= int(m["max_steps"]) <= 500000):
        raise ValueError("ステップ速度・加速度・可動上限が範囲外です")
    if not (10 <= int(g["tick_hz"]) <= 200):
        raise ValueError("更新周期は10–200 Hzです")
    if int(g["serve_player"]) not in (1, 2):
        raise ValueError("サーブ側は1または2です")
    return c


class Hockey:
    def __init__(self):
        self.lock = threading.RLock()
        self.config = validate_config(load_config())
        self.serial = None
        self.serial_error = "未接続"
        self.serial_lock = threading.Lock()
        self.last_tx = 0.0
        self.state = {
            "status": "未配置", "ball": {"x": 0, "y": 0, "vx": 0, "vy": 0},
            "paddles": [150, 150], "scores": [0, 0], "trajectory": [],
            "paddle_vx": [0.0, 0.0], "paddle_changed": [time.monotonic(), time.monotonic()],
            "events": [], "homed": False, "moving": False, "serve_player": 1,
            "last_tick": time.monotonic(), "goal_latched": False
        }
        self.state["serve_player"] = self.config["game"]["serve_player"]
        self.apply_positions(initial=True)

    def event(self, message):
        self.state["events"].insert(0, {"time": time.strftime("%H:%M:%S"), "message": message})
        self.state["events"] = self.state["events"][:30]

    def apply_positions(self, initial=False):
        p = self.config["positions"]
        if initial:
            self.state["paddles"] = [p["paddle1_x_mm"], p["paddle2_x_mm"]]
            serve_y = p["serve_y_player1_mm"] if self.state["serve_player"] == 1 else p["serve_y_player2_mm"]
            self.state["ball"].update(x=p["serve_x_mm"], y=serve_y, vx=0, vy=0)

    def connect(self, port):
        try:
            import serial
            if self.serial:
                self.serial.close()
            self.serial = serial.Serial(port, int(self.config["baud_rate"]), timeout=0.02, write_timeout=0.2)
            time.sleep(2.0)
            self.serial.reset_input_buffer()
            self.config["serial_port"] = port
            self.serial_error = f"接続中 ({port})"
            motion = self.config["motion"]
            self.send(f"LIMITS {motion['max_speed_steps_s']} {motion['acceleration_steps_s2']} {motion['max_steps']}")
            self.event(f"Arduinoに接続: {port}")
            threading.Thread(target=self.serial_reader, daemon=True).start()
            return True, self.serial_error
        except Exception as exc:
            self.serial = None
            self.serial_error = f"接続エラー: {exc}"
            return False, self.serial_error

    def send(self, line):
        with self.serial_lock:
            if not self.serial:
                return False
            try:
                self.serial.write((line + "\n").encode("ascii"))
                return True
            except Exception as exc:
                self.serial_error = f"通信エラー: {exc}"
                self.serial = None
                return False

    def serial_reader(self):
        last_ping = 0.0
        while self.serial:
            if time.monotonic() - last_ping >= 0.25:
                self.send("PING")
                last_ping = time.monotonic()
            try:
                line = self.serial.readline().decode("ascii", errors="replace").strip()
            except Exception as exc:
                self.serial_error = f"通信エラー: {exc}"
                self.serial = None
                return
            if not line:
                continue
            with self.lock:
                if line.startswith("JOY "):
                    try:
                        raw = [max(0, min(1023, int(v))) for v in line.split()[1:3]]
                        if len(raw) == 2:
                            now = time.monotonic()
                            fwidth = self.config["field"]["width_mm"]
                            half = self.config["paddle"]["width_mm"] / 2
                            margin = self.config["paddle"]["edge_margin_mm"]
                            deadzone = self.config["controller"]["deadzone"]
                            sensitivity = self.config["controller"]["sensitivity"]
                            lo, hi = half + margin, fwidth - half - margin
                            lever_values = raw[::-1] if self.config["controller"].get("swap_levers", False) else raw
                            for i, value in enumerate(lever_values):
                                norm = (value - 511.5) / 511.5
                                mag = abs(norm)
                                shaped = 0.0 if mag <= deadzone else math.copysign(((mag - deadzone) / (1 - deadzone)) ** sensitivity, norm)
                                target = lo + (shaped + 1) * 0.5 * (hi - lo)
                                elapsed = now - self.state["paddle_changed"][i]
                                if elapsed > 0.001:
                                    velocity = (target - self.state["paddles"][i]) / elapsed
                                    limit = self.config["paddle"]["speed_mm_s"]
                                    self.state["paddle_vx"][i] = max(-limit, min(limit, velocity))
                                self.state["paddles"][i] = target
                                self.state["paddle_changed"][i] = now
                            self.motion_command()
                    except (ValueError, IndexError):
                        self.event("レバー入力を読み取れません")
                elif line == "HOMED":
                    self.state["homed"] = True
                    self.state["moving"] = False
                    self.state["status"] = "未配置"
                    self.state["ball"].update(x=0, y=0, vx=0, vy=0)
                    self.state["paddles"] = [0, 0]
                    self.event("原点復帰完了。座標原点を更新")
                elif line == "DONE":
                    self.state["moving"] = False
                    if self.state["status"] in ("初期位置へ移動中", "サーブ位置へ移動中"):
                        self.state["status"] = "サーブ待機"
                    self.event("モーター移動完了")
                elif line.startswith("ERR"):
                    self.state["moving"] = False
                    self.state["status"] = "エラー停止"
                    self.event("Arduino " + line)
                elif line in ("STOPPED", "HOMING"):
                    if line == "STOPPED":
                        self.state["moving"] = False
                    else:
                        self.state["moving"] = True
                        self.state["status"] = "原点復帰中"
                elif line.startswith("READY"):
                    self.serial_error = "接続中"

    def motion_command(self, force=False):
        now = time.monotonic()
        if not force and now - self.last_tx < 0.04:
            return
        c, s = self.config, self.state
        b, m, p = s["ball"], c["motion"], c["positions"]
        # CoreXY motor coordinates: A = X + Y, B = X - Y.
        a = round((b["x"] * m["x_sign"] + b["y"] * m["y_sign"]) * m["corexy_steps_per_mm_a"])
        bb = round((b["x"] * m["x_sign"] - b["y"] * m["y_sign"]) * m["corexy_steps_per_mm_b"])
        q1 = round(s["paddles"][0] * m["paddle1_sign"] * m["paddle1_steps_per_mm"])
        q2 = round(s["paddles"][1] * m["paddle2_sign"] * m["paddle2_steps_per_mm"])
        if m.get("swap_paddle_motors", False):
            q1, q2 = q2, q1
        self.send(f"MOVE {a} {bb} {q1} {q2}")
        self.last_tx = now

    def set_paddle_position(self, index, requested):
        """Update one paddle only, preserving the other player's latest position."""
        c, s = self.config, self.state
        xmax = c["field"]["width_mm"]
        half = c["paddle"]["width_mm"] / 2
        margin = c["paddle"]["edge_margin_mm"]
        target = max(half + margin, min(xmax - half - margin, float(requested)))
        now = time.monotonic()
        elapsed = now - s["paddle_changed"][index]
        if elapsed > 0.001:
            velocity = (target - s["paddles"][index]) / elapsed
            limit = c["paddle"]["speed_mm_s"]
            s["paddle_vx"][index] = max(-limit, min(limit, velocity))
        s["paddle_changed"][index] = now
        s["paddles"][index] = target
        self.motion_command()

    def action(self, body):
        act = body.get("action")
        s, c = self.state, self.config
        if act == "config":
            candidate = validate_config(body["config"])
            with self.lock:
                old = self.config
                self.config = candidate
                CONFIG_PATH.write_text(json.dumps(candidate, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
                motion = candidate["motion"]
                self.send(f"LIMITS {motion['max_speed_steps_s']} {motion['acceleration_steps_s2']} {motion['max_steps']}")
                if old["motion"] != candidate["motion"]:
                    s["homed"] = False
                    self.event("座標換算を変更しました。再原点復帰してください")
            return {"ok": True}
        if act == "defaults":
            candidate = validate_config(json.loads(DEFAULTS_PATH.read_text(encoding="utf-8")))
            return {"ok": True, "config": candidate}
        if act == "connect":
            ok, msg = self.connect(str(body.get("port", c["serial_port"])))
            return {"ok": ok, "message": msg}
        with self.lock:
            if act == "serve_side":
                player = int(body.get("player", 0))
                if player not in (1, 2):
                    return {"ok": False, "message": "サーブ側はプレイヤー1または2を指定してください"}
                if s["moving"] or s["status"] == "試合中":
                    return {"ok": False, "message": "移動中または試合中はサーブ側を変更できません"}
                s["serve_player"] = player
                p = c["positions"]
                serve_y = p["serve_y_player1_mm"] if player == 1 else p["serve_y_player2_mm"]
                s["ball"].update(x=p["serve_x_mm"], y=serve_y, vx=0, vy=0)
                s["trajectory"] = []
                self.event(f"サーブ側をプレイヤー{player}に設定。ボールをサーブ位置へ移動")
                if s["status"] in ("サーブ待機", "一時停止"):
                    self.motion_command(force=True)
                    if self.serial:
                        s["moving"] = True
                        s["status"] = "サーブ位置へ移動中"
            elif act == "home":
                if s["status"] == "試合中":
                    return {"ok": False, "message": "試合を一時停止してから原点復帰してください"}
                self.send("STOP")
                self.send("HOME")
                s["moving"] = True
                s["status"] = "原点復帰中"
                self.event("原点復帰を開始")
                if not self.serial:
                    s["homed"] = True
                    s["moving"] = False
                    s["status"] = "未配置"
                    s["ball"].update(x=0, y=0, vx=0, vy=0)
                    s["paddles"] = [0, 0]
                    self.event("シミュレーション上の原点復帰完了")
            elif act == "initial":
                p = c["positions"]
                serve_y = p["serve_y_player1_mm"] if s["serve_player"] == 1 else p["serve_y_player2_mm"]
                s["ball"].update(x=p["serve_x_mm"], y=serve_y, vx=0, vy=0)
                s["paddles"] = [p["paddle1_x_mm"], p["paddle2_x_mm"]]
                s["paddle_vx"] = [0.0, 0.0]
                s["trajectory"] = []
                s["moving"] = True
                s["status"] = "初期位置へ移動中"
                self.motion_command(force=True)
                # Simulation-only movement is treated as instantaneous.
                if not self.serial:
                    s["moving"] = False
                    s["status"] = "サーブ待機"
                self.event("初期位置への移動を指示")
            elif act == "serve":
                if s["moving"] or s["status"] not in ("サーブ待機", "一時停止"):
                    return {"ok": False, "message": "現在の状態ではサーブできません"}
                player = int(body.get("player", s["serve_player"]))
                if player not in (1, 2):
                    return {"ok": False, "message": "サーブ側は1または2を選んでください"}
                s["serve_player"] = player
                p, ball = c["positions"], s["ball"]
                ball.update(x=p["serve_x_mm"], y=p["serve_y_player1_mm"] if player == 1 else p["serve_y_player2_mm"],
                            vx=0, vy=-c["ball"]["speed_mm_s"] if player == 1 else c["ball"]["speed_mm_s"])
                s["paddle_vx"] = [0.0, 0.0]
                s["status"] = "試合中"
                s["goal_latched"] = False
                s["trajectory"] = []
                self.motion_command(force=True)
                self.event(f"プレイヤー{player}のサーブ")
            elif act == "pause":
                if s["status"] == "試合中":
                    s["status"] = "一時停止"
                    s["ball"].update(vx=0, vy=0)
                    self.send("STOP")
                    self.event("一時停止")
            elif act == "reset":
                s["scores"] = [0, 0]
                s["status"] = "未配置"
                s["ball"].update(vx=0, vy=0)
                s["goal_latched"] = False
                s["trajectory"] = []
                self.send("STOP")
                self.event("得点と試合状態をリセット")
            elif act == "reposition":
                if s["status"] not in ("得点停止", "一時停止", "サーブ待機", "未配置"):
                    return {"ok": False, "message": "試合中は再配置できません。先に一時停止してください"}
                s["status"] = "未配置"
                s["ball"].update(vx=0, vy=0)
                self.event("再配置: 初期位置へ移動してください")
            elif act == "paddle":
                player = int(body.get("player", 0))
                if player not in (1, 2):
                    return {"ok": False, "message": "受け板はプレイヤー1または2を指定してください"}
                self.set_paddle_position(player - 1, body["x"])
            elif act == "paddles":
                # Compatibility endpoint for callers sending both paddle coordinates.
                for i, requested in enumerate(body["x"][:2]):
                    self.set_paddle_position(i, requested)
            else:
                return {"ok": False, "message": "不明な操作です"}
        return {"ok": True}

    def tick(self):
        with self.lock:
            s, c = self.state, self.config
            now = time.monotonic()
            dt = min(0.05, max(0.0, now - s["last_tick"]))
            s["last_tick"] = now
            if s["status"] != "試合中":
                return
            ball, f, p, b = s["ball"], c["field"], c["paddle"], c["ball"]
            x0, y0 = ball["x"], ball["y"]
            x1, y1 = x0 + ball["vx"] * dt, y0 + ball["vy"] * dt
            radius = b["radius_mm"]
            if x1 < radius:
                x1, ball["vx"] = radius + (radius - x1), abs(ball["vx"])
                self.event("左壁で反射")
            elif x1 > f["width_mm"] - radius:
                x1, ball["vx"] = 2 * (f["width_mm"] - radius) - x1, -abs(ball["vx"])
                self.event("右壁で反射")
            # Top/bottom paddles are checked with the predicted contact point and current paddle center.
            for player, contact_y, direction in ((1, f["height_mm"] - p["y_offset_mm"] - p["thickness_mm"] / 2 - radius, -1),
                                                  (2, p["y_offset_mm"] + p["thickness_mm"] / 2 + radius, 1)):
                crosses = (y0 < contact_y <= y1) if player == 1 else (y0 > contact_y >= y1)
                if crosses and (ball["vy"] * direction < 0):
                    frac = 0 if y1 == y0 else (contact_y - y0) / (y1 - y0)
                    hit_x = x0 + (x1 - x0) * frac
                    paddle_index = player - 1
                    if now - s["paddle_changed"][paddle_index] > 0.15:
                        s["paddle_vx"][paddle_index] = 0.0
                    center = s["paddles"][paddle_index] - s["paddle_vx"][paddle_index] * dt * (1 - frac)
                    if abs(hit_x - center) <= p["width_mm"] / 2 + radius:
                        offset = max(-1.0, min(1.0, (hit_x - center) / (p["width_mm"] / 2)))
                        angle = math.radians(c["game"]["max_bounce_angle_deg"]) * offset
                        speed = min(b["max_speed_mm_s"], math.hypot(ball["vx"], ball["vy"]))
                        ball["vx"] = speed * math.sin(angle)
                        ball["vy"] = direction * speed * math.cos(angle)
                        y1 = contact_y - direction * 0.2
                        self.event(f"プレイヤー{player}の受け板に接触 (x={hit_x:.1f} mm)")
            if y1 <= 0 or y1 >= f["height_mm"]:
                scorer = 2 if y1 <= 0 else 1
                s["scores"][scorer - 1] += 1
                s["status"] = "得点停止"
                s["goal_latched"] = True
                ball.update(vx=0, vy=0)
                self.event(f"プレイヤー{scorer}に1点。試合を停止")
                y1 = max(0, min(f["height_mm"], y1))
            ball["x"], ball["y"] = x1, y1
            s["trajectory"].append([round(x1, 1), round(y1, 1)])
            s["trajectory"] = s["trajectory"][-500:]
            self.motion_command()

    def snapshot(self):
        with self.lock:
            out = {k: v for k, v in self.state.items() if k not in ("last_tick", "goal_latched", "paddle_changed")}
            out["config"] = self.config
            out["serial"] = self.serial_error
            out["hardware_connected"] = bool(self.serial)
            return out


game = Hockey()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def respond(self, obj, status=200):
        data = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        path = urlparse(self.path).path
        if path == "/api/state":
            self.respond(game.snapshot())
        elif path == "/":
            data = HTML_PATH.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        else:
            self.respond({"ok": False, "message": "not found"}, 404)

    def do_POST(self):
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if size > 100_000:
                return self.respond({"ok": False, "message": "request too large"}, 413)
            result = game.action(json.loads(self.rfile.read(size) or b"{}"))
            self.respond(result)
        except (ValueError, KeyError, TypeError, json.JSONDecodeError) as exc:
            self.respond({"ok": False, "message": str(exc)}, 400)


def game_loop():
    while True:
        game.tick()
        time.sleep(1.0 / game.config["game"]["tick_hz"])


if __name__ == "__main__":
    threading.Thread(target=game_loop, daemon=True).start()
    print("卓上電動ホッケー: http://127.0.0.1:8000")
    ThreadingHTTPServer(("0.0.0.0", 8000), Handler).serve_forever()
