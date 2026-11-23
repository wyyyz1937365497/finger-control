"""Loopback-only mapping probe. The EKF foreground alone owns the serial port."""
from __future__ import annotations

import json
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

from .home_pose import _reply, _stopped

_PULSE_MS = (10, 20)
_SETTLE_S = .55
_MAX_STATE_AGE_S = .25


class JogWeb:
    def __init__(self, port, manifest, output, transport):
        self.transport = transport
        self.limits = np.degrees([j["range_rad"] for j in manifest["joints"]])
        self.lock = threading.Lock()
        self.pending = None
        self.stop_requested = False
        self.observation = None
        self.published_s = 0.
        self.log = output / "jog-web.jsonl"
        self.state = {"fusion": "calibrating", "q_deg": None, "busy": False,
                      "blocked": "等待视觉与 IMU 锁定", "last": None}
        self.safe_stop()
        page = Path(__file__).with_suffix(".html").read_bytes()
        host = f"127.0.0.1:{port}"
        self.url = f"http://{host}"
        panel = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_):
                pass

            def send_data(self, value, status=HTTPStatus.OK, content_type="application/json; charset=utf-8"):
                data = value if isinstance(value, bytes) else json.dumps(value, allow_nan=False).encode()
                self.send_response(status)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.send_header("Content-Security-Policy", "default-src 'none'; script-src 'unsafe-inline'; "
                                 "style-src 'unsafe-inline'; connect-src 'self'; frame-ancestors 'none'")
                self.end_headers()
                self.wfile.write(data)

            def do_GET(self):
                if self.headers.get("Host") != host:
                    self.send_error(HTTPStatus.FORBIDDEN)
                elif self.path == "/":
                    self.send_data(page, content_type="text/html; charset=utf-8")
                elif self.path == "/api/state":
                    with panel.lock:
                        state = dict(panel.state)
                        if time.monotonic() - panel.published_s > _MAX_STATE_AGE_S:
                            state["blocked"] = "控制循环尚未就绪或反馈超时"
                    self.send_data(state)
                else:
                    self.send_error(HTTPStatus.NOT_FOUND)

            def do_POST(self):
                if self.headers.get("Host") != host or self.headers.get("Origin") != panel.url:
                    self.send_error(HTTPStatus.FORBIDDEN)
                    return
                if self.path != "/api/action":
                    self.send_error(HTTPStatus.NOT_FOUND)
                    return
                if self.headers.get_content_type() != "application/json":
                    self.send_error(HTTPStatus.UNSUPPORTED_MEDIA_TYPE)
                    return
                try:
                    length = int(self.headers.get("Content-Length", ""))
                    if not 0 < length <= 256:
                        raise ValueError("body length")
                    self.connection.settimeout(2.)
                    payload = json.loads(self.rfile.read(length))
                    if not isinstance(payload, dict):
                        raise ValueError("expected JSON object")
                except (ValueError, TimeoutError):
                    self.send_error(HTTPStatus.BAD_REQUEST)
                    return
                status, reply = panel.request(payload)
                self.send_data(reply, status)

        self.server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
        self.thread = threading.Thread(target=self.server.serve_forever, name="jog-web", daemon=True)
        self.thread.start()

    def request(self, body):
        with self.lock:
            if body == {"action": "stop"}:
                self.pending = None
                self.stop_requested = True
                self.state["busy"] = True
                self.state["blocked"] = "正在确认电机停止"
                return HTTPStatus.ACCEPTED, {"message": "停止已请求"}
            motor, direction, ms = body.get("motor"), body.get("direction"), body.get("ms")
            if (body.get("action") != "jog" or body.get("clear") is not True or
                    type(motor) is not int or not 1 <= motor <= 4 or direction not in ("FWD", "REV") or
                    type(ms) is not int or ms not in _PULSE_MS):
                return HTTPStatus.BAD_REQUEST, {"message": "无效点动指令或未确认手已离开机构"}
            reason = self.state["blocked"]
            if time.monotonic() - self.published_s > _MAX_STATE_AGE_S:
                reason = "反馈超时"
            if reason or self.state["busy"]:
                return HTTPStatus.CONFLICT, {"message": reason or "上一动作未结束"}
            self.pending = (motor, direction, ms)
            self.state["busy"] = True
            return HTTPStatus.ACCEPTED, {"message": f"已请求 M{motor} {direction} {ms} ms"}

    def safe_stop(self):
        status, fields = _stopped(self.transport)
        if int(fields.get("max_ms", "0")) < max(_PULSE_MS):
            raise RuntimeError(f"firmware lacks bounded MOVE: {status}")
        self.firmware_status = status

    def _finish(self, trial, status):
        trial.pop("until", None)
        trial["status"] = status
        trial["firmware_status"] = self.firmware_status
        with self.log.open("a", encoding="utf-8") as log:
            log.write(json.dumps(trial, allow_nan=False) + "\n")
        self.observation = None
        with self.lock:
            self.state["last"] = trial

    def reset(self):
        with self.lock:
            self.pending = None
            self.stop_requested = False
            self.state.update(blocked="重新采集零位", busy=False, q_deg=None, fusion="calibrating")
        self.safe_stop()
        if self.observation is not None:
            self._finish(self.observation, "interrupted")

    def tick(self, result, now):
        q = None if result["q_rad"] is None else np.degrees(result["q_rad"])
        age = result.get("camera_age_s")
        if result["status"] != "fused" or age is None or not 0 <= age <= .9:
            blocked = "需要新鲜的视觉＋IMU 融合"
        elif q is None or np.any(q <= self.limits[:, 0] + 3.) or np.any(q >= self.limits[:, 1] - 3.):
            blocked = "估计角度接近软件限位"
        elif np.max(np.abs(result["qdot_rad_s"])) > .35:
            blocked = "等手指静止后再点动"
        else:
            blocked = None
        with self.lock:
            stopping, command = self.stop_requested, self.pending
            self.stop_requested = False
            self.pending = None
            self.state.update(fusion=result["status"], q_deg=None if q is None else q.tolist(),
                              blocked=blocked, busy=bool(stopping or command or self.observation))
            self.published_s = now
        if stopping:
            self.safe_stop()
            if self.observation is not None:
                self._finish(self.observation, "interrupted")
        elif self.observation is not None:
            trial = self.observation
            if q is not None and result["fresh_channels"] == [0, 1, 2, 3]:
                delta = q - trial["q_before_deg"]
                peak = np.asarray(trial["peak_delta_deg"])
                trial["peak_delta_deg"] = np.where(np.abs(delta) > np.abs(peak), delta, peak).tolist()
                trial["settled_delta_deg"] = delta.tolist()
            if now >= trial["until"]:
                self._finish(trial, "complete")
        elif command is not None:
            if blocked or time.monotonic() - now > _MAX_STATE_AGE_S:
                with self.lock:
                    self.state["last"] = {"status": "rejected", "reason": blocked or "反馈超时"}
                return
            motor, direction, ms = command
            try:
                _reply(self.transport, "ARM", "OK ARMED", timeout=.4)
                with self.lock:
                    if self.stop_requested:
                        return
                    move = f"MOVE {motor} {direction} {ms}"
                    _reply(self.transport, move, f"OK {move}", timeout=.4)
                time.sleep(ms / 1000.)
            finally:
                self.safe_stop()
            self.observation = {"motor": motor, "direction": direction, "ms": ms,
                                "host_s": now, "until": time.monotonic() + _SETTLE_S,
                                "q_before_deg": q.tolist(), "peak_delta_deg": [0.] * 4,
                                "settled_delta_deg": None}

    def close(self):
        self.server.shutdown()
        self.thread.join()
        self.server.server_close()
        self.safe_stop()
        if self.observation is not None:
            self._finish(self.observation, "interrupted")
