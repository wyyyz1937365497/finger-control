"""ESP32 line-protocol client (pure Python, no pyserial dependency).

Implements the firmware's text protocol plus the new compact ``IMUALL``
stream line.  Serial I/O uses termios/select on POSIX so the host does not
need an extra package; a fake reader can be used for tests by calling
``parse_line`` directly.

Firmware stream line (one sweep, channels 0..3):
    IMUALL t=123456;c0=412,123456,1,-0.153,-0.214,-9.798,0.002,-0.005,0.010;c1=...

Each channel entry is ``seq,t_us,valid,ax,ay,az,gx,gy,gz``.  A channel with
no sample yet is ``c2=none``.  Packet timestamps exposed to the estimator are
HOST RECEIPT times (``time.monotonic``), because device ``t_us`` is not
clock-synchronized with the host; the device stamp is kept for diagnostics.
"""

from __future__ import annotations

import os
import select
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional

__all__ = ["FirmwareEvent", "parse_line", "FirmwareReader", "SerialTransport",
           "open_serial"]


@dataclass
class FirmwareEvent:
    kind: str
    fields: Dict[str, Any] = field(default_factory=dict)


def _floats(parts: List[str], n: int) -> Optional[List[float]]:
    if len(parts) != n:
        return None
    try:
        vals = [float(x) for x in parts]
    except ValueError:
        return None
    return vals if all(v == v and abs(v) != float("inf") for v in vals) else None


def parse_line(line: str, receipt_time: Optional[float] = None) -> Optional[FirmwareEvent]:
    """Parse one firmware line; returns None for blank/unknown diagnostic text."""
    s = line.strip()
    if not s:
        return None
    now = time.monotonic() if receipt_time is None else float(receipt_time)
    unix = time.time()
    if s.startswith("IMUALL"):
        fields: Dict[str, Any] = {"imu": {}, "receipt_time_s": now, "receipt_unix_s": unix}
        for tok in s.split(";"):
            tok = tok.strip()
            if not tok:
                continue
            if tok.startswith("IMUALL"):
                for kv in tok.split()[1:]:
                    if "=" in kv:
                        k, v = kv.split("=", 1)
                        fields[k] = v
                continue
            if not tok.startswith("c") or "=" not in tok:
                return None
            name, payload = tok.split("=", 1)
            try:
                ch = int(name[1:])
            except ValueError:
                return None
            if ch not in range(4):
                continue
            if payload == "none":
                fields["imu"][ch] = None
                continue
            parts = payload.split(",")
            if len(parts) != 9:
                return None
            try:
                seq = int(parts[0])
                t_us = int(parts[1])
                valid = int(parts[2]) != 0
            except ValueError:
                return None
            vals = _floats(parts[3:], 6)
            if vals is None:
                return None
            fields["imu"][ch] = {
                "seq": seq, "device_t_us": t_us, "valid": valid,
                "ax": vals[0], "ay": vals[1], "az": vals[2],
                "gx": vals[3], "gy": vals[4], "gz": vals[5],
                "receipt_time_s": now, "receipt_unix_s": unix,
            }
        return FirmwareEvent("imu_all", fields)
    if s.startswith("IMU "):
        # legacy single-channel reply
        toks = s.split()
        if len(toks) < 3:
            return None
        try:
            ch = int(toks[1])
        except ValueError:
            return None
        kv: Dict[str, str] = {}
        for t in toks[2:]:
            if "=" in t:
                k, v = t.split("=", 1)
                kv[k] = v
        try:
            vals = {
                "seq": int(kv.get("seq", "0")),
                "device_t_us": int(kv.get("t_us", "0")),
                "valid": int(kv.get("valid", "0")) != 0,
                "ax": float(kv.get("ax", "0")), "ay": float(kv.get("ay", "0")),
                "az": float(kv.get("az", "0")),
                "gx": float(kv.get("gx", "0")), "gy": float(kv.get("gy", "0")),
                "gz": float(kv.get("gz", "0")),
                "receipt_time_s": now, "receipt_unix_s": unix,
            }
        except ValueError:
            return None
        return FirmwareEvent("imu", {"channel": ch, "sample": vals})
    if s.startswith("EVT "):
        toks = s.split()
        kv: Dict[str, str] = {}
        for t in toks[1:]:
            if "=" in t:
                k, v = t.split("=", 1)
                kv[k] = v
        return FirmwareEvent("evt", {"name": toks[1] if len(toks) > 1 else "?",
                                     **kv, "receipt_time_s": now})
    if s.startswith("OK ") or s == "OK":
        return FirmwareEvent("ok", {"line": s, "receipt_time_s": now})
    if s.startswith("ERR "):
        return FirmwareEvent("err", {"line": s, "receipt_time_s": now})
    if s.startswith("STATUS "):
        return FirmwareEvent("status", {"line": s, "receipt_time_s": now})
    return None


def _sample_to_packet(sample: Dict[str, Any]) -> Optional[Dict[str, Any]]:
    if not sample or not sample.get("valid"):
        return None
    return {
        "gyro_sensor_rad_s": [sample["gx"], sample["gy"], sample["gz"]],
        "accel_sensor_m_s2": [sample["ax"], sample["ay"], sample["az"]],
        "timestamp_s": float(sample["receipt_time_s"]),
        "timestamp_unix_s": float(sample["receipt_unix_s"]),
        "device_t_us": int(sample["device_t_us"]),
        "seq": int(sample["seq"]),
    }


class FirmwareReader:
    """Line parser fed incrementally; keeps the newest per-channel packets."""

    def __init__(self) -> None:
        self._buf = ""
        self.latest: Dict[str, Dict[str, Any]] = {}
        self.events = deque(maxlen=512)
        self.last_error: Optional[str] = None
        self.stream_hz: Optional[float] = None

    def feed(self, data: bytes, receipt_time: Optional[float] = None) -> List[FirmwareEvent]:
        text = data.decode("ascii", errors="ignore")
        self._buf += text
        out: List[FirmwareEvent] = []
        while "\n" in self._buf:
            line, self._buf = self._buf.split("\n", 1)
            ev = parse_line(line, receipt_time)
            if ev is None:
                continue
            out.append(ev)
            self.events.append(ev)
            if ev.kind == "imu_all":
                for ch in range(4):
                    name = f"imu_ch{ch}"
                    packet = _sample_to_packet(ev.fields["imu"].get(ch))
                    if packet is None:
                        self.latest.pop(name, None)
                        continue
                    previous = self.latest.get(name)
                    if previous is None or packet["device_t_us"] != previous["device_t_us"]:
                        self.latest[name] = packet
            elif ev.kind == "imu":
                name = f"imu_ch{ev.fields['channel']}"
                packet = _sample_to_packet(ev.fields["sample"])
                if packet is None:
                    self.latest.pop(name, None)
                else:
                    self.latest[name] = packet
            elif ev.kind == "err":
                self.last_error = ev.fields.get("line")
        if len(self._buf) > 4096:
            self._buf = ""
        return out

    def packets(self, max_age_s: float = 0.25) -> Dict[str, Dict[str, Any]]:
        now = time.monotonic()
        return {k: v for k, v in self.latest.items()
                if now - float(v["timestamp_s"]) <= max_age_s}


def open_serial(port: str, baud: int = 115200):
    """Open a POSIX serial port in raw 8N1 mode without pyserial."""
    import termios
    speed = getattr(termios, f"B{int(baud)}", None)
    if speed is None:
        raise ValueError(f"unsupported serial baud rate: {baud}")
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0  # iflag
    attrs[1] = 0  # oflag
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0  # lflag
    attrs[4] = speed
    attrs[5] = speed
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    return fd


class SerialTransport:
    """Threaded reader for displays, or foreground polling for motor experiments.

    The transport starts the firmware stream (``STREAM <hz>``) on open and
    exposes the newest packets.  Commands are newline-terminated ASCII; the
    firmware owns pulse expiry, the host only sends MOVE/STOP.
    """

    def __init__(self, port: str, baud: int = 115200, stream_hz: float = 20.0,
                 auto_arm: bool = True, threaded: bool = True):
        self.port = str(port)
        self.fd = open_serial(self.port, baud)
        self.reader = FirmwareReader()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        if threaded:
            self._thread = threading.Thread(target=self._run, name="esp32-reader",
                                            daemon=True)
            self._thread.start()
        self.stream_hz = float(stream_hz)
        if auto_arm:
            self.arm()
        if self.stream_hz > 0:
            self.send(f"STREAM {self.stream_hz:g}")

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                r, _, _ = select.select([self.fd], [], [], 0.05)
            except (OSError, ValueError):
                break
            if not r:
                continue
            try:
                data = os.read(self.fd, 4096)
            except BlockingIOError:
                continue
            except OSError:
                break
            if not data:
                continue
            with self._lock:
                self.reader.feed(data, time.monotonic())

    def _poll_foreground(self) -> None:
        if self._thread is not None:
            return
        ready, _, _ = select.select([self.fd], [], [], 0)
        if ready:
            data = os.read(self.fd, 4096)
            if not data:
                raise OSError("serial connection closed")
            self.reader.feed(data, time.monotonic())

    def send(self, line: str) -> None:
        payload = (line.rstrip("\r\n") + "\n").encode("ascii")
        written = os.write(self.fd, payload)
        if written != len(payload):
            raise OSError(f"short serial command write: {written}/{len(payload)} bytes")

    def arm(self) -> None:
        self.send("ARM")

    def move(self, channel_one_based: int, direction: int, duration_s: float) -> None:
        ms = int(round(max(0.0, float(duration_s)) * 1000.0))
        ms = max(1, ms)
        self.send(f"MOVE {int(channel_one_based)} "
                  f"{'FWD' if direction > 0 else 'REV'} {ms}")

    def stop(self) -> None:
        self.send("STOP")

    def imu_packets(self, max_age_s: float = 0.25) -> Dict[str, Dict[str, Any]]:
        self._poll_foreground()
        with self._lock:
            return self.reader.packets(max_age_s)

    def recent_events(self, limit: int = 50) -> List[FirmwareEvent]:
        self._poll_foreground()
        with self._lock:
            return list(self.reader.events)[-limit:]

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=0.5)
        try:
            os.close(self.fd)
        except OSError:
            pass
