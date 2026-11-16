"""Read a raw H.264 TCP stream of camera frames.

The sender writes H.264 Annex-B access units to a TCP socket.  PyAV can
demux that directly, so no RTSP/MP4 container is involved and no extra
Python dependency is needed beyond ``av`` (already used by ``tablet_camera``).

Contract mirrors :class:`finger_sim.tablet_camera.TabletCamera` where it
matters for control code:

* ``get_latest(timeout_s)`` returns the newest decoded frame not yet handed
  out; frames decoded while the previous one was unconsumed are dropped and
  counted (bounded memory, no backlog).
* ``Frame.host_recv_monotonic`` is the host time sampled immediately after
  decode.  It is a RECEIVE timestamp: it includes camera exposure latency,
  encoder, network and decode.  It is NOT an exposure timestamp and must not
  be used as an exposure-freshness gate for control.

Clock note: the stream carries no source PTS, so there is deliberately no
source-timestamp field here rather than inventing one.
"""

from __future__ import annotations

import socket
import threading
import time
from dataclasses import dataclass
from typing import Optional

import numpy as np

__all__ = ["H264Camera", "Frame", "NoFrameError", "StreamDisconnectedError"]


class StreamError(RuntimeError):
    """Base class for stream failures."""


class NoFrameError(StreamError):
    """No new decoded frame arrived within the timeout."""


class StreamDisconnectedError(StreamError):
    """The sender closed the socket or the decoder reached EOF."""


@dataclass
class Frame:
    image: np.ndarray          # BGR uint8, native stream size
    sequence: int
    host_recv_monotonic: float

    @property
    def latest_age_s(self) -> float:
        return time.monotonic() - self.host_recv_monotonic


class H264Camera:
    """Latest-frame reader for a raw H.264 TCP stream."""

    def __init__(self, host: str, port: int = 8080,
                 connect_timeout_s: float = 5.0):
        self.host = host
        self.port = int(port)
        self.connect_timeout_s = float(connect_timeout_s)
        self._sock: Optional[socket.socket] = None
        self._thread: Optional[threading.Thread] = None
        self._cond = threading.Condition()
        self._slot: Optional[Frame] = None
        self._last_returned = -1
        self._error: Optional[BaseException] = None
        self._stopping = False
        self.stats = {"frames_decoded": 0, "frames_returned": 0,
                      "frames_dropped_unread": 0}
        self.stream_info = {}

    # -- lifecycle ------------------------------------------------------
    def start(self) -> None:
        try:
            sock = socket.create_connection(
                (self.host, self.port), timeout=self.connect_timeout_s)
        except OSError as exc:
            raise StreamDisconnectedError(
                f"cannot connect to {self.host}:{self.port}: {exc}") from exc
        sock.settimeout(None)
        self._sock = sock
        self._thread = threading.Thread(
            target=self._decode_loop, name="h264-camera", daemon=True)
        self._thread.start()
        deadline = time.monotonic() + self.connect_timeout_s
        with self._cond:
            while self.stats["frames_decoded"] == 0:
                if self._error is not None:
                    raise StreamDisconnectedError(str(self._error))
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    self.stop()
                    raise NoFrameError("no first frame after connect")
                self._cond.wait(timeout=min(remaining, 0.1))

    def stop(self) -> None:
        self._stopping = True
        if self._sock is not None:
            try:
                self._sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None
        if self._thread is not None:
            self._thread.join(timeout=3.0)
            self._thread = None
        with self._cond:
            self._slot = None

    def __enter__(self) -> "H264Camera":
        self.start()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.stop()

    # -- frames ---------------------------------------------------------
    def get_latest(self, timeout_s: float = 1.0) -> Frame:
        deadline = time.monotonic() + timeout_s
        with self._cond:
            while True:
                if self._error is not None and self._slot is None:
                    raise StreamDisconnectedError(str(self._error))
                frame = self._slot
                if frame is not None and frame.sequence > self._last_returned:
                    self._last_returned = frame.sequence
                    self.stats["frames_returned"] += 1
                    return frame
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    age = None if frame is None else round(frame.latest_age_s, 3)
                    raise NoFrameError(
                        f"no new frame within {timeout_s}s "
                        f"(decoded={self.stats['frames_decoded']}, "
                        f"returned={self.stats['frames_returned']}, "
                        f"dropped_unread="
                        f"{self.stats['frames_dropped_unread']}, "
                        f"latest_age_s={age})")
                self._cond.wait(timeout=min(remaining, 0.1))

    @property
    def latest_age_s(self) -> Optional[float]:
        with self._cond:
            return None if self._slot is None else self._slot.latest_age_s

    # -- internals ------------------------------------------------------
    def _decode_loop(self) -> None:
        try:
            import av

            container = av.open(self._sock.makefile("rb"), format="h264")
            try:
                stream = container.streams.video[0]
                self.stream_info.update({
                    "codec": stream.codec_context.name,
                    "width": stream.codec_context.width,
                    "height": stream.codec_context.height,
                })
                for frame in container.decode(stream):
                    host_rx = time.monotonic()
                    image = frame.to_ndarray(format="bgr24")
                    with self._cond:
                        if self._stopping:
                            break
                        seq = self.stats["frames_decoded"]
                        # Count a drop only when the overwritten frame was
                        # never handed to a consumer.
                        if (self._slot is not None
                                and self._slot.sequence > self._last_returned):
                            self.stats["frames_dropped_unread"] += 1
                        self._slot = Frame(image=image, sequence=seq,
                                           host_recv_monotonic=host_rx)
                        self.stats["frames_decoded"] += 1
                        self._cond.notify_all()
            finally:
                try:
                    container.close()
                except Exception:
                    pass
            if not self._stopping:
                raise StreamDisconnectedError("stream ended (sender closed it)")
        except BaseException as exc:  # surfaced to consumers
            with self._cond:
                self._error = exc
                self._cond.notify_all()
