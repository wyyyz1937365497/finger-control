"""Low-latency tablet camera ingestion for marker pose estimation.

Transport (all mature, off-the-shelf components, no hand codecs):

    scrcpy (official Genymobile build, ``--video-source=camera``)
      -> H.264 stream captured natively by the Android camera2 API
      -> muxed to Matroska by the scrcpy recorder into a named FIFO on the host
      -> decoded in-process with PyAV (FFmpeg bindings)
      -> latest-frame slot exposed to Python consumers

No device app is installed, no device settings are changed, and no re-pairing
is performed. ``scrcpy`` restores device state on exit. Install it once with
``bash simulation/scripts/setup_scrcpy.sh``.

Timestamp semantics (explicit; nothing here is fabricated):
  * ``source_pts_s``: Matroska presentation timestamp in seconds as
    normalized by the scrcpy recorder, relative to the recorder's first media
    packet of the stream session. Its origin is NOT a proven host wall-clock
    or host-monotonic epoch, and NOT an exposure/capture timestamp.
  * ``host_recv_monotonic``: host ``time.monotonic()`` sampled immediately
    after the decoder produced the frame. This is a receive/decode time; it
    includes transport, encode, and decode delay and must never be treated as
    exposure time.
  * ``host_recv_utc``: host wall-clock at the same instant, for log
    correlation only.
  * Cross-device exposure-to-host latency is NOT measured by this module.
    ``probe-clock`` can estimate the device-uptime vs host-monotonic offset
    with ADB round-trip uncertainty; see its output for caveats.

Latest-frame semantics (explicit drop policy):
  * A daemon decode thread pushes each decoded frame into a single-slot
    buffer. Pushing a newer frame while the previous one was not consumed
    overwrites it and increments ``stats["frames_dropped_unread"]``.
  * ``get_latest()`` returns the newest frame not yet returned to the caller,
    waiting up to ``timeout_s``; on timeout it raises ``NoFrameError``
    (message includes slot occupancy, drop count, and the latest frame's
    age). The slot never queues: a consumer can never receive stale buffered
    video
    mistaken for fresh frames. Check ``latest_age_s`` before using a frame
    for control.
  * If the scrcpy process dies or the stream ends unexpectedly,
    ``StreamDisconnectedError`` is raised with the captured scrcpy output.

Error classes: :class:`TabletCameraError` (base), :class:`NoFrameError`,
:class:`StreamDisconnectedError`.

CLI (run inside the pixi env, from ``simulation/``)::

    pixi run python -m finger_sim.tablet_camera inspect [--camera-id 0]
    pixi run python -m finger_sim.tablet_camera probe-clock [--samples 10]
    pixi run python -m finger_sim.tablet_camera capture --output /tmp/cam \\
        --seconds 5 --camera-size 1920x1080 --camera-fps 30 --bit-rate 8M \\
        [--frames N] [--detect-aruco] [--aruco-dict DICT_4X4_50]

``capture`` saves native-resolution BGR PNGs (no downscaling) plus
``metadata.json`` with per-frame and session records, per the schema in
:meth:`capture_cli`.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import select
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

import numpy as np

__all__ = [
    "TabletCameraError",
    "NoFrameError",
    "StreamDisconnectedError",
    "StreamConfig",
    "CameraFrame",
    "TabletCamera",
    "find_adb",
    "find_scrcpy",
    "ensure_device_connected",
    "query_device_props",
    "query_camera_metadata",
    "probe_clock",
    "main",
]

DEFAULT_SERIAL = "192.168.123.236:36539"
SCRCPY_INSTALL_ROOT = Path.home() / ".local/share/finger-control/scrcpy"
SCRCPY_VERSION_PIN = "v5.0.1"
SCRCPY_SETUP_SCRIPT = Path(__file__).resolve().parent.parent / "scripts" / "setup_scrcpy.sh"

TIMESTAMP_SEMANTICS = {
    "source_pts": (
        "Matroska presentation timestamp in SECONDS (source_pts_s), "
        "normalized by the scrcpy recorder, relative to the recorder's first "
        "media packet of this stream session. The origin is NOT a proven "
        "host wall-clock or host-monotonic epoch and NOT an exposure/capture "
        "timestamp."
    ),
    "host_recv_monotonic": (
        "Host time.monotonic() sampled immediately after PyAV produced the "
        "decoded frame (receive/decode time; includes transport+encode+decode "
        "delay). Never treat as exposure or capture time."
    ),
    "host_recv_utc": "Host wall clock at the receive instant; log correlation only.",
    "cross_device_exposure_to_host_latency": (
        "Not measured by this module. probe-clock estimates device-uptime vs "
        "host-monotonic offset with ADB round-trip uncertainty, different "
        "clock epochs, and no exposure anchor."
    ),
}

_FOCUS_NOTE = (
    "scrcpy captures via the Android camera2 API with the device default "
    "focus behavior (continuous AF is typical for the record template); no "
    "explicit focus lock is exposed by scrcpy, so record this mode as-is."
)


class TabletCameraError(RuntimeError):
    """Base error for tablet camera ingestion."""


class NoFrameError(TabletCameraError):
    """No new frame arrived within the timeout (stream may still be healthy)."""


class StreamDisconnectedError(TabletCameraError):
    """The capture stream ended unexpectedly (scrcpy exited or stream broke)."""


# ---------------------------------------------------------------------------
# Tool discovery
# ---------------------------------------------------------------------------

def find_adb() -> Optional[str]:
    """Locate adb: $TABLET_CAMERA_ADB, PATH, then the standard SDK path."""
    candidate = os.environ.get("TABLET_CAMERA_ADB")
    if candidate and Path(candidate).is_file():
        return str(Path(candidate).resolve())
    found = shutil.which("adb")
    if found:
        return found
    sdk = Path.home() / "Android/Sdk/platform-tools/adb"
    if sdk.is_file():
        return str(sdk)
    return None


def find_scrcpy() -> Optional[str]:
    """Locate scrcpy: $TABLET_CAMERA_SCRCPY, PATH, then the setup-script dir."""
    candidate = os.environ.get("TABLET_CAMERA_SCRCPY")
    if candidate and Path(candidate).is_file():
        return str(Path(candidate).resolve())
    found = shutil.which("scrcpy")
    if found:
        return found
    if SCRCPY_INSTALL_ROOT.is_dir():
        hits = sorted(SCRCPY_INSTALL_ROOT.glob("scrcpy-linux-*/scrcpy"))
        if hits:
            return str(hits[-1].resolve())
    return None


def _run_capture(argv: List[str], timeout: float = 30.0) -> subprocess.CompletedProcess:
    return subprocess.run(
        argv, capture_output=True, text=True, timeout=timeout, check=False
    )


# ---------------------------------------------------------------------------
# Device queries (read-only, no pairing changes)
# ---------------------------------------------------------------------------

def ensure_device_connected(config: "StreamConfig") -> str:
    """Ensure the ADB serial is usable; connect first for tcp serials.

    Idempotent: uses the existing pairing, never re-pairs.
    Returns the serial.
    """
    adb = config.adb_path
    if adb is None:
        raise TabletCameraError(
            "adb not found; set TABLET_CAMERA_ADB, add adb to PATH, or install "
            "platform-tools under ~/Android/Sdk"
        )
    serial = config.serial
    if ":" in serial:  # tcp host:port -> connect is a no-op if already connected
        res = _run_capture([adb, "connect", serial])
        out = (res.stdout + res.stderr).strip()
        if "connected" not in out.lower():
            raise TabletCameraError(f"adb connect {serial} failed: {out}")
    state = _run_capture([adb, "-s", serial, "get-state"])
    if state.returncode != 0 or state.stdout.strip() != "device":
        raise TabletCameraError(
            f"ADB device {serial} not in 'device' state (got "
            f"{state.stdout.strip() or state.stderr.strip()!r}); connect it first"
        )
    return serial


def query_device_props(config: "StreamConfig") -> Dict[str, str]:
    adb, serial = config.adb_path, config.serial
    keys = {
        "model": "ro.product.model",
        "brand": "ro.product.brand",
        "manufacturer": "ro.product.manufacturer",
        "android_release": "ro.build.version.release",
        "android_sdk": "ro.build.version.sdk",
    }
    props: Dict[str, str] = {}
    for name, key in keys.items():
        res = _run_capture([adb, "-s", serial, "shell", "getprop", key])
        props[name] = res.stdout.strip()
    return props


def _parse_dumpsys_values(block: str, key: str) -> Optional[List[str]]:
    """Extract the [...] value lines following ``key (hex):`` in one HAL block."""
    pattern = re.compile(
        r"^\s*" + re.escape(key) + r"\s+\([0-9a-fA-F]+\):\s*\S+\s*\n\s*\[([^\]]*)\]",
        re.MULTILINE,
    )
    m = pattern.search(block)
    if not m:
        return None
    # dumpsys separates array elements with spaces and/or commas
    return [v for v in re.split(r"[,\s]+", m.group(1).strip()) if v]


def query_camera_metadata(config: "StreamConfig", camera_id: int) -> Dict[str, Any]:
    """Parse read-only camera characteristics from ``dumpsys media.camera``."""
    adb, serial = config.adb_path, config.serial
    res = _run_capture([adb, "-s", serial, "shell", "dumpsys", "media.camera"],
                       timeout=60.0)
    dump = res.stdout
    blocks = re.split(r"== Camera HAL device [^=]*?/internal/(\d+) [^=]*==", dump)
    block = None
    for i in range(1, len(blocks), 2):
        if int(blocks[i]) == camera_id:
            block = blocks[i + 1]
            break
    meta: Dict[str, Any] = {"camera_id": camera_id}
    if block is None:
        meta["warning"] = "camera block not found in dumpsys output"
        return meta

    def first(key: str) -> Optional[str]:
        vals = _parse_dumpsys_values(block, key)
        return vals[0] if vals else None

    meta["facing"] = first("android.lens.facing")
    meta["sensor_orientation_deg"] = _as_float(first("android.sensor.orientation"))
    meta["focal_length_mm"] = _as_float(
        (_parse_dumpsys_values(block, "android.lens.info.availableFocalLengths") or [None])[0]
    )
    size_vals = _parse_dumpsys_values(block, "android.sensor.info.physicalSize") or []
    meta["sensor_physical_size_mm"] = [_as_float(v) for v in size_vals] or None
    array = _parse_dumpsys_values(block, "android.sensor.info.pixelArraySize") or []
    meta["pixel_array_size_px"] = [int(float(v)) for v in array] or None
    # Android reports minimum focus distance in DIOPTERS (1/m); derive cm only
    # as a convenience, never echo diopters as cm.
    mfd_diopters = _as_float(first("android.lens.info.minimumFocusDistance"))
    meta["minimum_focus_distance_diopters"] = mfd_diopters
    meta["minimum_focus_distance_cm"] = (
        round(100.0 / mfd_diopters, 3) if mfd_diopters and mfd_diopters > 0 else None
    )
    meta["sensor_timestamp_source"] = first("android.sensor.info.timestampSource")
    intr = _parse_dumpsys_values(block, "android.lens.intrinsicCalibration") or []
    meta["hal_intrinsic_calibration_native_res"] = (
        [_as_float(v) for v in intr] or None
    )
    meta["notes"] = [
        "HAL intrinsic calibration (if present) applies to the native pixel "
        "array resolution only; it is vendor-provided and unverified. Real "
        "intrinsics at the chosen capture size require calibration.",
        _FOCUS_NOTE,
    ]
    return meta


def _as_float(value: Optional[str]) -> Optional[float]:
    try:
        return float(value)  # type: ignore[arg-type]
    except (TypeError, ValueError):
        return None


def query_scrcpy_cameras(config: "StreamConfig") -> Dict[str, Any]:
    """Ask scrcpy to enumerate cameras (facing, native size, fps ranges)."""
    scrcpy = config.scrcpy_path
    argv = [scrcpy, "-s", config.serial, "--list-cameras"]
    res = _run_capture(argv, timeout=60.0)
    cameras = re.findall(
        r"--camera-id=(\d+)\s+\((\w+),\s*([0-9x]+),\s*fps=\{([^}]*)\}"
        r"(?:,\s*zoom-range=\[([^\]]*)\])?\)",
        res.stdout + res.stderr,
    )
    listed = [
        {
            "camera_id": int(cid),
            "facing": facing,
            "max_size": size,
            "fps_options": [f.strip() for f in fps.split(",")],
            "zoom_range": zoom.strip() if zoom else None,
        }
        for cid, facing, size, fps, zoom in cameras
    ]
    if not listed:
        raise TabletCameraError(
            "scrcpy listed no cameras:\n" + (res.stdout + res.stderr).strip()
        )
    return {"cameras": listed}


def query_scrcpy_camera_sizes(config: "StreamConfig", camera_id: int) -> List[str]:
    scrcpy = config.scrcpy_path
    argv = [
        scrcpy, "-s", config.serial, "--video-source=camera",
        f"--camera-id={camera_id}", "--list-camera-sizes",
    ]
    res = _run_capture(argv, timeout=60.0)
    return re.findall(
        r"^\s*-\s*(\d+x\d+)\s*$",
        res.stdout + res.stderr,
        re.MULTILINE,
    )


def probe_clock(config: "StreamConfig", samples: int = 10) -> Dict[str, Any]:
    """Estimate device-uptime vs host-monotonic offset and ADB round-trip time.

    Labels are explicit: the device value is CLOCK_BOOTTIME-ish ``/proc/uptime``
    seconds; the host value is ``time.monotonic()``. Epochs differ (host boot
    vs device boot), the estimate is dominated by ``adb shell`` execution
    jitter (tens of ms), and there is no exposure-time anchor. Treat as a
    rough sanity bound only.
    """
    adb, serial = config.adb_path, config.serial
    recs = []
    for _ in range(samples):
        t0 = time.monotonic()
        res = _run_capture([adb, "-s", serial, "shell", "cat", "/proc/uptime"])
        t1 = time.monotonic()
        uptime = float(res.stdout.split()[0])
        recs.append({
            "rtt_s": t1 - t0,
            "host_mono_mid_s": (t0 + t1) / 2.0,
            "device_uptime_s": uptime,
            "offset_host_minus_device_s": (t0 + t1) / 2.0 - uptime,
        })
    rtts = sorted(r["rtt_s"] for r in recs)
    best = min(recs, key=lambda r: r["rtt_s"])
    offsets = [r["offset_host_minus_device_s"] for r in recs]
    return {
        "samples": samples,
        "rtt_min_s": rtts[0],
        "rtt_median_s": rtts[len(rtts) // 2],
        "offset_host_mono_minus_device_boottime_s_at_min_rtt": best[
            "offset_host_minus_device_s"
        ],
        "offset_mean_s": sum(offsets) / len(offsets),
        "offset_spread_s": max(offsets) - min(offsets),
        "clocks": {
            "host": "time.monotonic() (CLOCK_MONOTONIC, host boot epoch)",
            "device": "/proc/uptime seconds (device boot epoch, includes sleep)",
        },
        "caveats": [
            "Uncertainty is dominated by adb shell execution jitter "
            "(use rtt_min as the optimistic bound).",
            "Clock epochs differ; the offset is only meaningful within this "
            "pair of clocks, not wall time.",
            "No exposure/capture-time anchor; do not use to compute one-way "
            "camera latency.",
        ],
    }


# ---------------------------------------------------------------------------
# Stream
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class StreamConfig:
    """Capture configuration; everything is overridable from the CLI."""

    serial: str = DEFAULT_SERIAL
    adb_path: Optional[str] = None
    scrcpy_path: Optional[str] = None
    camera_id: int = 0
    camera_size: str = "1920x1080"
    camera_fps: int = 30
    video_bit_rate: str = "8M"
    video_codec: str = "h264"
    connect_timeout_s: float = 25.0
    frame_timeout_s: float = 10.0
    extra_scrcpy_args: tuple = field(default=())
    # Bounds for PyAV's open-time stream analysis (standard AVFormatContext
    # demux options; they limit how much is analyzed, never drop packets —
    # the first IDR is delivered intact). None = FFmpeg defaults.
    # Defaults are parent-measured optima: first-frame 1.536s vs 2.996s at
    # FFmpeg defaults, identical cadence (~30.0 Hz) and zero drops.
    open_probesize: Optional[int] = 32_768  # bytes
    open_analyze_duration: Optional[int] = 100_000  # microseconds

    def resolved(self) -> "StreamConfig":
        return StreamConfig(
            serial=self.serial,
            adb_path=self.adb_path or find_adb(),
            scrcpy_path=self.scrcpy_path or find_scrcpy(),
            camera_id=self.camera_id,
            camera_size=self.camera_size,
            camera_fps=self.camera_fps,
            video_bit_rate=self.video_bit_rate,
            video_codec=self.video_codec,
            connect_timeout_s=self.connect_timeout_s,
            frame_timeout_s=self.frame_timeout_s,
            extra_scrcpy_args=self.extra_scrcpy_args,
            open_probesize=self.open_probesize,
            open_analyze_duration=self.open_analyze_duration,
        )


@dataclass
class CameraFrame:
    """One decoded BGR frame with explicit timestamps.

    ``image`` is BGR uint8 of shape (H, W, 3) at the native capture size
    (no downscaling happens anywhere in this pipeline). See
    :data:`TIMESTAMP_SEMANTICS` for the exact meaning of the time fields.
    """

    image: np.ndarray
    sequence: int
    source_pts_s: Optional[float]
    source_time_base: Optional[str]
    host_recv_monotonic: float
    host_recv_utc: float

    @property
    def latest_age_s(self) -> float:
        return time.monotonic() - self.host_recv_monotonic


class _FdReader:
    """Minimal file-like wrapper handing a FIFO fd to PyAV.

    Replays the byte consumed by the readiness probe, then reads the fd
    directly. Does NOT own the fd: the decode loop closes it exactly once.
    """

    def __init__(self, fd: int, head: bytes = b"") -> None:
        self._fd = fd
        self._head = head

    def read(self, n: int) -> bytes:
        if self._head:
            out, self._head = self._head, b""
            if len(out) >= n:
                self._head = out[n:]
                return out[:n]
            return out + os.read(self._fd, n - len(out))
        return os.read(self._fd, n)

    def close(self) -> None:
        pass  # fd ownership stays with the decode loop

    def readable(self) -> bool:
        return True


class TabletCamera:
    """Latest-frame tablet camera stream. Use as a context manager.

    Typical::

        cam = TabletCamera(StreamConfig(camera_size="1920x1080"))
        cam.start()
        try:
            frame = cam.get_latest(timeout_s=1.0)
            process(frame.image)  # BGR, native size
        finally:
            cam.stop()
    """

    def __init__(self, config: StreamConfig) -> None:
        self.config = config.resolved()
        if self.config.scrcpy_path is None:
            raise TabletCameraError(
                "scrcpy not found; run 'bash "
                f"{SCRCPY_SETUP_SCRIPT}' or set TABLET_CAMERA_SCRCPY"
            )
        self._proc: Optional[subprocess.Popen] = None
        self._stderr_tail: List[str] = []
        self._cond = threading.Condition()
        self._slot: Optional[CameraFrame] = None
        self._last_returned_seq: int = -1
        self._decode_thread: Optional[threading.Thread] = None
        self._decode_error: Optional[BaseException] = None
        self._stopping = False
        # Owned by the decode thread between spawn and its finally block;
        # stop() only closes it if the thread never got the chance.
        self._fd: Optional[int] = None
        self._tmpdir: Optional[str] = None
        self.stats: Dict[str, Any] = {
            "frames_decoded": 0,
            "frames_returned": 0,
            "frames_dropped_unread": 0,
            "first_frame_delay_s": None,
            "stream_started_host_mono": None,
        }
        self.stream_info: Dict[str, Any] = {}

    # -- lifecycle ----------------------------------------------------------

    def start(self) -> None:
        """Connect ADB, spawn scrcpy camera capture, wait for the first frame.

        Readiness is detected from actual FIFO data (a nonblocking read
        returning real bytes), never from scrcpy log text. On any failure the
        process, FIFO, and temp dir are fully cleaned up before the error is
        re-raised.
        """
        try:
            self._start_impl()
        except BaseException:
            self.stop()
            raise

    def _start_impl(self) -> None:
        cfg = self.config
        ensure_device_connected(cfg)
        self._tmpdir = tempfile.mkdtemp(prefix="tablet_camera_")
        fifo_path = Path(self._tmpdir) / "camera.mkv"
        os.mkfifo(fifo_path)
        # Nonblocking read end held open before the writer exists so scrcpy
        # can never block on open, and so no decoder is started before data.
        self._fd = os.open(fifo_path, os.O_RDONLY | os.O_NONBLOCK)

        argv = [
            cfg.scrcpy_path, "-s", cfg.serial,
            "--video-source=camera", f"--camera-id={cfg.camera_id}",
            f"--camera-size={cfg.camera_size}", f"--camera-fps={cfg.camera_fps}",
            f"--video-codec={cfg.video_codec}",
            f"--video-bit-rate={cfg.video_bit_rate}",
            "--no-audio", "--no-window",
            f"--record={fifo_path}", "--record-format=mkv",
            *cfg.extra_scrcpy_args,
        ]
        t_start = time.monotonic()
        self.stats["stream_started_host_mono"] = t_start
        self._proc = subprocess.Popen(
            argv,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,  # merge all scrcpy logs into one pipe
            text=True,
        )
        threading.Thread(
            target=self._drain_output, name="scrcpy-output", daemon=True
        ).start()

        self._decode_thread = threading.Thread(
            target=self._decode_loop, name="tablet-camera-decode", daemon=True
        )
        self._decode_thread.start()

        # Await the first decoded frame; surface decode errors or timeout.
        deadline = time.monotonic() + cfg.frame_timeout_s
        with self._cond:
            while self.stats["frames_decoded"] == 0:
                if self._decode_error is not None:
                    raise self._wrap_decode_error()
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise NoFrameError(
                        f"no first frame within {cfg.frame_timeout_s}s:\n"
                        + "\n".join(self._stderr_tail)
                    )
                self._cond.wait(timeout=min(remaining, 0.1))
        self.stream_info["time_to_first_frame_s"] = (
            self.stats["first_frame_delay_s"]
        )

    def stop(self) -> None:
        """Stop capture, close the FIFO fd, and remove the temp dir. Idempotent."""
        self._stopping = True
        self._cleanup_process()
        if self._decode_thread is not None:
            self._decode_thread.join(timeout=3.0)
            self._decode_thread = None
        # Fallback: normally the decode thread closes its own fd in finally.
        fd, self._fd = self._fd, None
        if fd is not None:
            try:
                os.close(fd)
            except OSError:
                pass
        with self._cond:
            self._slot = None
        if self._tmpdir is not None:
            shutil.rmtree(self._tmpdir, ignore_errors=True)
            self._tmpdir = None

    def __enter__(self) -> "TabletCamera":
        if self._proc is None:
            self.start()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.stop()

    # -- frame access -------------------------------------------------------

    def get_latest(self, timeout_s: float = 1.0) -> CameraFrame:
        """Return the newest frame not yet returned, or raise ``NoFrameError``.

        Frames decoded while a previous frame awaited consumption are
        overwritten (counted in ``stats["frames_dropped_unread"]``); there
        is no unbounded backlog. The returned frame may already be old: check
        ``frame.latest_age_s`` before using it for control decisions.
        """
        deadline = time.monotonic() + timeout_s
        with self._cond:
            while True:
                if self._decode_error is not None and self._slot is None:
                    raise self._wrap_decode_error()
                frame = self._slot
                if frame is not None and frame.sequence > self._last_returned_seq:
                    self._last_returned_seq = frame.sequence
                    self.stats["frames_returned"] += 1
                    return frame
                if self._decode_error is not None:
                    # Stream ended; hand out the final frame if never returned.
                    raise self._wrap_decode_error()
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    age = None if frame is None else round(frame.latest_age_s, 3)
                    slot_unconsumed = int(
                        frame is not None
                        and frame.sequence > self._last_returned_seq
                    )
                    raise NoFrameError(
                        f"no new frame within {timeout_s}s; the latest-frame "
                        "slot holds at most 1 frame and older decoded frames "
                        "are dropped, not queued "
                        f"(slot_unconsumed={slot_unconsumed}, "
                        f"frames_returned={self.stats['frames_returned']}, "
                        "frames_dropped_unread="
                        f"{self.stats['frames_dropped_unread']}, "
                        f"latest_age_s={age}); stream may be stalled or too slow"
                    )
                self._cond.wait(timeout=min(remaining, 0.1))

    @property
    def latest_age_s(self) -> Optional[float]:
        with self._cond:
            return None if self._slot is None else self._slot.latest_age_s

    # -- internals ----------------------------------------------------------

    def _drain_output(self) -> None:
        """Accumulate merged scrcpy output (stdout+stderr) for error reports.

        Readiness is never derived from log text; the decode thread waits for
        actual FIFO bytes.
        """
        proc = self._proc
        assert proc is not None and proc.stdout is not None
        for line in proc.stdout:
            self._stderr_tail.append(line.rstrip())
            if len(self._stderr_tail) > 40:
                self._stderr_tail.pop(0)
        if proc.poll() is not None:
            # Loop ended because scrcpy died; decode-side waiters handle it.
            with self._cond:
                self._cond.notify_all()

    def _decode_loop(self) -> None:
        fd = self._fd
        assert fd is not None
        try:
            try:
                import av  # lazy: only the decode path needs PyAV
            except ImportError as exc:
                raise TabletCameraError(
                    "PyAV is required for decoding (pixi/pip package 'av'): "
                    f"{exc}"
                ) from exc

            # Wait for actual stream bytes on the FIFO before starting the
            # decoder (writer attached; never rely on log text). A read of
            # b'' means either no writer yet or the writer died; distinguish
            # via the process state and keep polling.
            deadline = time.monotonic() + self.config.connect_timeout_s
            head = b""
            while True:
                if self._stopping:
                    return
                readable, _, _ = select.select([fd], [], [], 0.1)
                if readable:
                    head = os.read(fd, 1)
                    if head:
                        break
                    time.sleep(0.05)  # pre-writer EOF; avoid busy spin
                if self._proc is not None and self._proc.poll() is not None:
                    raise StreamDisconnectedError(
                        "scrcpy exited before producing stream data:\n"
                        + "\n".join(self._stderr_tail)
                    )
                if time.monotonic() > deadline:
                    raise TabletCameraError(
                        f"timed out after {self.config.connect_timeout_s}s "
                        "waiting for camera stream data:\n"
                        + "\n".join(self._stderr_tail)
                    )
            # Real data available: switch to blocking and hand the fd (plus
            # the byte consumed by the readiness probe) to PyAV. Bounds on
            # open-time analysis are standard demux options: they cap how
            # much is analyzed, they do not drop packets (the first IDR is
            # delivered intact).
            os.set_blocking(fd, True)
            reader = _FdReader(fd, head)
            open_options: Dict[str, str] = {}
            if self.config.open_probesize:
                open_options["probesize"] = str(self.config.open_probesize)
            if self.config.open_analyze_duration:
                open_options["analyzeduration"] = str(
                    self.config.open_analyze_duration
                )
            container = av.open(
                reader, format="matroska",
                options=open_options or None,
            )
            try:
                stream = container.streams.video[0]
                self.stream_info.update({
                    "codec": stream.codec_context.name,
                    "width": stream.codec_context.width,
                    "height": stream.codec_context.height,
                    "average_rate": (
                        float(stream.average_rate) if stream.average_rate else None
                    ),
                    "time_base": (
                        str(stream.time_base) if stream.time_base else None
                    ),
                    "pix_fmt": stream.codec_context.pix_fmt,
                })
                tb = stream.time_base  # fraction in SECONDS (e.g. 1/1000)
                for frame in container.decode(stream):
                    host_rx = time.monotonic()
                    image = frame.to_ndarray(format="bgr24")
                    with self._cond:
                        if self._stopping:
                            break
                        seq = self.stats["frames_decoded"]
                        cam_frame = CameraFrame(
                            image=image,
                            sequence=seq,
                            source_pts_s=(
                                float(frame.pts * tb) if
                                (frame.pts is not None and tb is not None) else None
                            ),
                            source_time_base=str(tb) if tb else None,
                            host_recv_monotonic=host_rx,
                            host_recv_utc=time.time(),
                        )
                        if (
                            self._slot is not None
                            and self._slot.sequence > self._last_returned_seq
                        ):
                            self.stats["frames_dropped_unread"] += 1
                        self._slot = cam_frame
                        self.stats["frames_decoded"] += 1
                        if self.stats["first_frame_delay_s"] is None:
                            self.stats["first_frame_delay_s"] = (
                                host_rx - self.stats["stream_started_host_mono"]
                            )
                        self._cond.notify_all()
                # Decode iteration ended: a normal stop returns quietly;
                # anything else is an unexpected disconnect.
                if self._stopping:
                    return
                rc = self._proc.poll() if self._proc is not None else None
                raise StreamDisconnectedError(
                    "capture stream ended before stop was requested "
                    f"(scrcpy exit code {rc}):\n"
                    + "\n".join(self._stderr_tail)
                )
            finally:
                try:
                    container.close()
                except Exception:
                    pass
                # The raw fd is closed exactly once, in the outer finally.
        except BaseException as exc:  # noqa: BLE001 - propagated to consumers
            with self._cond:
                self._decode_error = exc
                self._cond.notify_all()
        finally:
            if self._fd is not None:
                self._fd = None
                try:
                    os.close(fd)
                except OSError:
                    pass
            with self._cond:
                self._cond.notify_all()

    def _wrap_decode_error(self) -> BaseException:
        err = self._decode_error
        assert err is not None
        tail = "\n".join(self._stderr_tail)
        if isinstance(err, TabletCameraError):
            return err
        return StreamDisconnectedError(f"decode stream failed: {err}\n{tail}")

    def _cleanup_process(self) -> None:
        proc, self._proc = self._proc, None
        if proc is None:
            return
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=5.0)
        if proc.stdout is not None:
            proc.stdout.close()


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def _add_common_args(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--serial", default=DEFAULT_SERIAL,
                        help="ADB serial (default %(default)s)")
    parser.add_argument("--adb", default=None, help="Path to adb")
    parser.add_argument("--scrcpy", default=None, help="Path to scrcpy")
    parser.add_argument("--camera-id", type=int, default=0,
                        help="Device camera id (default %(default)s)")
    parser.add_argument("--camera-size", default="1920x1080",
                        help="Native capture size WxH, no downscaling "
                             "(default %(default)s)")
    parser.add_argument("--camera-fps", type=int, default=30,
                        help="Camera capture fps (default %(default)s)")
    parser.add_argument("--bit-rate", default="8M",
                        help="Video bit rate, e.g. 8M (default %(default)s)")
    parser.add_argument("--codec", default="h264", help="Video codec "
                        "(default %(default)s)")
    parser.add_argument("--open-probesize", type=int, default=32_768,
                        help="AVFormatContext probesize in bytes for PyAV "
                             "open-time analysis; 0 = FFmpeg default "
                             "(default %(default)s)")
    parser.add_argument("--open-analyze-duration", type=int, default=100_000,
                        help="AVFormatContext analyzeduration in microseconds "
                             "for PyAV open-time analysis; 0 = FFmpeg default "
                             "(default %(default)s)")


def _config_from_args(args: argparse.Namespace) -> StreamConfig:
    return StreamConfig(
        serial=args.serial,
        adb_path=args.adb,
        scrcpy_path=args.scrcpy,
        camera_id=args.camera_id,
        camera_size=args.camera_size,
        camera_fps=args.camera_fps,
        video_bit_rate=args.bit_rate,
        video_codec=args.codec,
        open_probesize=args.open_probesize or None,
        open_analyze_duration=args.open_analyze_duration or None,
    )


def _tool_versions(config: StreamConfig) -> Dict[str, Any]:
    out: Dict[str, Any] = {"adb_path": config.adb_path,
                           "scrcpy_path": config.scrcpy_path}
    if config.scrcpy_path:
        res = _run_capture([config.scrcpy_path, "--version"])
        out["scrcpy_version"] = res.stdout.splitlines()[0] if res.stdout else None
    return out


def inspect_cli(args: argparse.Namespace) -> int:
    config = _config_from_args(args).resolved()
    ensure_device_connected(config)
    report: Dict[str, Any] = {
        "device_serial": config.serial,
        "device": query_device_props(config),
        "tools": _tool_versions(config),
        "cameras": query_scrcpy_cameras(config)["cameras"],
        "timestamp_semantics": TIMESTAMP_SEMANTICS,
    }
    meta = query_camera_metadata(config, args.camera_id)
    report["selected_camera"] = meta
    sizes = query_scrcpy_camera_sizes(config, args.camera_id)
    report["selected_camera"]["native_sizes"] = sizes
    for res in (["1920x1080", "1280x720", "960x720"]):
        report["selected_camera"][f"supports_{res}"] = res in sizes
    if args.json:
        Path(args.json).write_text(json.dumps(report, indent=2) + "\n")
        print(f"wrote {args.json}")
    print(json.dumps(report, indent=2))
    return 0


def probe_clock_cli(args: argparse.Namespace) -> int:
    config = _config_from_args(args).resolved()
    ensure_device_connected(config)
    report = probe_clock(config, samples=args.samples)
    print(json.dumps(report, indent=2))
    return 0


def _detect_aruco(image: np.ndarray, detector: "cv2.aruco.ArucoDetector"):  # type: ignore[name-defined]
    import cv2

    corners, ids, _ = detector.detectMarkers(image)
    if ids is None:
        return None, None
    return ids.flatten().tolist(), [c.reshape(-1, 2).tolist() for c in corners]


def capture_cli(args: argparse.Namespace) -> int:
    import cv2

    if (args.seconds is None) == (args.frames is None):
        raise TabletCameraError("specify exactly one of --seconds or --frames")
    config = _config_from_args(args).resolved()
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)

    detector = None
    if args.detect_aruco:
        dictionary = cv2.aruco.getPredefinedDictionary(
            getattr(cv2.aruco, args.aruco_dict)
        )
        detector = cv2.aruco.ArucoDetector(dictionary)

    frames_meta: List[Dict[str, Any]] = []
    stats_snapshot: Dict[str, Any] = {}
    stream_info: Dict[str, Any] = {}
    requested = {
        "camera_id": config.camera_id,
        "camera_size": config.camera_size,
        "camera_fps": config.camera_fps,
        "video_bit_rate": config.video_bit_rate,
        "video_codec": config.video_codec,
        "serial": config.serial,
        # PyAV open-time analysis bounds actually used (None = FFmpeg
        # default); with tight bounds actual_stream.average_rate may be
        # None — reported as-is, never filled with a nominal fps.
        "open_probesize_bytes": config.open_probesize,
        "open_analyze_duration_us": config.open_analyze_duration,
    }
    with TabletCamera(config) as cam:
        stream_info = dict(cam.stream_info)
        target_frames = args.frames
        deadline = (
            None if target_frames is not None
            else time.monotonic() + args.seconds
        )
        print(
            f"capturing to {output} "
            f"(frames={target_frames or 'unbounded'}, seconds={args.seconds})"
        )
        while True:
            try:
                frame = cam.get_latest(timeout_s=config.frame_timeout_s)
            except NoFrameError as exc:
                print(f"warning: {exc}", file=sys.stderr)
                break
            png_path = output / f"frame_{frame.sequence:06d}.png"
            if not cv2.imwrite(str(png_path), frame.image):
                raise TabletCameraError(f"failed to write {png_path}")
            record: Dict[str, Any] = {
                "sequence": frame.sequence,
                "source_pts_s": frame.source_pts_s,
                "source_time_base": frame.source_time_base,
                "host_recv_monotonic": frame.host_recv_monotonic,
                "host_recv_utc": datetime.fromtimestamp(
                    frame.host_recv_utc, tz=timezone.utc
                ).isoformat(timespec="milliseconds"),
                "width": int(frame.image.shape[1]),
                "height": int(frame.image.shape[0]),
                "aruco": None,
            }
            if detector is not None:
                ids, corners = _detect_aruco(frame.image, detector)
                record["aruco"] = {"marker_ids": ids, "corners_px": corners}
                annotated = frame.image.copy()
                cv2.aruco.drawDetectedMarkers(
                    annotated,
                    # drawDetectedMarkers expects (4,1,2) float corners
                    [np.asarray(c, dtype=np.float32).reshape(4, 1, 2)
                     for c in corners] if corners else [],
                    np.array(ids, dtype=np.int32).reshape(-1, 1) if ids else None,
                )
                cv2.imwrite(str(output / f"frame_{frame.sequence:06d}_annotated.png"),
                            annotated)
            frames_meta.append(record)
            done = (
                target_frames is not None and len(frames_meta) >= target_frames
            ) or (deadline is not None and time.monotonic() >= deadline)
            if done:
                break
        stats_snapshot = dict(cam.stats)
        if cam.latest_age_s is not None:
            stats_snapshot["latest_age_s"] = cam.latest_age_s

    h, w = (frames_meta[-1]["height"], frames_meta[-1]["width"]) if frames_meta \
        else (None, None)
    metadata = {
        "schema_version": 1,
        "created_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "output_dir": str(output),
        "pipeline": {
            "transport": "scrcpy camera2 capture -> H.264 -> matroska via host "
                         "FIFO -> PyAV decode -> latest-frame slot",
            "downscaling": "none; frames saved at native capture size",
        },
        "requested": requested,
        "actual_stream": stream_info,
        "tools": _tool_versions(config),
        "device": {
            "serial": config.serial,
            **query_device_props(config),
        },
        "camera": query_camera_metadata(config, config.camera_id),
        "timestamp_semantics": TIMESTAMP_SEMANTICS,
        "session_stats": {
            **stats_snapshot,
            "frames_saved": len(frames_meta),
            "actual_frame_size_wh": [w, h],
        },
        "frames": frames_meta,
    }
    meta_path = output / "metadata.json"
    meta_path.write_text(json.dumps(metadata, indent=2) + "\n")

    if frames_meta:
        pts0 = frames_meta[0]["source_pts_s"]
        pts1 = frames_meta[-1]["source_pts_s"]
        span_s = (pts1 - pts0) if (pts0 is not None and pts1 is not None) else 0.0
        fps_pts = (len(frames_meta) - 1) / span_s if span_s > 0 else float("nan")
        print(
            f"saved {len(frames_meta)} frames ({w}x{h}) to {output}; "
            f"source_pts span {pts0:.2f}..{pts1:.2f} s -> {fps_pts:.1f} fps; "
            f"frames_dropped_unread={stats_snapshot['frames_dropped_unread']}; "
            f"metadata: {meta_path}"
        )
    else:
        print("no frames captured; see stderr", file=sys.stderr)
        return 1
    return 0


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        prog="python -m finger_sim.tablet_camera",
        description="Tablet camera inspection and low-latency capture "
                    "(scrcpy camera source + PyAV; see module docstring for "
                    "timestamp and drop semantics).",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_inspect = sub.add_parser("inspect", help="Report device, cameras, sizes, "
                               "lens metadata, and timestamp semantics")
    _add_common_args(p_inspect)
    p_inspect.add_argument("--json", default=None,
                           help="Also write the report to this JSON path")
    p_inspect.set_defaults(func=inspect_cli)

    p_clock = sub.add_parser("probe-clock", help="Estimate device-vs-host "
                             "clock offset with explicit uncertainty")
    _add_common_args(p_clock)
    p_clock.add_argument("--samples", type=int, default=10)
    p_clock.set_defaults(func=probe_clock_cli)

    p_cap = sub.add_parser("capture", help="Capture native-size BGR frames + "
                           "metadata.json")
    _add_common_args(p_cap)
    p_cap.add_argument("--output", required=True,
                       help="Directory for PNG frames and metadata.json")
    p_cap.add_argument("--seconds", type=float, default=None,
                       help="Stop after this many seconds of frames")
    p_cap.add_argument("--frames", type=int, default=None,
                       help="Stop after this many frames")
    p_cap.add_argument("--detect-aruco", action="store_true",
                       help="Also run ArUco detection and save annotated "
                            "copies (no intrinsics needed)")
    p_cap.add_argument("--aruco-dict", default="DICT_4X4_50",
                       help="cv2.aruco predefined dictionary name")
    p_cap.set_defaults(func=capture_cli)

    args = parser.parse_args(argv)
    try:
        return args.func(args)
    except TabletCameraError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
