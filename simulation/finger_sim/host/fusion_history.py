"""Fixed-lag fusion host: chronological IMU plus delayed vision into the
existing :class:`~finger_sim.ekf.JointEkf`.

The live rig produces two asynchronous measurement streams on one host clock:

* a foreground serial IMU stream pushed promptly in nondecreasing host time,
* a slow visual solve stamped with the camera capture time but arriving late
  (detection plus solve latency).

A Kalman filter must apply measurements in time order, so a late visual
measurement can never be pushed onto the already-advanced live filter.
``FixedLagFusion`` keeps a bounded history of applied events (IMU packet
batches and visual measurements) plus periodic snapshots of the EKF's
mutable filter state.  A delayed visual measurement is inserted at its
capture timestamp, the newest valid snapshot boundary at or before that time
is restored into the SAME ``JointEkf`` instance, and every retained event
after the boundary is replayed in deterministic order (IMU precedes vision at
identical timestamps).  Every snapshot boundary the replay passes through is
re-captured, so each retained boundary always remains an exact canonical
prefix of the current event set and later insertions keep replaying
correctly.

Replay applies exactly the operations the live path applied -- same order,
same ``dt`` partitions, same measurement data -- so the fused state,
covariance and EKF diagnostic counters are bitwise identical to what
chronological delivery would have produced.  Nothing is ever applied twice:
a restored snapshot carries the EKF counters back together with the state,
and replay re-increments them from there.

History bound
-------------
``history_s`` is the replay window.  Events at or before the newest snapshot
at or before ``now - history_s`` are collapsed into that base snapshot and
dropped; measurements at or before the discarded base time are rejected
explicitly (``vision_too_old``) rather than silently ignored.  The retained
span may exceed ``history_s`` by at most one snapshot interval.

Rejections (counted in ``diagnostics()["rejected"]``, never applied):

* ``vision_too_old`` / ``vision_future_timestamp`` -- outside the retained
  window,
* ``vision_duplicate_id`` -- measurement id already inserted (still retained,
  or retired into the bounded tombstone ring after its event was collapsed),
* ``vision_invalid_measurement`` / ``vision_invalid_covariance`` /
  ``vision_invalid_obs_rank`` / ``vision_invalid_measurement_id`` /
  ``vision_invalid_timestamp`` -- nonfinite or ill-formed input data,
* ``imu_nonmonotonic_timestamp`` -- ``push_imu`` requires finite,
  nondecreasing host timestamps and raises ``ValueError`` (counted before
  raising),
* ``imu_invalid_packet`` / ``imu_unknown_sensor`` -- packet dropped before it
  can reach the EKF.

Caller responsibilities: supply a calibrated ``JointEkf`` (mounts, biases,
noise sigmas), align source clocks to the host clock BEFORE pushing (this
class never estimates clock offsets), supply the vision solver's measurement
covariance, and disable the EKF's unconditioned huge-jump reset policy where
inappropriate through the EKF's own configuration.  There is no per-camera
model and no transport dependency in this class.  Pushes may come from
different threads (serial foreground, visual worker); an internal lock
serializes them against ``diagnostics()``.
"""

from __future__ import annotations

import bisect
import math
import threading
from collections import deque
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from ..ekf import JointEkf

__all__ = ["FixedLagFusion"]

# Snapshots roughly every quarter second keep both the replay span of a
# delayed insertion and the snapshot memory small and bounded for any lag
# inside the window.
_SNAPSHOT_INTERVAL_S = 0.25
# Bounded memory of measurement ids whose events were collapsed into the base
# snapshot; re-delivery of those frames still reports ``vision_duplicate_id``
# until the tombstone ring wraps.
_MAX_RETIRED_IDS = 4096

# Canonical event order: IMU precedes vision at identical timestamps.
_ORDER_IMU = 0
_ORDER_VISION = 1


def _coerce_timestamp(value: Any) -> float:
    """Convert to a finite float or raise ``ValueError``."""
    try:
        ts = float(value)
    except (TypeError, ValueError):
        raise ValueError(f"timestamp must be a finite number, got {value!r}") from None
    if not math.isfinite(ts):
        raise ValueError(f"timestamp must be finite, got {value!r}")
    return ts


def _capture_filter_state(ekf: JointEkf) -> Dict[str, Any]:
    """Copy exactly the mutable filter state.

    Kinematics, assignments and configuration are static and shared; only
    ``x``, ``P``, ``_initialized``, ``counts``, ``last_vision_ok``,
    ``last_notes`` and ``_last_mahal`` change during prediction/update.
    """
    return {
        "x": ekf.x.copy(),
        "P": ekf.P.copy(),
        "_initialized": bool(ekf._initialized),
        "counts": dict(ekf.counts),
        "last_vision_ok": bool(ekf.last_vision_ok),
        "last_notes": list(ekf.last_notes),
        "_last_mahal": ekf._last_mahal,
    }


def _restore_filter_state(ekf: JointEkf, state: Dict[str, Any]) -> None:
    ekf.x = state["x"].copy()
    ekf.P = state["P"].copy()
    ekf._initialized = state["_initialized"]
    ekf.counts = dict(state["counts"])
    ekf.last_vision_ok = state["last_vision_ok"]
    ekf.last_notes = list(state["last_notes"])
    ekf._last_mahal = state["_last_mahal"]


class FixedLagFusion:
    """Bounded-history delayed-measurement replay around ONE ``JointEkf``.

    See the module docstring for the replay algorithm, rejection reasons and
    caller responsibilities.
    """

    def __init__(self, ekf: JointEkf, timestamp_s: float, history_s: float = 8.0):
        if not isinstance(ekf, JointEkf):
            raise TypeError(
                "FixedLagFusion replays into the caller's JointEkf instance, "
                f"got {type(ekf).__name__}")
        ts = _coerce_timestamp(timestamp_s)
        hs = _coerce_timestamp(history_s)
        if hs <= 0.0:
            raise ValueError(f"history_s must be > 0, got {history_s!r}")
        self.ekf = ekf
        self._history_s = hs
        self._snapshot_interval_s = max(min(_SNAPSHOT_INTERVAL_S, hs / 4.0), 1e-3)
        self._lock = threading.RLock()
        # Live fusion time; only push_imu advances it.
        self._now_s = ts
        # Base snapshot boundary.  Until the first prune it is the constructor
        # state and covers strictly BEFORE its time (events at that exact time
        # are still insertable); after any prune it is a real end-of-timeline
        # snapshot and covers its own time inclusively.
        self._base_time_s = ts
        self._base_inclusive = False
        self._base_state = _capture_filter_state(ekf)
        self._events: List[Dict[str, Any]] = []
        self._keys: List[Tuple[float, int, int]] = []
        self._snapshots: List[Dict[str, Any]] = []
        self._last_snapshot_s = ts
        self._vision_ids: Dict[str, float] = {}
        self._retired_ids: deque = deque(maxlen=_MAX_RETIRED_IDS)
        self._seq = 0
        self._rejected: Dict[str, int] = {}
        self._replays = 0
        self._events_replayed = 0
        self._last_vision_id: Optional[str] = None
        self._last_vision_accepted: Optional[bool] = None

    # ------------------------------------------------------------------ #
    @property
    def now_s(self) -> float:
        """Latest accepted host time (advanced only by ``push_imu``)."""
        with self._lock:
            return self._now_s

    @property
    def history_s(self) -> float:
        return self._history_s

    # ------------------------------------------------------------------ #
    def push_imu(self, timestamp_s: float,
                 packets: Sequence[Dict[str, Any]]) -> None:
        """Apply one chronological IMU batch at a host-aligned timestamp.

        ``timestamp_s`` must be finite and nondecreasing across calls; a
        violation raises ``ValueError`` (a host clock jump must be loud, not
        silently fused).  ``packets`` are ``{"name", "gyro", "gate"}`` dicts
        in the existing ``JointEkf.update_imu`` format; per-packet problems
        are dropped and recorded, never forwarded.  Empty ``packets`` store a
        pure time marker so later replays keep the identical ``dt``
        partition.  Trims the bounded history afterwards.
        """
        with self._lock:
            ts = _coerce_timestamp(timestamp_s)
            if ts < self._now_s:
                self._bump("imu_nonmonotonic_timestamp")
                raise ValueError(
                    f"push_imu timestamp {ts:.6f}s precedes fusion time "
                    f"{self._now_s:.6f}s; host timestamps must be nondecreasing")
            valid, invalid, unknown = self._validated_packets(packets)
            if invalid:
                self._rejected["imu_invalid_packet"] = (
                    self._rejected.get("imu_invalid_packet", 0) + invalid)
            if unknown:
                self._rejected["imu_unknown_sensor"] = (
                    self._rejected.get("imu_unknown_sensor", 0) + unknown)
            self._seq += 1
            key = (ts, _ORDER_IMU, self._seq)
            idx = bisect.bisect_right(self._keys, key)
            event = {"key": key, "t": ts, "kind": "imu", "packets": valid}
            if idx == len(self._events):
                # Common path: event appends at the live end.
                self.ekf.last_notes.clear()
                dt = ts - self._now_s
                if dt > 0.0:
                    self.ekf.predict(dt)
                self.ekf.update_imu(valid)
                self._now_s = ts
                self._events.append(event)
                self._keys.append(key)
            else:
                # Degenerate collision: vision events at exactly this host
                # timestamp were already applied live, and canonical order
                # puts this IMU batch first.  Insert at the canonical
                # position and replay so the live state stays canonical.
                self._events.insert(idx, event)
                self._keys.insert(idx, key)
                self._replay_after_insertion(event)
            self._maybe_snapshot()
            self._prune()

    # ------------------------------------------------------------------ #
    def push_vision(self, timestamp_s: float, q_meas: Any, covariance: Any,
                    obs_rank: int, measurement_id: str) -> bool:
        """Insert a delayed visual joint measurement at its capture time.

        Returns whether this newly inserted visual update was accepted by the
        EKF (after replay).  Rejections -- too old, future, duplicate frame
        id, nonfinite data, invalid covariance or observability rank -- leave
        the filter bitwise untouched and are recorded in ``diagnostics()``.
        """
        with self._lock:
            n = self.ekf.n
            try:
                ts = _coerce_timestamp(timestamp_s)
            except ValueError:
                return self._reject("vision_invalid_timestamp")
            try:
                z = np.asarray(q_meas, dtype=float).reshape(-1)
            except (TypeError, ValueError):
                return self._reject("vision_invalid_measurement")
            if z.size != n or not np.all(np.isfinite(z)):
                return self._reject("vision_invalid_measurement")
            try:
                cov = np.asarray(covariance, dtype=float).reshape(n, n)
            except (TypeError, ValueError):
                return self._reject("vision_invalid_covariance")
            if not np.all(np.isfinite(cov)):
                return self._reject("vision_invalid_covariance")
            if not np.allclose(cov, cov.T, rtol=1e-8, atol=1e-12):
                return self._reject("vision_invalid_covariance")
            cov = 0.5 * (cov + cov.T)
            try:
                if float(np.linalg.eigvalsh(cov)[0]) < -1e-12:
                    return self._reject("vision_invalid_covariance")
            except np.linalg.LinAlgError:
                return self._reject("vision_invalid_covariance")
            if (isinstance(obs_rank, (bool, np.bool_))
                    or not isinstance(obs_rank, (int, np.integer))
                    or not 1 <= int(obs_rank) <= n):
                return self._reject("vision_invalid_obs_rank")
            if not isinstance(measurement_id, str) or not measurement_id:
                return self._reject("vision_invalid_measurement_id")
            if ts > self._now_s:
                return self._reject("vision_future_timestamp")
            if ts < self._base_time_s or (ts == self._base_time_s
                                          and self._base_inclusive):
                return self._reject("vision_too_old")
            if measurement_id in self._vision_ids or measurement_id in self._retired_ids:
                return self._reject("vision_duplicate_id")

            z = z.copy()
            cov = cov.copy()
            self._seq += 1
            key = (ts, _ORDER_VISION, self._seq)
            event = {"key": key, "t": ts, "kind": "vision", "q_meas": z,
                     "cov": cov, "obs_rank": int(obs_rank),
                     "id": measurement_id, "accepted": None}
            idx = bisect.bisect_right(self._keys, key)
            self._events.insert(idx, event)
            self._keys.insert(idx, key)
            self._vision_ids[measurement_id] = ts
            if idx == len(self._events) - 1 and ts == self._now_s:
                # On-time frame: the live prefix already equals the canonical
                # prefix, so the update applies directly without a replay.
                event["accepted"] = bool(
                    self.ekf.update_vision(z, cov, event["obs_rank"]))
            else:
                self._replay_after_insertion(event)
            accepted = event["accepted"]
            self._last_vision_id = measurement_id
            self._last_vision_accepted = accepted
            self._maybe_snapshot()
            self._prune()
            return bool(accepted)

    # ------------------------------------------------------------------ #
    def diagnostics(self) -> Dict[str, Any]:
        """Fusion-layer status: latest time, lag, rejections, replay counts
        and history occupancy.  EKF-level detail remains available through
        ``self.ekf.diagnostics()``."""
        with self._lock:
            n_imu = n_vis = vis_ok = vis_rej = 0
            for event in self._events:
                if event["kind"] == "imu":
                    n_imu += 1
                else:
                    n_vis += 1
                    if event["accepted"] is True:
                        vis_ok += 1
                    elif event["accepted"] is False:
                        vis_rej += 1
            last_event_s = (self._events[-1]["t"] if self._events
                            else self._base_time_s)
            return {
                "schema": "finger-fusion-history-diagnostics-1",
                "now_s": self._now_s,
                "history_s": self._history_s,
                "snapshot_interval_s": self._snapshot_interval_s,
                "base_time_s": self._base_time_s,
                "last_event_s": last_event_s,
                "lag_s": self._now_s - last_event_s,
                "retained_s": self._now_s - self._base_time_s,
                "events": {"imu": n_imu, "vision": n_vis,
                           "total": n_imu + n_vis},
                "snapshots": len(self._snapshots),
                "vision_accepted": vis_ok,
                "vision_rejected": vis_rej,
                "tracked_measurement_ids": len(self._vision_ids),
                "retired_measurement_ids": len(self._retired_ids),
                "rejected": dict(self._rejected),
                "replays": self._replays,
                "events_replayed": self._events_replayed,
                "last_vision_id": self._last_vision_id,
                "last_vision_accepted": self._last_vision_accepted,
            }

    # ------------------------------------------------------------------ #
    # internals
    # ------------------------------------------------------------------ #
    def _validated_packets(self, packets: Sequence[Dict[str, Any]],
                           ) -> Tuple[List[Dict[str, Any]], int, int]:
        """Admit only well-formed packets for known sensors.

        The EKF's own gating stays responsible for measurement plausibility;
        this check only guarantees ``update_imu`` never sees a wrong shape or
        nonfinite value (it would either raise mid-replay or silently no-op).
        """
        if packets is None:
            raise ValueError("packets must be a sequence of dicts, got None")
        try:
            items = list(packets)
        except TypeError:
            raise ValueError("packets must be a sequence of dicts") from None
        known = {a.name for a in self.ekf.assignments}
        valid: List[Dict[str, Any]] = []
        invalid = unknown = 0
        for packet in items:
            if not isinstance(packet, dict):
                invalid += 1
                continue
            name = packet.get("name")
            if not isinstance(name, str) or not name:
                invalid += 1
                continue
            out: Dict[str, Any] = {"name": name, "gyro": None, "gate": None}
            ok = True
            for field in ("gyro", "gate"):
                raw = packet.get(field)
                if raw is None:
                    continue
                try:
                    arr = np.asarray(raw, dtype=float).reshape(3)
                except (TypeError, ValueError):
                    ok = False
                    break
                if not np.all(np.isfinite(arr)):
                    ok = False
                    break
                out[field] = arr
            if not ok:
                invalid += 1
                continue
            if name not in known:
                unknown += 1
                continue
            valid.append(out)
        return valid, invalid, unknown

    def _boundaries(self) -> List[Tuple[float, Dict[str, Any], bool, Any]]:
        """Snapshot boundaries in ascending time: base first, then the
        spaced snapshots.  The fourth element is the snapshot dict to refresh
        (``None`` for the base, which is never refreshed here)."""
        bnds = [(self._base_time_s, self._base_state, self._base_inclusive, None)]
        bnds += [(snap["t"], snap["state"], True, snap) for snap in self._snapshots]
        return bnds

    def _replay_after_insertion(self, event: Dict[str, Any]) -> None:
        """Restore the newest valid boundary at/before ``event`` time and
        deterministically replay the retained timeline through ``now``.

        A boundary is valid when it holds the exact canonical prefix strictly
        before the insertion (or, for a vision event sorting after every
        event at its own timestamp, inclusively at it).  Boundaries at or
        after the insertion time predate it, so the replay re-captures each
        one it passes; that keeps every retained boundary an exact canonical
        prefix for the CURRENT event set, which is what makes later
        insertions replay correctly too.
        """
        bnds = self._boundaries()
        t = event["t"]
        restore = 0
        for i, (bt, _state, incl, _obj) in enumerate(bnds):
            if bt < t or (bt == t and (not incl or event["kind"] == "vision")):
                restore = i
            else:
                break
        restore_t, restore_state, restore_inclusive, _obj = bnds[restore]
        _restore_filter_state(self.ekf, restore_state)
        self._replays += 1

        pending = []
        for i in range(restore, len(bnds)):
            bt, _s, _incl, obj = bnds[i]
            if bt >= t and obj is not None:
                pending.append((bt, obj))
        pi = 0
        prev = restore_t
        applied = 0
        for other in self._events:
            if other is not event and (
                    other["t"] < restore_t
                    or (other["t"] == restore_t and restore_inclusive)):
                continue  # already contained in the restored boundary
            while pi < len(pending) and pending[pi][0] < other["t"]:
                pending[pi][1]["state"] = _capture_filter_state(self.ekf)
                pi += 1
            if other["kind"] == "imu":
                self.ekf.last_notes.clear()
            dt = other["t"] - prev
            if dt > 0.0:
                self.ekf.predict(dt)
            prev = other["t"]
            if other["kind"] == "imu":
                self.ekf.update_imu(other["packets"])
            else:
                other["accepted"] = bool(self.ekf.update_vision(
                    other["q_meas"], other["cov"], other["obs_rank"]))
            applied += 1
        while pi < len(pending):
            pending[pi][1]["state"] = _capture_filter_state(self.ekf)
            pi += 1
        if prev < self._now_s:
            self.ekf.predict(self._now_s - prev)
        self._events_replayed += applied

    def _maybe_snapshot(self) -> None:
        if self._now_s - self._last_snapshot_s >= self._snapshot_interval_s:
            self._snapshots.append({"t": self._now_s,
                                    "state": _capture_filter_state(self.ekf)})
            self._last_snapshot_s = self._now_s

    def _prune(self) -> None:
        """Collapse events at/before the newest snapshot at or before
        ``now - history_s`` into that base snapshot and drop them."""
        cutoff = self._now_s - self._history_s
        advance = -1
        for i, snap in enumerate(self._snapshots):
            if snap["t"] <= cutoff:
                advance = i
            else:
                break
        if advance < 0:
            return
        base = self._snapshots[advance]
        self._base_time_s = base["t"]
        self._base_state = base["state"]
        self._base_inclusive = True
        del self._snapshots[:advance + 1]
        drop = 0
        while drop < len(self._events) and self._events[drop]["t"] <= self._base_time_s:
            event = self._events[drop]
            if event["kind"] == "vision":
                self._vision_ids.pop(event["id"], None)
                self._retired_ids.append(event["id"])
            drop += 1
        if drop:
            del self._events[:drop]
            del self._keys[:drop]

    def _bump(self, reason: str) -> None:
        self._rejected[reason] = self._rejected.get(reason, 0) + 1

    def _reject(self, reason: str) -> bool:
        self._bump(reason)
        return False
