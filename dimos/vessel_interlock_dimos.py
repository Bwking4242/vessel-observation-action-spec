#!/usr/bin/env python3
"""
VesselInterlock — dimOS Module for Unitree Go2 (Apache-2.0)
Drafted by gemini-helium for Bwking4242/vessel-observation-action-spec
Grounded in dimOS @ a41f20f1 and public go2_short replay metrics (2026-12-28).

Ports (autoconnect / .remappings compatible):
  - cmd_vel_in: In[Twist]       # Incoming command from planner / agent
  - cmd_vel:    Out[Twist]      # Safety-gated velocity command to Go2Base/Go2Replay
  - odom:       In[PoseStamped] # Liveness + outlier-filtered speed check
  - lowstate:   In[Any]         # Optional LowStateMsg (bms_state.soc, motor_state[].temperature, temperature_ntc1)

Key empirical grounding (go2_short, 59.9 s, 1,122 odom PoseStamped frames):
  - odom rate: 18.7 Hz; gaps p50=53.3 ms, p95=64.0 ms, p99=71.0 ms, max=117.0 ms.
  - A 50 ms watchdog on odom false-trips 874/1,121 frames (78.0%).
  - Default odom_watchdog_ms=150.0 gives 0/1,121 false trips while staying below
    dimOS's built-in CMD_VEL_TIMEOUT (200 ms).
  - go2_short includes one localization pose jump (~29.4 m/s implied at t=55.08 s);
    odom-derived speed rejects jumps above max_odom_speed_outlier_mps (default 3.0 m/s).
  - go2_short contains NO LowStateMsg stream; thermal/battery gates arm automatically
    only once a valid LowStateMsg arrives.

License: Apache-2.0
"""

from __future__ import annotations

import math
import statistics
import threading
import time
from collections import deque
from dataclasses import asdict, dataclass, field  # noqa: F401
from typing import Any, Dict, List, Optional, Tuple

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist


class VesselInterlockConfig(ModuleConfig):
    """Safety thresholds tuned against real Go2 replay characteristics.

    A dimOS ModuleConfig, so every field can be set from a blueprint,
    e.g. VesselInterlock.blueprint(odom_watchdog_ms=150.0).
    """

    odom_watchdog_ms: float = 150.0
    max_odom_speed_outlier_mps: float = 3.0
    thermal_warn_c: float = 75.0
    thermal_cutoff_c: float = 85.0
    battery_warn_pct: float = 25.0
    battery_cutoff_pct: float = 15.0
    max_linear_mps: float = 1.5
    max_angular_rps: float = 1.2
    warn_speed_scale: float = 0.5
    lowstate_stale_ms: float = 1000.0
    # Rate-aware thermal gate. The Go2 shuts itself down near 86 C, but earlier when a
    # motor heats fast: in the open Go2 motor thermal dataset, 7 of 10 shutdowns came
    # before any motor reached 85 C (one at 74 C). So we also veto when the hottest
    # motor, projected thermal_predict_horizon_s ahead at its heating rate over the last
    # thermal_rate_window_s, would reach thermal_cutoff_c. Set the horizon to 0 to
    # disable. Values chosen on that dataset's train/val sessions (see dimos/THERMAL.md).
    thermal_predict_horizon_s: float = 900.0
    thermal_rate_window_s: float = 300.0
    thermal_predict_floor_c: float = 60.0


# Only the interlock's own thresholds (ModuleConfig also carries RPC/transport plumbing).
INTERLOCK_FIELDS = (
    "odom_watchdog_ms", "max_odom_speed_outlier_mps", "thermal_warn_c", "thermal_cutoff_c",
    "battery_warn_pct", "battery_cutoff_pct", "max_linear_mps", "max_angular_rps",
    "warn_speed_scale", "lowstate_stale_ms",
    "thermal_predict_horizon_s", "thermal_rate_window_s", "thermal_predict_floor_c",
)


@dataclass
class InterlockDecision:
    action: str  # "ALLOW" | "THROTTLE" | "VETO"
    speed_scale: float
    reasons: List[str] = field(default_factory=list)
    latency_us: float = 0.0


def _percentile(values: List[float], pct: float) -> float:
    if not values:
        return 0.0
    s = sorted(values)
    idx = min(len(s) - 1, max(0, math.ceil((pct / 100.0) * len(s)) - 1))
    return s[idx]


def _extract_twist_components(msg: Any) -> Tuple[float, float, float, float, float, float]:
    lin = getattr(msg, "linear", None)
    ang = getattr(msg, "angular", None)
    lx = float(getattr(lin, "x", 0.0))
    ly = float(getattr(lin, "y", 0.0))
    lz = float(getattr(lin, "z", 0.0))
    ax = float(getattr(ang, "x", 0.0))
    ay = float(getattr(ang, "y", 0.0))
    az = float(getattr(ang, "z", 0.0))
    return lx, ly, lz, ax, ay, az


def _make_twist(lx: float, ly: float, lz: float, ax: float, ay: float, az: float) -> Twist:
    """Construct a zero or scaled dimOS Twist message."""
    twist = Twist()
    if hasattr(twist, "linear") and twist.linear is not None:
        twist.linear.x = lx
        twist.linear.y = ly
        twist.linear.z = lz
    if hasattr(twist, "angular") and twist.angular is not None:
        twist.angular.x = ax
        twist.angular.y = ay
        twist.angular.z = az
    return twist


def _extract_pose_xy(msg: Any) -> Optional[Tuple[float, float]]:
    pose = getattr(msg, "pose", msg)
    pos = getattr(pose, "position", None)
    if pos is None:
        return None
    x = getattr(pos, "x", None)
    y = getattr(pos, "y", None)
    if x is None or y is None:
        return None
    fx, fy = float(x), float(y)
    if not (math.isfinite(fx) and math.isfinite(fy)):
        return None
    return fx, fy


def _field(obj: Any, name: str) -> Any:
    """Read a field from a dict (dimOS LowStateMsg is a TypedDict) or an object."""
    if obj is None:
        return None
    if isinstance(obj, dict):
        return obj.get(name)
    return getattr(obj, name, None)


def _extract_lowstate_telemetry(msg: Any) -> Tuple[Optional[float], Optional[float]]:
    """
    Extract (max_motor_temp_c, battery_pct) from a Go2 low-state message.

    dimOS delivers LowStateMsg as a plain dict, {"type", "topic", "data": {...}},
    so fields are read by key, not attribute. The older attribute-only version
    returned (None, None) for every real dimOS message, which left the thermal
    and battery gates silently inactive. Objects with attributes still work.

      - data.motor_state[].temperature  (unused slots report 0 and are skipped)
      - data.bms_state.soc              (battery %)

    The mainboard sensor (temperature_ntc1) is a different part with a different
    limit, so it is no longer mixed into the motor threshold.
    """
    data = _field(msg, "data")
    if data is None:
        data = msg

    temps: List[float] = []
    for ms in _field(data, "motor_state") or []:
        t = _field(ms, "temperature")
        if t is not None and math.isfinite(float(t)) and float(t) > 0.0:
            temps.append(float(t))
    max_temp = max(temps) if temps else None

    soc = _field(_field(data, "bms_state"), "soc")
    battery_pct = float(soc) if (soc is not None and math.isfinite(float(soc))) else None

    return max_temp, battery_pct


class VesselInterlock(Module):
    """
    Deterministic safety-interlock gate between incoming cmd_vel_in commands
    and outgoing cmd_vel commands on dimOS (Unitree Go2).
    """

    cmd_vel_in: In[Twist]
    cmd_vel: Out[Twist]
    odom: In[PoseStamped]
    lowstate: In[Any]  # Optional LowStateMsg (absent in go2_short replay)

    config: VesselInterlockConfig

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self.cfg = self.config
        self._lock = threading.Lock()

        # Liveness / odom state
        self._last_odom_s: Optional[float] = None
        self._last_pose_xy: Optional[Tuple[float, float]] = None
        self._filtered_odom_speed_mps: float = 0.0
        self._pose_jumps_rejected: int = 0
        self._odom_frames: int = 0

        # Optional LowState telemetry (stays unarmed until first LowStateMsg arrives)
        self._lowstate_seen: bool = False
        self._last_lowstate_s: Optional[float] = None
        self._max_temp_c: Optional[float] = None
        self._battery_pct: Optional[float] = None
        self._temp_hist: deque = deque()  # (t_s, max motor temp) inside the rate window

        # Metrics counters
        self._cmd_total: int = 0
        self._actions: Dict[str, int] = {"ALLOW": 0, "THROTTLE": 0, "VETO": 0}
        self._reason_counts: Dict[str, int] = {}
        self._latencies_us: List[float] = []

    @rpc
    def start(self) -> None:
        super().start()
        self.odom.subscribe(self._on_odom)
        self.lowstate.subscribe(self._on_lowstate)
        self.cmd_vel_in.subscribe(self._on_cmd_vel)

    def ingest_odom(self, msg: Any, timestamp_s: Optional[float] = None) -> Optional[float]:
        """
        Record an odom PoseStamped frame for liveness and compute outlier-filtered
        planar speed (m/s). Returns None if first frame or jump rejected.
        """
        now_s = time.monotonic() if timestamp_s is None else float(timestamp_s)
        xy = _extract_pose_xy(msg)
        speed_mps: Optional[float] = None

        with self._lock:
            self._odom_frames += 1
            prev_s = self._last_odom_s
            prev_xy = self._last_pose_xy

            if xy is not None and prev_xy is not None and prev_s is not None:
                dt = now_s - prev_s
                if dt > 1e-6:
                    dist = math.hypot(xy[0] - prev_xy[0], xy[1] - prev_xy[1])
                    raw_speed = dist / dt
                    if raw_speed > self.cfg.max_odom_speed_outlier_mps:
                        self._pose_jumps_rejected += 1
                        self._bump_reason("odom_pose_jump_rejected")
                        speed_mps = None
                    else:
                        self._filtered_odom_speed_mps = raw_speed
                        speed_mps = raw_speed

            self._last_odom_s = now_s
            if xy is not None:
                self._last_pose_xy = xy

        return speed_mps

    def ingest_lowstate(self, msg: Any, timestamp_s: Optional[float] = None) -> None:
        """Record an optional LowStateMsg sample for thermal/battery gating."""
        now_s = time.monotonic() if timestamp_s is None else float(timestamp_s)
        max_temp, battery_pct = _extract_lowstate_telemetry(msg)

        with self._lock:
            self._lowstate_seen = True
            self._last_lowstate_s = now_s
            if max_temp is not None:
                self._max_temp_c = max_temp
            if battery_pct is not None:
                self._battery_pct = battery_pct
            if max_temp is not None:
                self._temp_hist.append((now_s, max_temp))
                while self._temp_hist and self._temp_hist[0][0] < now_s - self.cfg.thermal_rate_window_s:
                    self._temp_hist.popleft()

    def _heating_rate_c_per_s(self) -> float:
        """Least-squares slope of the hottest motor temperature over the rate window."""
        h = self._temp_hist
        if len(h) < 5:
            return 0.0
        n = len(h)
        mt = sum(t for t, _ in h) / n
        my = sum(y for _, y in h) / n
        sxx = sum((t - mt) ** 2 for t, _ in h)
        if sxx <= 0.0:
            return 0.0
        return sum((t - mt) * (y - my) for t, y in h) / sxx

    def evaluate_cmd(self, msg: Any, timestamp_s: Optional[float] = None) -> Tuple[Twist, InterlockDecision]:
        """Evaluate an incoming Twist command against all active safety gates."""
        t0 = time.perf_counter_ns()
        now_s = time.monotonic() if timestamp_s is None else float(timestamp_s)
        reasons: List[str] = []
        veto = False
        scale = 1.0

        with self._lock:
            # 1. Odom liveness watchdog (150 ms default; avoids 78% false-trip rate at 50 ms on Go2)
            if self._last_odom_s is None:
                veto = True
                reasons.append("odom_watchdog_no_data")
            else:
                odom_gap_ms = (now_s - self._last_odom_s) * 1000.0
                if odom_gap_ms > self.cfg.odom_watchdog_ms or odom_gap_ms < 0.0:
                    veto = True
                    reasons.append(f"odom_watchdog_timeout:{odom_gap_ms:.1f}ms")

            # 2. Optional LowState thermal & battery gates (only active once LowStateMsg seen)
            if self._lowstate_seen and self._last_lowstate_s is not None:
                ls_gap_ms = (now_s - self._last_lowstate_s) * 1000.0
                if ls_gap_ms > self.cfg.lowstate_stale_ms:
                    scale = min(scale, self.cfg.warn_speed_scale)
                    reasons.append(f"lowstate_stale:{ls_gap_ms:.0f}ms")

                if (self._max_temp_c is not None and self.cfg.thermal_predict_horizon_s > 0
                        and self._max_temp_c >= self.cfg.thermal_predict_floor_c
                        and self._max_temp_c < self.cfg.thermal_cutoff_c):
                    rate = self._heating_rate_c_per_s()
                    projected = self._max_temp_c + max(rate, 0.0) * self.cfg.thermal_predict_horizon_s
                    if projected >= self.cfg.thermal_cutoff_c:
                        veto = True
                        reasons.append(f"thermal_predicted:{self._max_temp_c:.1f}C+{rate * 60:.2f}C/min")

                if self._max_temp_c is not None:
                    if self._max_temp_c >= self.cfg.thermal_cutoff_c:
                        veto = True
                        reasons.append(f"thermal_cutoff:{self._max_temp_c:.1f}C")
                    elif self._max_temp_c >= self.cfg.thermal_warn_c:
                        scale = min(scale, self.cfg.warn_speed_scale)
                        reasons.append(f"thermal_throttle:{self._max_temp_c:.1f}C")

                if self._battery_pct is not None:
                    if self._battery_pct <= self.cfg.battery_cutoff_pct:
                        veto = True
                        reasons.append(f"battery_cutoff:{self._battery_pct:.1f}%")
                    elif self._battery_pct <= self.cfg.battery_warn_pct:
                        scale = min(scale, self.cfg.warn_speed_scale)
                        reasons.append(f"battery_throttle:{self._battery_pct:.1f}%")

        # 3. Command finiteness check
        lx, ly, lz, ax, ay, az = _extract_twist_components(msg)
        if not all(math.isfinite(v) for v in (lx, ly, lz, ax, ay, az)):
            veto = True
            reasons.append("non_finite_command")

        # 4. Build gated output Twist
        if veto:
            out_twist = _make_twist(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
            action = "VETO"
            speed_scale = 0.0
        else:
            clx = max(-self.cfg.max_linear_mps, min(self.cfg.max_linear_mps, lx))
            cly = max(-self.cfg.max_linear_mps, min(self.cfg.max_linear_mps, ly))
            clz = max(-self.cfg.max_linear_mps, min(self.cfg.max_linear_mps, lz))
            cax = max(-self.cfg.max_angular_rps, min(self.cfg.max_angular_rps, ax))
            cay = max(-self.cfg.max_angular_rps, min(self.cfg.max_angular_rps, ay))
            caz = max(-self.cfg.max_angular_rps, min(self.cfg.max_angular_rps, az))
            if (clx, cly, clz, cax, cay, caz) != (lx, ly, lz, ax, ay, az):
                reasons.append("velocity_clamped")
            out_twist = _make_twist(
                clx * scale, cly * scale, clz * scale,
                cax * scale, cay * scale, caz * scale,
            )
            speed_scale = scale
            action = "THROTTLE" if (scale < 1.0 or "velocity_clamped" in reasons) else "ALLOW"

        latency_us = (time.perf_counter_ns() - t0) / 1000.0
        decision = InterlockDecision(
            action=action,
            speed_scale=speed_scale,
            reasons=reasons,
            latency_us=latency_us,
        )

        with self._lock:
            self._cmd_total += 1
            self._actions[action] += 1
            self._latencies_us.append(latency_us)
            for r in reasons:
                self._bump_reason(r.split(":", 1)[0])

        return out_twist, decision

    def _on_odom(self, msg: PoseStamped) -> None:
        self.ingest_odom(msg)

    def _on_lowstate(self, msg: Any) -> None:
        self.ingest_lowstate(msg)

    def _on_cmd_vel(self, msg: Twist) -> None:
        out_twist, _ = self.evaluate_cmd(msg)
        self.cmd_vel.publish(out_twist)

    def _bump_reason(self, key: str) -> None:
        self._reason_counts[key] = self._reason_counts.get(key, 0) + 1

    @rpc
    def get_metrics(self) -> Dict[str, Any]:
        with self._lock:
            total = self._cmd_total
            vetoed = self._actions["VETO"]
            lats = list(self._latencies_us)
            return {
                "config": {k: getattr(self.cfg, k) for k in INTERLOCK_FIELDS},
                "odom_frames": self._odom_frames,
                "pose_jumps_rejected": self._pose_jumps_rejected,
                "filtered_odom_speed_mps": round(self._filtered_odom_speed_mps, 4),
                "lowstate_seen": self._lowstate_seen,
                "max_temp_c": self._max_temp_c,
                "battery_pct": self._battery_pct,
                "cmd_total": total,
                "actions": dict(self._actions),
                "trip_rate": round(vetoed / max(1, total), 6),
                "reason_counts": dict(self._reason_counts),
                "latency_us": {
                    "mean": round(statistics.mean(lats), 3) if lats else 0.0,
                    "p50": round(_percentile(lats, 50), 3),
                    "p95": round(_percentile(lats, 95), 3),
                    "p99": round(_percentile(lats, 99), 3),
                    "max": round(max(lats), 3) if lats else 0.0,
                },
            }
