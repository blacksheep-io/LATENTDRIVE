"""Independent safety monitor — newly implemented. Deliberately shares NO
code or learned parameters with any planner. It checks a proposed (40,3)
ego-frame trajectory against geometric / dynamic constraints and can reject
it, triggering the fallback (controlled stop along current heading).

This is a research monitor, NOT a safety certification (project Sec. 8/16).
"""
from __future__ import annotations
import numpy as np
from dataclasses import dataclass, field

@dataclass
class SafetyReport:
    accepted: bool
    violations: list = field(default_factory=list)
    min_ttc_s: float = float("inf")
    max_curvature: float = 0.0
    max_accel: float = 0.0

def _diffs(traj):
    p = traj[:, :2]
    step = np.linalg.norm(np.diff(p, axis=0), axis=1)          # m per 0.1 s
    v = step / 0.1
    a = np.diff(v) / 0.1 if len(v) > 1 else np.array([0.0])
    heading = np.unwrap(np.arctan2(np.diff(p[:, 1]), np.diff(p[:, 0]))) if len(p) > 2 else np.array([0.0])
    kappa = np.abs(np.diff(heading)) / np.maximum(step[:-1], 1e-6) if len(step) > 1 else np.array([0.0])
    return v, a, kappa

def check_trajectory(traj: np.ndarray, obstacles_xy_r: list[tuple[float, float, float]],
                     lane_half_width: float = 1.8, v0: float = 0.0,
                     max_curvature: float = 0.45, max_accel: float = 4.5,
                     min_ttc: float = 1.0, ego_radius: float = 1.1) -> SafetyReport:
    """obstacles in the SAME ego frame as traj, as (x, y, radius)."""
    traj = np.asarray(traj, dtype=float); rep = SafetyReport(accepted=True)
    v, a, kappa = _diffs(traj)
    rep.max_curvature = float(np.max(kappa)) if len(kappa) else 0.0
    rep.max_accel = float(np.max(np.abs(a))) if len(a) else 0.0
    if rep.max_curvature > max_curvature: rep.violations.append(f"curvature {rep.max_curvature:.2f} > {max_curvature} 1/m")
    if rep.max_accel > max_accel: rep.violations.append(f"accel {rep.max_accel:.1f} > {max_accel} m/s^2")
    # NOTE: lateral position in the ego frame is not an off-road measure —
    # on a legitimately curving road it grows with horizon. Off-road is
    # measured against the route in the experiment runner, not here.
    for (ox, oy, orad) in obstacles_xy_r:
        d = np.linalg.norm(traj[:, :2] - np.array([ox, oy]), axis=1) - (orad + ego_radius)
        if np.min(d) <= 0: rep.violations.append("predicted collision with obstacle")
        closing = v0 if v0 > 0 else (float(v[0]) if len(v) else 0.0)
        dist0 = float(np.linalg.norm([ox, oy]) - (orad + ego_radius))
        if closing > 0.5 and dist0 > 0: rep.min_ttc_s = min(rep.min_ttc_s, dist0 / closing)
    if rep.min_ttc_s < min_ttc: rep.violations.append(f"TTC {rep.min_ttc_s:.2f}s < {min_ttc}s")
    rep.accepted = not rep.violations
    return rep

def fallback_trajectory(v0: float, decel: float = 3.0) -> np.ndarray:
    """Controlled stop: straight ahead, constant deceleration to rest."""
    out, v, x = [], max(v0, 0.0), 0.0
    for _ in range(40):
        v = max(0.0, v - decel * 0.1); x += v * 0.1
        out.append([x, 0.0, 0.0])
    return np.array(out)
