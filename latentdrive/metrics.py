"""Evaluation metrics (project Sec. 11). Every function is a direct,
checkable definition — no hidden normalisation."""
from __future__ import annotations
import numpy as np

def ade(pred_xy: np.ndarray, gt_xy: np.ndarray) -> float:
    return float(np.linalg.norm(pred_xy - gt_xy, axis=1).mean())
def fde(pred_xy: np.ndarray, gt_xy: np.ndarray) -> float:
    return float(np.linalg.norm(pred_xy[-1] - gt_xy[-1]))
def heading_error(pred_dyaw: np.ndarray, gt_dyaw: np.ndarray) -> float:
    return float(np.abs((pred_dyaw - gt_dyaw + np.pi) % (2*np.pi) - np.pi).mean())
def jerk(traj_xy: np.ndarray, dt: float = 0.1) -> float:
    v = np.diff(traj_xy, axis=0) / dt; a = np.diff(v, axis=0) / dt
    return float(np.linalg.norm(np.diff(a, axis=0) / dt, axis=1).mean()) if len(a) > 1 else 0.0
def curvature_error(pred: np.ndarray, gt: np.ndarray) -> float:
    def k(t):
        h = np.unwrap(np.arctan2(np.diff(t[:,1]), np.diff(t[:,0])))
        s = np.maximum(np.linalg.norm(np.diff(t[:,:2], axis=0), axis=1)[:-1], 1e-6)
        return np.abs(np.diff(h)) / s
    a, b = k(pred), k(gt); n = min(len(a), len(b))
    return float(np.abs(a[:n]-b[:n]).mean()) if n else 0.0
def summarise_run(collided: bool, offroad: bool, completed: bool, min_ttc: float,
                  steps: int, route_len: float, dist_travelled: float) -> dict:
    return {"collision": bool(collided), "offroad": bool(offroad),
            "route_completed": bool(completed), "min_ttc_s": float(min_ttc),
            "steps": int(steps), "route_efficiency": float(dist_travelled / route_len) if route_len else 0.0}
def mean_ci(values, z: float = 1.96):
    v = np.asarray(values, dtype=float)
    if len(v) < 2: return float(v.mean()) if len(v) else 0.0, 0.0
    return float(v.mean()), float(z * v.std(ddof=1) / np.sqrt(len(v)))
