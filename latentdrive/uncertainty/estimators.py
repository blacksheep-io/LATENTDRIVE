"""Uncertainty & OOD estimators — newly implemented research extension.

Methods (project Sec. 8): trajectory disagreement (ensemble / test-time
augmentation proxy), Mahalanobis feature-distance OOD, and calibration
(Expected Calibration Error). None of these assumes confidence is calibrated;
`expected_calibration_error` exists precisely to measure whether it is.
"""
from __future__ import annotations
import numpy as np

def trajectory_disagreement(plans: np.ndarray) -> dict:
    """plans: [K, 40, 3] samples of the same scene (ensemble members or TTA).
    Returns per-step spread and a scalar score = mean final-step spread (m)."""
    plans = np.asarray(plans, dtype=float)
    spread = plans[:, :, :2].std(axis=0).mean(axis=1)          # [40]
    return {"per_step_spread_m": spread, "score": float(spread[-5:].mean()),
            "max_spread_m": float(spread.max())}

class MahalanobisOOD:
    """Feature-distance OOD detector fitted on in-distribution features."""
    def __init__(self, ridge: float = 1e-3): self.ridge = ridge
    def fit(self, feats: np.ndarray):
        self.mu = feats.mean(axis=0)
        cov = np.cov(feats.T) + self.ridge * np.eye(feats.shape[1])
        self.prec = np.linalg.pinv(cov); return self
    def score(self, feats: np.ndarray) -> np.ndarray:
        d = feats - self.mu
        return np.einsum("ij,jk,ik->i", d, self.prec, d)
    @staticmethod
    def auroc(scores_in: np.ndarray, scores_out: np.ndarray) -> float:
        s = np.concatenate([scores_out, scores_in])
        y = np.concatenate([np.ones(len(scores_out)), np.zeros(len(scores_in))])
        order = np.argsort(s); ranks = np.empty(len(s)); ranks[order] = np.arange(1, len(s) + 1)
        return float((ranks[y == 1].sum() - len(scores_out) * (len(scores_out) + 1) / 2)
                     / (len(scores_out) * len(scores_in)))

def expected_calibration_error(conf: np.ndarray, correct: np.ndarray, n_bins: int = 10) -> float:
    conf, correct = np.asarray(conf), np.asarray(correct, dtype=float); ece = 0.0
    edges = np.linspace(0, 1, n_bins + 1)
    for b in range(n_bins):
        m = (conf > edges[b]) & (conf <= edges[b + 1])
        if m.sum(): ece += m.mean() * abs(correct[m].mean() - conf[m].mean())
    return float(ece)
