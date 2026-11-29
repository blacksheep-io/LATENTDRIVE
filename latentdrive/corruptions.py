"""Visual distribution-shift corruptions (project Sec. 9), severity 1-5.
Applied to uint8 RGB frames so the SAME corruption code path can feed the
LatentDrive preprocessor or any camera pipeline. Deterministic per seed.
"""
from __future__ import annotations
import numpy as np

def _clip(x): return np.clip(x, 0, 255).astype(np.uint8)

def gaussian_noise(img, sev, rng): return _clip(img.astype(float) + rng.normal(0, [4, 8, 14, 22, 32][sev-1], img.shape))
def motion_blur(img, sev):
    k = [3, 5, 7, 11, 15][sev-1]; out = img.astype(float).copy()
    pad = np.pad(out, ((0,0),(k//2,k//2),(0,0)), mode="edge")
    return _clip(sum(pad[:, i:i+img.shape[1]] for i in range(k)) / k)
def fog(img, sev):
    f = [0.15, 0.3, 0.45, 0.6, 0.75][sev-1]
    return _clip(img.astype(float) * (1-f) + 255 * 0.85 * f)
def rain(img, sev, rng):
    out = img.astype(float); n = [200, 600, 1200, 2200, 3500][sev-1]
    ys, xs = rng.integers(0, img.shape[0], n), rng.integers(0, img.shape[1], n)
    out[ys, xs] = 230; return _clip(out * [1.0, .95, .9, .85, .8][sev-1])
def exposure(img, sev, mode="under"):
    g = ([0.8, 0.6, 0.45, 0.3, 0.2] if mode == "under" else [1.2, 1.5, 1.9, 2.4, 3.0])[sev-1]
    return _clip(img.astype(float) * g)
def occlusion(img, sev, rng):
    out = img.copy(); h, w = img.shape[:2]
    fh, fw = int(h * [0.1,0.2,0.3,0.4,0.5][sev-1]), int(w * 0.4)
    y, x = rng.integers(0, h-fh), rng.integers(0, w-fw); out[y:y+fh, x:x+fw] = 0; return out
def night(img, sev): return exposure(img, sev, "under") 

CORRUPTIONS = {"noise": gaussian_noise, "blur": motion_blur, "fog": fog,
               "rain": rain, "occlusion": occlusion, "night": night, "exposure": exposure}

def apply(img: np.ndarray, name: str, severity: int, seed: int = 0) -> np.ndarray:
    assert 1 <= severity <= 5
    rng = np.random.default_rng(seed)
    fn = CORRUPTIONS[name]
    try: return fn(img, severity, rng)
    except TypeError: return fn(img, severity)
