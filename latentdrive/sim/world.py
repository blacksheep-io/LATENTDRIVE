"""Lightweight 2-D simulator: routes, bicycle-model vehicle, obstacles.

Coordinate frame: x forward/east, y left/north, yaw in radians (CCW).
This is a *fast experiment* simulator, not a physics engine. CARLA is the
documented high-fidelity integration target (docs/ARCHITECTURE.md).
"""
from __future__ import annotations
import math
from dataclasses import dataclass, field
import numpy as np

@dataclass
class VehicleState:
    x: float = 0.0; y: float = 0.0; yaw: float = 0.0
    v: float = 0.0; a: float = 0.0; steer: float = 0.0

class BicycleModel:
    """Kinematic bicycle model. wheelbase 2.7 m (typical passenger car)."""
    def __init__(self, wheelbase: float = 2.7, max_steer: float = 0.55):
        self.L = wheelbase; self.max_steer = max_steer
    def step(self, s: VehicleState, accel: float, steer: float, dt: float) -> VehicleState:
        steer = float(np.clip(steer, -self.max_steer, self.max_steer))
        accel = float(np.clip(accel, -6.0, 3.5))
        v = max(0.0, s.v + accel * dt)
        yaw_rate = v / self.L * math.tan(steer) if v > 1e-6 else 0.0
        yaw = s.yaw + yaw_rate * dt
        return VehicleState(s.x + v * math.cos(yaw) * dt, s.y + v * math.sin(yaw) * dt,
                            yaw, v, accel, steer)

class Route:
    """Polyline route resampled every `ds` metres, with arc-length lookup."""
    def __init__(self, points: np.ndarray, ds: float = 1.0):
        pts = [points[0]]
        for p in points[1:]:
            while np.linalg.norm(p - pts[-1]) > ds:
                d = p - pts[-1]; pts.append(pts[-1] + d / np.linalg.norm(d) * ds)
            pts.append(p)
        self.pts = np.array(pts, dtype=float)
        seg = np.linalg.norm(np.diff(self.pts, axis=0), axis=1)
        self.s = np.concatenate([[0.0], np.cumsum(seg)])
    @property
    def length(self): return float(self.s[-1])
    def point_at(self, s_arc: float) -> np.ndarray:
        return np.array([np.interp(s_arc, self.s, self.pts[:, 0]),
                         np.interp(s_arc, self.s, self.pts[:, 1])])
    def project(self, pos: np.ndarray):
        """Return (arc length of closest point, lateral distance)."""
        d = np.linalg.norm(self.pts - pos, axis=1); i = int(np.argmin(d))
        return float(self.s[i]), float(d[i])
    def route_points_ego(self, state: VehicleState, distances=(5, 10, 15, 20, 30, 50)):
        """LatentDrive status-vector route points: ego frame, divided by 10."""
        s0, _ = self.project(np.array([state.x, state.y])); out = []
        c, sn = math.cos(-state.yaw), math.sin(-state.yaw)
        for dist in distances:
            p = self.point_at(min(s0 + dist, self.length)) - np.array([state.x, state.y])
            out += [float(c * p[0] - sn * p[1]) / 10.0, float(sn * p[0] + c * p[1]) / 10.0]
        return out

def make_route(kind: str, seed: int = 0) -> Route:
    rng = np.random.default_rng(seed)
    if kind == "straight":
        pts = np.array([[0., 0.], [200., 0.]])
    elif kind == "curve":
        t = np.linspace(0, np.pi / 2, 40); pts = np.stack([60 * np.sin(t), 60 * (1 - np.cos(t))], 1)
    elif kind == "s_curve":
        x = np.linspace(0, 180, 60); pts = np.stack([x, 12 * np.sin(x / 45.0)], 1)
    elif kind == "intersection_turn":
        pts = np.array([[0., 0.], [70., 0.], [85., 3.], [92., 15.], [95., 60.]])
    elif kind == "narrow_bd_like":
        # Irregular narrow road study case (unvalidated target domain, Sec. 9)
        x = np.linspace(0, 140, 50); pts = np.stack([x, 5 * np.sin(x / 22.0) + rng.normal(0, .4, 50)], 1)
    else:
        raise ValueError(kind)
    return Route(pts)

@dataclass
class Obstacle:
    x: float; y: float; radius: float = 1.0; vx: float = 0.0; vy: float = 0.0
    kind: str = "vehicle"
    def step(self, dt: float):
        self.x += self.vx * dt; self.y += self.vy * dt
    @property
    def pos(self): return np.array([self.x, self.y])

@dataclass
class Scenario:
    name: str; route_kind: str; seed: int = 0; target_speed: float = 8.0
    obstacles: list = field(default_factory=list); lane_half_width: float = 1.8
    duration: float = 45.0; dt: float = 0.1
    def fresh_obstacles(self):
        return [Obstacle(**vars(o)) for o in self.obstacles]

def default_scenarios():
    return [
        Scenario("straight_clear", "straight"),
        Scenario("curve_clear", "curve"),
        Scenario("s_curve_clear", "s_curve"),
        Scenario("static_obstacle", "straight",
                 obstacles=[Obstacle(45., 0.0, 1.2, kind="obstruction")]),
        Scenario("lead_vehicle_braking", "straight", target_speed=10.0,
                 obstacles=[Obstacle(30., 0.0, 1.4, vx=4.0, kind="vehicle")]),
        Scenario("pedestrian_crossing", "straight",
                 obstacles=[Obstacle(55., -6.0, 0.5, vy=1.2, kind="pedestrian")]),
        Scenario("intersection_turn", "intersection_turn", target_speed=6.0),
        Scenario("narrow_irregular", "narrow_bd_like", target_speed=5.0, lane_half_width=1.4),
    ]

def collides(state: VehicleState, obstacles, ego_radius: float = 1.1) -> bool:
    p = np.array([state.x, state.y])
    return any(np.linalg.norm(o.pos - p) < o.radius + ego_radius for o in obstacles)
