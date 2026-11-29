"""Conventional baselines — newly implemented, NOT the LatentDrive model.

Both planners output the same trajectory contract as LatentDrive:
an (40, 3) array of [x forward, y left, dyaw] at 0.1 s steps in ego frame,
so all planners are evaluated identically.
"""
from __future__ import annotations
import math
import numpy as np
from ..sim.world import VehicleState, Route, BicycleModel

HORIZON, DT = 40, 0.1

def _to_ego_traj(states, origin: VehicleState):
    c, s = math.cos(-origin.yaw), math.sin(-origin.yaw); out = []
    for st in states:
        d = np.array([st.x - origin.x, st.y - origin.y])
        out.append([c * d[0] - s * d[1], s * d[0] + c * d[1],
                    (st.yaw - origin.yaw + math.pi) % (2 * math.pi) - math.pi])
    return np.array(out)

class PurePursuitPlanner:
    name = "pure_pursuit"
    def __init__(self, target_speed=8.0, lookahead_gain=0.6, wheelbase=2.7):
        self.vt, self.k, self.L = target_speed, lookahead_gain, wheelbase
        self.bike = BicycleModel()
    def _control(self, state, route, obstacles):
        ld = max(3.0, self.k * max(state.v, 1.0))
        s0, _ = route.project(np.array([state.x, state.y]))
        goal = route.point_at(min(s0 + ld, route.length))
        fwd_dir = np.array([math.cos(state.yaw), math.sin(state.yaw)])
        left_dir = np.array([-math.sin(state.yaw), math.cos(state.yaw)])
        for o in obstacles:
            rel = o.pos - np.array([state.x, state.y])
            if 0 < rel @ fwd_dir < ld + 6 and abs(rel @ left_dir) < 3:
                goal = goal + left_dir * (-2.2 if (o.pos - goal) @ left_dir > 0 else 2.2)
        alpha = math.atan2(goal[1] - state.y, goal[0] - state.x) - state.yaw
        alpha = (alpha + math.pi) % (2 * math.pi) - math.pi
        steer = math.atan2(2 * self.L * math.sin(alpha), ld)
        accel = float(np.clip(0.8 * (self.vt - state.v), -4, 2.5))
        for o in obstacles:
            rel = o.pos - np.array([state.x, state.y])
            if 0 < rel @ fwd_dir < 10 and abs(rel @ left_dir) < 1.6:
                accel = min(accel, -3.0 if rel @ fwd_dir < 6 else -1.0)
        return accel, steer
    def plan(self, state, route: Route, obstacles=()):
        # Recompute the control at every rollout step (closed-loop within the
        # horizon). A constant-steer open-loop rollout diverges on curves —
        # found by test, see docs/FEASIBILITY.md implementation log.
        st, states = state, []
        for _ in range(HORIZON):
            accel, steer = self._control(st, route, obstacles)
            st = self.bike.step(st, accel, steer, DT); states.append(st)
        return _to_ego_traj(states, state)

class MPCPlanner:
    """Receding-horizon rollout search over (steer, accel) primitives.
    A deliberately simple, transparent MPC-style baseline: it scores sampled
    constant-control rollouts on route progress, lateral error, obstacle
    clearance and comfort, then returns the best rollout. Not a QP solver."""
    name = "mpc_rollout"
    def __init__(self, target_speed=8.0, wheelbase=2.7):
        self.vt = target_speed; self.bike = BicycleModel(wheelbase=wheelbase)
    def plan(self, state, route: Route, obstacles=()):
        best, best_cost = None, np.inf
        for steer in np.linspace(-0.35, 0.35, 15):
            for accel in (-3.0, -1.0, 0.5, 2.0):
                if state.v + accel * 4 > self.vt + 3 and accel > 0: continue
                st, states, cost = state, [], 0.0
                for i in range(HORIZON):
                    st = self.bike.step(st, accel, steer, DT); states.append(st)
                    _, lat = route.project(np.array([st.x, st.y]))
                    cost += 2.0 * lat ** 2 + 0.05 * (st.v - self.vt) ** 2 + 0.4 * steer ** 2
                    for o in obstacles:
                        d = np.linalg.norm(o.pos - np.array([st.x, st.y]))
                        if d < o.radius + 2.2: cost += 60.0 * (o.radius + 2.2 - d) ** 2
                if cost < best_cost: best_cost, best = cost, states
        return _to_ego_traj(best, state)
