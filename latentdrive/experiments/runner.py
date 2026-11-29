"""Reproducible experiment runner: identical scenarios / seeds / conditions
for every planner (project Sec. 7, 10, 11).

Closed loop: replan every 1.0 s, execute the plan's poses for that second,
then replan from the realised state. Obstacles move in world time.
With use_safety=True, each plan is checked by the independent safety
monitor; a rejected plan is replaced by the controlled-stop fallback —
this is the project's original extension under test (RQ4/RQ7), and its
effect is measured, not assumed.
"""
from __future__ import annotations
import math, time, json
import numpy as np
from ..sim.world import VehicleState, make_route, collides, Scenario
from ..safety.monitor import check_trajectory, fallback_trajectory
from .. import metrics

def _ego_obstacles(state, obstacles):
    c, s = math.cos(-state.yaw), math.sin(-state.yaw); out = []
    for o in obstacles:
        d = o.pos - np.array([state.x, state.y])
        out.append((float(c*d[0]-s*d[1]), float(s*d[0]+c*d[1]), o.radius))
    return out

def _apply_plan(state: VehicleState, traj, steps: int):
    """Execute the first `steps` poses of an ego-frame plan; return new state
    and the world-frame path taken."""
    c, s = math.cos(state.yaw), math.sin(state.yaw); path = []
    prev = np.array([state.x, state.y]); v_inst = state.v
    for i in range(min(steps, len(traj))):
        p = traj[i, :2]; w = np.array([state.x + c*p[0]-s*p[1], state.y + s*p[0]+c*p[1]])
        v_inst = float(np.linalg.norm(w - prev) / 0.1); prev = w; path.append(w)
    last = traj[min(steps, len(traj)) - 1]
    yaw = state.yaw + float(last[2])
    return VehicleState(float(prev[0]), float(prev[1]), yaw, v_inst, 0.0, 0.0), path

def run_scenario(planner, scenario: Scenario, use_safety: bool = False, seed: int = 0, safety_kwargs: dict | None = None, use_recovery: bool = False) -> dict:
    route = make_route(scenario.route_kind, seed=scenario.seed)
    state = VehicleState(0.0, 0.0, 0.0, 0.0)
    obstacles = scenario.fresh_obstacles()
    t0 = time.perf_counter(); lat_ms = []; path = [np.array([0.0, 0.0])]
    collided = offroad = False; min_ttc = float("inf"); rejections = 0; plans = 0; recoveries = 0
    max_steps = int(scenario.duration / scenario.dt); replan = 10
    for step in range(max_steps):
        if step % replan == 0:
            tp = time.perf_counter()
            traj = planner.plan(state, route, obstacles)
            lat_ms.append((time.perf_counter() - tp) * 1000); plans += 1
            if use_safety:
                rep = check_trajectory(traj, _ego_obstacles(state, obstacles),
                                       lane_half_width=scenario.lane_half_width, v0=state.v,
                                       **(safety_kwargs or {}))
                min_ttc = min(min_ttc, rep.min_ttc_s)
                if not rep.accepted:
                    rejections += 1
                    recovered = False
                    if use_recovery:
                        # Trajectory repair: lateral-shift candidates, each
                        # re-checked by the SAME independent monitor. The
                        # fallback-only design deadlocks (see sweep results):
                        # from a stop, the obstacle is still ahead, so every
                        # replan is rejected again.
                        import numpy as _np
                        for shift in (2.5, -2.5, 4.0, -4.0):
                            cand = traj.copy()
                            cand[:, 1] += shift * _np.linspace(0.25, 1.0, len(cand))
                            rep2 = check_trajectory(cand, _ego_obstacles(state, obstacles),
                                                    lane_half_width=scenario.lane_half_width, v0=state.v,
                                                    **(safety_kwargs or {}))
                            if rep2.accepted:
                                traj = cand; recovered = True; recoveries += 1; break
                    if not recovered:
                        traj = fallback_trajectory(state.v)
            state, taken = _apply_plan(state, traj, replan)
            path.extend(taken)
        for o in obstacles: o.step(scenario.dt)
        if collides(state, obstacles): collided = True; break
        _, lat = route.project(np.array([state.x, state.y]))
        if lat > scenario.lane_half_width + 2.5: offroad = True; break
        s_arc, _ = route.project(np.array([state.x, state.y]))
        if s_arc >= route.length - 2.0: break
    s_arc, _ = route.project(np.array([state.x, state.y]))
    out = metrics.summarise_run(collided, offroad, s_arc >= route.length - 2.0,
                                min_ttc, step + 1, route.length, s_arc)
    out.update({"planner": getattr(planner, "name", type(planner).__name__),
                "scenario": scenario.name, "safety_layer": use_safety,
                "safety_rejections": rejections, "plans": plans, "safety_kwargs": safety_kwargs or {}, "safety_recoveries": recoveries,
                "mean_plan_latency_ms_local": float(np.mean(lat_ms)) if lat_ms else 0.0,
                "wall_time_s_local": time.perf_counter() - t0, "seed": seed})
    return out

def run_matrix(planners, scenarios, safety_modes=(False, True), seed: int = 0):
    return [run_scenario(p, sc, use_safety=s, seed=seed)
            for sc in scenarios for p in planners for s in safety_modes]
