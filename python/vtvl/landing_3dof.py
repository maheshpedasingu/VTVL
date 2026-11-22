"""Phase 8d: 3-DoF closed-loop landing simulator for comparing guidance laws. Offline
research tool, NOT the project's simulator (that is the C++ 6-DoF one).

Plant: point mass in local axes (z up), uniform gravity, drag along the thrust axis
(table C_A, S = pi R^2) and cross-flow drag (C_dc on A_p, model M-17) from the
air-relative velocity, the engine of model M-5 (ignition delay, slew, first-order lag,
T = eta mdot_max c - p A_e, mass flow eta mdot_max; an optional thrust-efficiency error
unknown to guidance), and the thrust direction following its command through a
first-order lag (tau_att), standing in for the attitude loop. Truth is given to guidance
(perfect navigation). Touchdown: the feet (CoM height minus the stance height at the
current mass) reach the ground.

Guidance laws:
  CurrentLaw  a replica of HopGuidance's landing (src/fsw/guidance.cpp, P7-06/P8-03):
              ignition test, profile + feedback vertical channel with integral, PD
              horizontal channel, tilt limits and slew, terminal phase. Checked against
              the C++ simulation (MATHEMATICAL_MODEL.md section 20).
  MpcLaw      ignition at the instant planned from apogee (vtvl.pdg, free ignition time),
              then the convex fuel-optimal problem re-solved from the current state every
              `replan_s` (shrinking horizon), following the latest plan in between.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import numpy as np

from vtvl import vehicle_h1
from vtvl.pdg import G0, Engine, Problem, solve, solve_fixed_tf

RHO0 = 1.225  # sea-level density (ISA), kg/m^3; held constant below 500 m (4.7 % change at 500 m)


@dataclass
class Disturbance:
    thrust_scale: float = 1.0       # true engine efficiency vs design
    wind: tuple[float, float] = (0.0, 0.0)  # constant horizontal wind, m/s
    drag_scale: float = 1.0
    dr0: tuple[float, float, float] = (0.0, 0.0, 0.0)  # initial position error (truth - nominal)
    dv0: tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass
class Result:
    law: str
    landed: bool
    vz: float
    v_h: float
    miss: float
    fuel_kg: float
    t_touchdown: float
    solves: int = 0
    solve_time_mean_s: float = 0.0
    solve_time_max_s: float = 0.0
    note: str = ""

    @property
    def within_limits(self) -> bool:
        return self.landed and self.vz <= 2.0 and self.v_h <= 1.0


class Plant:
    def __init__(self, r0, v0, m0, dist: Disturbance, veh: dict | None = None, tau_att: float = 0.25):
        self.veh = veh or vehicle_h1.load()
        e = self.veh["engine"]
        self.c = e["isp_vacuum_s"] * G0
        self.mdot_max = e["mass_flow_max_kg_s"]
        self.pa = 101325.0 * e["nozzle_exit_area_m2"]
        self.delay = e["ignition_delay_s"]
        self.tau_eta = e["throttle_time_constant_s"]
        self.slew = e["throttle_slew_rate_per_s"]
        a = self.veh["aero"]
        self.s_ref = math.pi * self.veh["geometry"]["outer_radius_m"] ** 2
        self.cd0 = a["cd"][0] * dist.drag_scale
        self.c_dc = a["crossflow_drag_coefficient"] * dist.drag_scale
        self.a_p = 2.0 * self.veh["geometry"]["outer_radius_m"] * self.veh["geometry"]["length_m"]
        self.dry = vehicle_h1.mass_properties(self.veh, 0.0).mass_kg
        self.foot_x = self.veh["legs"]["foot_x_m"]
        self.dist = dist
        self.tau_att = tau_att
        self.r = np.array(r0, float) + np.array(dist.dr0)
        self.v = np.array(v0, float) + np.array(dist.dv0)
        self.m = float(m0)
        self.eta = 0.0
        self.d = np.array([0.0, 0.0, 1.0])  # thrust direction (body axis)
        self.t = 0.0
        self.cmd_eta = 0.0
        self.cmd_dir = self.d.copy()
        self.on_since: float | None = None

    def stance(self, m: float) -> float:
        return vehicle_h1.mass_properties(self.veh, m - self.dry).x_cm_m - self.foot_x

    def foot_height(self) -> float:
        return self.r[2] - self.stance(self.m)

    def command(self, eta: float, direction: np.ndarray) -> None:
        if eta > 0.0 and self.cmd_eta <= 0.0:
            self.on_since = self.t
        if eta <= 0.0:
            self.on_since = None
        self.cmd_eta = eta
        n = np.linalg.norm(direction)
        if n > 0:
            self.cmd_dir = direction / n

    def step(self, h: float) -> None:
        # Engine (sequencer + throttle dynamics), exact enough at h = 1 ms.
        lit = self.on_since is not None and self.t - self.on_since >= self.delay - 1e-12
        target = self.cmd_eta if lit else 0.0
        self.eta += float(np.clip((target - self.eta) / self.tau_eta, -self.slew, self.slew)) * h
        self.eta = max(self.eta, 0.0)
        # Thrust direction lag (attitude loop stand-in), kept a unit vector.
        self.d = self.d + (self.cmd_dir - self.d) * (h / self.tau_att)
        self.d /= np.linalg.norm(self.d)
        thrust = self.dist.thrust_scale * self.eta * self.mdot_max * self.c - self.pa if self.eta > 1e-6 else 0.0
        thrust = max(thrust, 0.0)
        air = self.v - np.array([self.dist.wind[0], self.dist.wind[1], 0.0])
        speed = np.linalg.norm(air)
        u = air @ self.d
        cross = air - u * self.d
        drag = -0.5 * RHO0 * speed * self.s_ref * self.cd0 * u * self.d - 0.5 * RHO0 * self.c_dc * self.a_p * np.linalg.norm(cross) * cross
        acc = (thrust * self.d + drag) / self.m + np.array([0.0, 0.0, -G0])
        self.r = self.r + self.v * h + 0.5 * acc * h * h
        self.v = self.v + acc * h
        self.m -= self.eta * self.mdot_max * h if self.eta > 1e-6 else 0.0
        self.t += h


def _engine(veh: dict) -> Engine:
    e = veh["engine"]
    return Engine(e["isp_vacuum_s"], e["mass_flow_max_kg_s"], e["nozzle_exit_area_m2"], e["throttle_min"],
                  e["throttle_max"])


class CurrentLaw:
    """Replica of HopGuidance's landing (guidance.cpp), perfect navigation, 100 Hz."""

    name = "current"

    def __init__(self, veh: dict, design_throttle=0.70, terminal_height=5.0, terminal_speed=0.8, kv=1.5, ki=0.4,
                 i_lim=3.0, kp=0.25, kd=1.0, terminal_scale=0.5, max_tilt=math.radians(15.0),
                 terminal_tilt=math.radians(3.0), tilt_slew=0.26, eta_min=0.4, eta_max=1.0):
        e = veh["engine"]
        self.veh = veh
        self.c = e["isp_vacuum_s"] * G0
        self.mdot = e["mass_flow_max_kg_s"]
        self.pa = 101325.0 * e["nozzle_exit_area_m2"]
        self.slew = e["throttle_slew_rate_per_s"]
        self.delay = e["ignition_delay_s"]
        self.p = dict(eta_d=design_throttle, h_t=terminal_height, v_t=terminal_speed, kv=kv, ki=ki, i_lim=i_lim,
                      kp=kp, kd=kd, sc=terminal_scale, tilt=max_tilt, tilt_t=terminal_tilt, slew_t=tilt_slew,
                      eta_min=eta_min, eta_max=eta_max)
        self.phase = "descent"
        self.integral = 0.0
        self.burn_start = None
        self.last = None  # (t, ax, ay)
        self.saturated = False

    def a_d(self, m: float) -> float:
        thrust = self.p["eta_d"] * self.mdot * self.c - self.pa
        return max(0.2, thrust / m - G0)

    def step(self, plant: Plant) -> None:
        P = self.p
        t, r, v, m = plant.t, plant.r, plant.v, plant.m
        h = plant.foot_height()
        if self.phase == "descent":
            tl = self.delay + P["eta_d"] / self.slew
            vz1 = v[2] - G0 * tl
            h1 = h + v[2] * tl - 0.5 * G0 * tl * tl
            span = h1 - P["h_t"]
            a_req = (vz1 * vz1 - P["v_t"] ** 2) / (2 * span) if span > 0 else 1e9
            if a_req >= self.a_d(m):
                self.phase = "burn"
                self.last = (t, 0.0, 0.0)
            else:
                plant.command(0.0, np.array([0.0, 0.0, 1.0]))
                return
        if self.phase == "burn" and h <= P["h_t"]:
            self.phase = "terminal"
        terminal = self.phase == "terminal"
        a_d = self.a_d(m)
        if terminal:
            v_err = -P["v_t"] - v[2]
            a_z = P["kv"] * v_err
        else:
            span = max(0.0, h - P["h_t"])
            v_ref = -math.sqrt(P["v_t"] ** 2 + 2 * a_d * span)
            t_r = (P["eta_d"] - P["eta_min"]) / self.slew
            s_t = 0.5 * a_d * t_r * t_r + P["v_t"] * t_r
            taper = min(max(span / s_t, 0.0), 1.0)
            ff = taper * a_d * min(max(v[2] / v_ref, 0.0), 2.0)
            v_err = v_ref - v[2]
            a_z = ff + P["kv"] * v_err
        if self.burn_start is None:
            self.burn_start = t
        dt = t - self.last[0] if self.last else 0.0
        if not self.saturated and t - self.burn_start >= self.delay + P["eta_d"] / self.slew:
            self.integral = min(max(self.integral + P["ki"] * v_err * dt, -P["i_lim"]), P["i_lim"])
        a_z += self.integral
        sc = P["sc"] if terminal else 1.0
        ax = -P["kp"] * sc * sc * r[0] - P["kd"] * sc * v[0]
        ay = -P["kp"] * sc * sc * r[1] - P["kd"] * sc * v[1]
        f_z = max(0.1 * G0, a_z + G0)
        a_h_max = f_z * math.tan(P["tilt_t"] if terminal else P["tilt"])
        a_h = math.hypot(ax, ay)
        if a_h > a_h_max:
            ax, ay = ax * a_h_max / a_h, ay * a_h_max / a_h
        _, lx, ly = self.last
        max_step = f_z * math.tan(P["slew_t"] * dt)
        dx, dy = ax - lx, ay - ly
        st = math.hypot(dx, dy)
        if st > max_step:
            ax, ay = lx + dx * max_step / st, ly + dy * max_step / st
        a_h = math.hypot(ax, ay)
        if a_h > a_h_max:
            ax, ay = ax * a_h_max / a_h, ay * a_h_max / a_h
        self.last = (t, ax, ay)
        f = np.array([ax, ay, f_z])
        eta = (m * np.linalg.norm(f) + self.pa) / (self.mdot * self.c)
        eta_c = min(max(eta, P["eta_min"]), P["eta_max"])
        self.saturated = eta_c != eta
        plant.command(eta_c, f)


class MpcLaw:
    """Ignite at the planned instant; re-solve the convex landing every replan_s."""

    name = "mpc"

    def __init__(self, veh: dict, t_ignite_cmd: float, tf_plan: float, terminal_speed=0.8, eta_max_plan=0.9,
                 replan_s=0.5, n=20, freeze_s=0.3, kp=0.25, kd=1.0, kpz=0.5, kvz=1.5,
                 max_tilt=math.radians(15.0), plan_tilt=math.radians(10.0), gate_height=5.0,
                 eta_min_plan=None, soft_weight: float | None = 1.0):
        self.veh = veh
        e = veh["engine"]
        self.eng = _engine(veh)
        self.eng.eta_max = eta_max_plan  # keep a feedback margin, like the design throttle
        if eta_min_plan is not None:
            self.eng.eta_min = eta_min_plan  # and a margin at the bottom (tracking needs authority both ways)
        self.rate = e["throttle_slew_rate_per_s"] * e["mass_flow_max_kg_s"] * e["isp_vacuum_s"] * G0
        self.c = e["isp_vacuum_s"] * G0
        self.mdot = e["mass_flow_max_kg_s"]
        self.pa = 101325.0 * e["nozzle_exit_area_m2"]
        self.t_ign = t_ignite_cmd
        self.lead = e["ignition_delay_s"] + e["throttle_min"] / e["throttle_slew_rate_per_s"]
        self.tf_end: float | None = None  # absolute planned touchdown time
        self.tf_plan = tf_plan
        self.v_t = terminal_speed
        self.replan_s = replan_s
        self.n = n
        self.freeze_s = freeze_s
        self.plan = None
        self.plan_t0 = 0.0
        self.next_replan = 0.0
        self.times: list[float] = []
        self.started = False
        self.fallbacks = 0
        self.kp, self.kd, self.kpz, self.kvz, self.max_tilt = kp, kd, kpz, kvz, max_tilt
        self.plan_tilt = plan_tilt  # the plan keeps a tilt margin for the tracking loop
        # The plan ends at a gate `gate_height` above touchdown at the terminal speed; from
        # there the current law's terminal phase flies the last metres (same margin).
        self.gate = gate_height
        self.soft_weight = soft_weight  # minimum-landing-error form: always feasible
        self.terminal = CurrentLaw(veh, terminal_height=gate_height, terminal_speed=terminal_speed)

    def step(self, plant: Plant) -> None:
        t = plant.t
        past_plan = self.plan is not None and t - self.plan_t0 > self.plan.tf
        if self.terminal.phase == "terminal" or (self.started and (plant.foot_height() <= self.gate or past_plan)):
            if self.terminal.phase != "terminal":
                self.terminal.phase = "terminal"
                self.terminal.burn_start = t - 100.0  # integral allowed at once
                self.terminal.last = (t, 0.0, 0.0)
            self.terminal.step(plant)
            return
        if t < self.t_ign - 1e-12:
            plant.command(0.0, np.array([0.0, 0.0, 1.0]))
            return
        if not self.started:
            # Engine start: commanded `lead` before the planned burn start, so that the
            # engine reaches minimum thrust there; re-planning starts at the burn start.
            self.started = True
            self.tf_end = self.t_ign + self.lead + self.tf_plan
            self.next_replan = self.t_ign + self.lead
            plant.command(0.4, np.array([0.0, 0.0, 1.0]))
            return
        remaining = self.tf_end - t
        if t >= self.next_replan - 1e-12 and remaining > self.freeze_s:
            self._replan(plant, remaining)
            self.next_replan = t + self.replan_s
        if self.plan is None:
            plant.command(0.4, np.array([0.0, 0.0, 1.0]))
            return
        tau = t - self.plan_t0
        if tau > self.plan.tf:
            # Past the plan (it was short): descend at the terminal speed.
            u = np.array([0.0, 0.0, G0 + 1.5 * (-self.v_t - plant.v[2])])
        else:
            # The plan's state at tau (u constant over each interval: exact double
            # integrator), and a tracking loop around it (gains as the current law's:
            # vertical velocity 1.5 /s; horizontal PD 0.25 /s^2, 1.0 /s).
            dt = self.plan.tf / len(self.plan.u)
            k = min(int(tau / dt), len(self.plan.u) - 1)
            tk = tau - k * dt
            a = self.plan.u[k] + np.array([0.0, 0.0, -G0])
            r_ref = self.plan.r[k] + self.plan.v[k] * tk + 0.5 * a * tk * tk
            v_ref = self.plan.v[k] + a * tk
            er, ev = r_ref - plant.r, v_ref - plant.v
            fb = np.array([self.kp * er[0] + self.kd * ev[0], self.kp * er[1] + self.kd * ev[1],
                           self.kpz * er[2] + self.kvz * ev[2]])
            u = self.plan.u[k] + fb
        # Thrust direction within the tilt limit; throttle from the thrust magnitude.
        h = math.hypot(u[0], u[1])
        h_max = max(u[2], 0.1 * G0) * math.tan(self.max_tilt)
        if h > h_max:
            u = np.array([u[0] * h_max / h, u[1] * h_max / h, u[2]])
        thrust = np.linalg.norm(u) * plant.m
        eta = min(max((thrust + self.pa) / (self.mdot * self.c), 0.4), 1.0)
        plant.command(eta, u)

    def _replan(self, plant: Plant, remaining: float) -> None:
        veh = self.veh
        m_min = vehicle_h1.mass_properties(veh, veh["propellant"]["residual_kg"]).mass_kg
        h_td = plant.stance(plant.m) + self.gate  # the gate above touchdown
        # The thrust now, as the flight software would estimate it (here: exact).
        thrust_now = max(0.0, plant.eta * self.mdot * self.c - self.pa)
        p = Problem(plant.r.copy(), plant.v.copy(), plant.m, self.eng, np.array([0.0, 0.0, h_td]),
                    np.array([0.0, 0.0, -self.v_t]), m_min, max_tilt_rad=self.plan_tilt, thrust_rate_max=self.rate,
                    thrust_initial=thrust_now, soft_terminal_weight=self.soft_weight)
        t0 = time.perf_counter()
        # Local final-time choice: a few horizons around the remaining time, soft terminal
        # condition (always feasible); keep the cheapest plan that reaches the gate
        # (terminal error < 0.2 m and 0.2 m/s), else the one with the smallest error.
        best, best_err = None, math.inf
        for k_tf in (0.9, 1.0, 1.1, 1.25):
            tf = max(0.5, remaining * k_tf)
            n = max(4, min(self.n, int(tf / 0.25)))  # intervals no shorter than 0.25 s
            c = solve_fixed_tf(p, tf, n, iterations=2)
            if c is None:
                continue
            err = max(np.max(np.abs(c.r[-1] - p.r_f)), np.max(np.abs(c.v[-1] - p.v_f)))
            ok = err < 0.2
            if best is None or (ok and (best_err >= 0.2 or c.fuel_kg < best.fuel_kg)) or (not ok and best_err >= 0.2 and err < best_err):
                best, best_err = c, err
        s = best
        if s is not None:
            self.tf_end = plant.t + s.tf
            if best_err >= 0.2:
                self.fallbacks += 1  # counted: no candidate reached the gate exactly
        self.times.append(time.perf_counter() - t0)
        if s is not None:
            self.plan = s
            self.plan_t0 = plant.t


def fly(law, plant: Plant, t_max: float = 60.0, h: float = 1e-3, control_period: float = 0.01) -> Result:
    m0 = plant.m
    steps_per_cmd = int(round(control_period / h))
    k = 0
    while plant.t < t_max:
        if k % steps_per_cmd == 0:
            law.step(plant)
        plant.step(h)
        k += 1
        if plant.foot_height() <= 0.0 and plant.v[2] < 0.0:
            times = getattr(law, "times", [])
            return Result(law.name, True, -plant.v[2], float(np.hypot(*plant.v[:2])), float(np.hypot(*plant.r[:2])),
                          m0 - plant.m, plant.t, len(times), float(np.mean(times)) if times else 0.0,
                          float(np.max(times)) if times else 0.0)
    return Result(law.name, False, math.nan, math.nan, math.nan, m0 - plant.m, plant.t, note="no touchdown")
