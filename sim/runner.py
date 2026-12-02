"""Closed-loop simulation: the compiled controller against the plant model."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable

import numpy as np

from . import ecu_binding as eb
from .plant import NUM_VALVES, RPM, Actuation, Plant, PlantFaults, PlantParams

CONTROL_DT = 0.001          # s, one ECU step and one plant integration step

ALL_ON = (1.0, 1.0, 1.0, 1.0)
ALL_OFF = (0.0, 0.0, 0.0, 0.0)
BOILER_PA = 10.0e5
STEAM_K = 473.15            # 200 C


@dataclass
class Scenario:
    """Everything that happens to the system from outside, as functions of time."""
    name: str
    duration_s: float
    demand: Callable[[float], tuple] = lambda t: ALL_ON     # per-branch load, 1.0 = nominal
    boiler_pa: Callable[[float], float] = lambda t: BOILER_PA
    steam_k: Callable[[float], float] = lambda t: STEAM_K
    run_request: Callable[[float], bool] = lambda t: True
    estop: Callable[[float], bool] = lambda t: False
    fault_reset: Callable[[float], bool] = lambda t: False
    faults: PlantFaults = field(default_factory=PlantFaults)
    start_running: bool = True      # begin already at speed in RUN, to skip the run-up
    description: str = ""


@dataclass
class Result:
    scenario: Scenario
    data: dict                       # name -> numpy array, one sample per ECU step
    params: PlantParams
    cfg: object
    timer_start_us: int = 0          # value of the ECU's microsecond timer at t = 0

    def __getitem__(self, key):
        return self.data[key]

    def window(self, t0: float, t1: float) -> np.ndarray:
        t = self.data["t"]
        return (t >= t0) & (t <= t1)

    # -- summary quantities used by several checks ---------------------
    def valve_openings(self, t0: float = 0.0, t1: float | None = None) -> int:
        """Valve openings commanded in a time window (all four valves)."""
        t1 = self.scenario.duration_s if t1 is None else t1
        m = self.window(t0, t1)
        ops = self.data["valve_ops"][m]
        return int(ops[-1] - ops[0]) if len(ops) else 0

    def steam_kg(self, t0: float = 0.0, t1: float | None = None) -> float:
        t1 = self.scenario.duration_s if t1 is None else t1
        m = self.window(t0, t1)
        return float(np.trapezoid(self.data["mdot"][m], self.data["t"][m]))

    def load_kwh(self, t0: float = 0.0, t1: float | None = None) -> float:
        t1 = self.scenario.duration_s if t1 is None else t1
        m = self.window(t0, t1)
        return float(np.trapezoid(self.data["load_w"][m], self.data["t"][m])) / 3.6e6


LOG_FIELDS = ("t", "rpm", "rpm_meas", "inlet_pa", "steam_k", "valve_mask", "open_mask", "open_units",
              "stage", "policy", "ballast_duty", "ballast_w", "load_mask", "loads_enabled", "state",
              "faults", "warnings", "stop_valve", "load_w", "demand_w", "bus_v", "mdot", "v_jet",
              "torque_turbine", "load_units", "valve_ops", "lockout_s", "budget")


class NaiveController:
    """The governor this project exists to avoid: chase the target speed with
    the stage count and nothing else. No load measurement, no ballast.

    Every 200 ms: one more nozzle if speed is more than `deadband` rpm low,
    one fewer if it is more than `deadband` high.
    """

    def __init__(self, target_rpm: float, deadband_rpm: float = 100.0, interval_s: float = 0.2):
        self.target, self.deadband, self.interval = target_rpm, deadband_rpm, interval_s
        self.n = 1
        self.timer = 0.0
        self.mask = eb.SYMMETRIC_PATTERNS[1]
        self.ops = 0

    def step(self, rpm: float, dt: float) -> Actuation:
        self.timer += dt
        if self.timer >= self.interval:
            self.timer = 0.0
            if rpm < self.target - self.deadband and self.n < 3:
                self.n += 1
            elif rpm > self.target + self.deadband and self.n > 0:
                self.n -= 1
        mask = eb.SYMMETRIC_PATTERNS[self.n]
        self.ops += bin(mask & ~self.mask).count("1")
        self.mask = mask
        return Actuation(mask, True, 0xF, 0.0)


def _prewarm(plant: Plant, ecu: eb.Ecu, scenario: Scenario) -> None:
    """Bring plant and controller to the scenario's starting condition.

    The rotor is placed at the target speed and the controller then runs its
    real sequence (INIT, STANDBY, SPINUP, RUN, load connection), so it enters
    the scenario with consistent internal state and whatever load the
    scenario asks for at t = 0.
    """
    plant.w = ecu.cfg.rpm_target * RPM
    p_boiler, t_steam, demand = scenario.boiler_pa(0.0), scenario.steam_k(0.0), scenario.demand(0.0)
    settle = None
    out = None
    for _ in range(30000):
        out = ecu.step(run_request=1, estop=0, fault_reset=0, **plant.sensors(t_steam))
        act = Actuation(out.valve_mask, bool(out.trip_valve_open), out.load_enable_mask, out.ballast_duty)
        plant.step(CONTROL_DT, act, p_boiler, t_steam, demand)
        if settle is None and out.state == eb.CONST["ECU_STATE_RUN"] and out.loads_enabled == eb.NUM_LOADS:
            settle = 3000
        elif settle is not None:
            settle -= 1
            if settle == 0:
                return
    raise RuntimeError(f"prewarm: controller did not settle in RUN (state {eb.STATE_NAMES[out.state]}, "
                       f"faults {eb.fault_names(out.faults)}, loads {out.loads_enabled})")


def run(scenario: Scenario, cfg=None, params: PlantParams | None = None, seed: int = 0,
        controller: str = "ecu", timer_offset_us: int = 0) -> Result:
    """Run one scenario.

    controller: "ecu" (the compiled controller), "naive" (NaiveController) or
    "fixed3" (three nozzles open, nothing else done).
    """
    params = params if params is not None else PlantParams()
    cfg = cfg if cfg is not None else eb.default_config()
    plant = Plant(params, PlantFaults(), seed, timer_offset_us)
    plant.p_inlet = scenario.boiler_pa(0.0)      # the steam line is already up to pressure
    ecu = eb.Ecu(cfg) if controller == "ecu" else None
    naive = NaiveController(cfg.rpm_target) if controller == "naive" else None

    if scenario.start_running:
        if ecu is not None:
            _prewarm(plant, ecu, scenario)
        else:
            plant.w = cfg.rpm_target * RPM
            plant.stop_valve = 1.0
    # Scenario time starts at zero; the ECU's microsecond timer carries on.
    plant.timer_offset_us = timer_start = plant.now_us()
    plant.t = 0.0
    plant.valve_cmd_since = [-1.0] * NUM_VALVES
    plant.faults = scenario.faults
    ops0 = sum(ecu.outputs.valve_ops) if ecu is not None else 0

    n = int(round(scenario.duration_s / CONTROL_DT))
    log = {k: np.zeros(n) for k in LOG_FIELDS}
    act = Actuation(eb.SYMMETRIC_PATTERNS[3], True, 0xF, 0.0) if controller == "fixed3" else Actuation()
    out = None

    for k in range(n):
        t = k * CONTROL_DT
        p_boiler, t_steam, demand = scenario.boiler_pa(t), scenario.steam_k(t), scenario.demand(t)

        if ecu is not None:
            out = ecu.step(run_request=int(scenario.run_request(t)), estop=int(scenario.estop(t)),
                           fault_reset=int(scenario.fault_reset(t)), **plant.sensors(t_steam))
            act = Actuation(out.valve_mask, bool(out.trip_valve_open), out.load_enable_mask, out.ballast_duty)
        elif naive is not None:
            act = naive.step(plant.rpm, CONTROL_DT)

        plant.step(CONTROL_DT, act, p_boiler, t_steam, demand)

        log["t"][k] = t
        log["rpm"][k] = plant.rpm
        log["inlet_pa"][k] = plant.p_inlet
        log["steam_k"][k] = t_steam
        log["valve_mask"][k] = act.valve_mask
        log["open_mask"][k] = plant.valve_open_mask()
        log["open_units"][k] = plant.open_units
        log["ballast_duty"][k] = act.ballast_duty
        log["ballast_w"][k] = plant.ballast_w
        log["load_mask"][k] = act.load_mask
        log["stop_valve"][k] = act.stop_valve_open
        log["load_w"][k] = plant.load_w
        log["bus_v"][k] = plant.bus_v
        log["mdot"][k] = plant.mdot * plant.stop_valve
        log["v_jet"][k] = plant.v_jet
        log["torque_turbine"][k] = plant.torque_turbine
        log["demand_w"][k] = sum(params.load_nominal_w[i] * demand[i] for i in range(len(demand)))
        if out is not None:
            log["rpm_meas"][k] = out.rpm
            log["stage"][k] = out.stage
            log["policy"][k] = out.policy
            log["loads_enabled"][k] = out.loads_enabled
            log["state"][k] = out.state
            log["faults"][k] = out.faults
            log["warnings"][k] = out.warnings
            log["load_units"][k] = out.load_units
            log["valve_ops"][k] = sum(out.valve_ops) - ops0
            log["lockout_s"][k] = out.hunt_lockout_s
            log["budget"][k] = out.valve_budget
        else:
            log["rpm_meas"][k] = plant.rpm
            log["stage"][k] = bin(act.valve_mask).count("1")
            log["loads_enabled"][k] = eb.NUM_LOADS
            log["valve_ops"][k] = naive.ops if naive is not None else 0

    return Result(scenario, log, params, cfg, timer_start)
