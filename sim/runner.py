"""Closed-loop simulation: the compiled controller against the plant model."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable

import numpy as np

from . import ecu_binding as eb
from .plant import Actuation, Plant, PlantFaults, PlantParams

CONTROL_DT = 0.001          # s, one ECU step
PLANT_SUBSTEPS = 4          # plant integration steps per ECU step

ALL_ON = (1.0, 1.0, 1.0, 1.0)
ALL_OFF = (0.0, 0.0, 0.0, 0.0)


@dataclass
class Scenario:
    """Everything that happens to the system from outside, as functions of time."""
    name: str
    duration_s: float
    demand: Callable[[float], tuple] = lambda t: ALL_ON     # per-branch load, 1.0 = nominal
    supply_pa: Callable[[float], float] = lambda t: 8.0e5
    run_request: Callable[[float], bool] = lambda t: True
    estop: Callable[[float], bool] = lambda t: False
    fault_reset: Callable[[float], bool] = lambda t: False
    faults: PlantFaults = field(default_factory=PlantFaults)
    start_running: bool = True      # begin already at speed in RUN, to skip the 15 s start
    description: str = ""


@dataclass
class Result:
    scenario: Scenario
    data: dict                       # name -> numpy array, one sample per ECU step
    params: PlantParams
    cfg: object

    def __getitem__(self, key):
        return self.data[key]

    def window(self, t0: float, t1: float) -> np.ndarray:
        t = self.data["t"]
        return (t >= t0) & (t <= t1)


LOG_FIELDS = ("t", "rpm", "rpm_meas", "rpm_set", "plenum_pa", "plenum_set_pa", "supply_pa",
              "valve", "valve_cmd", "dump_duty", "load_mask", "loads_enabled", "state", "faults",
              "warnings", "trip_open", "load_w", "dump_w", "bus_v", "mdot", "v_jet",
              "torque_turbine", "torque_demand", "torque_ff", "torque_max", "demand_w")


def _prewarm(plant: Plant, ecu: eb.Ecu, scenario: Scenario) -> None:
    """Bring plant and controller to the scenario's starting condition.

    The controller runs its real start sequence here, so it enters the
    scenario in RUN with consistent internal state, carrying whatever load
    the scenario asks for at t = 0.
    """
    supply = scenario.supply_pa(0.0)
    demand = scenario.demand(0.0)
    settle = None
    for _ in range(60000):
        out = ecu.step(run_request=1, estop=0, fault_reset=0, **plant.sensors(supply))
        act = Actuation(out.valve_cmd, bool(out.trip_valve_open), out.load_enable_mask, out.dump_duty)
        for _ in range(PLANT_SUBSTEPS):
            plant.step(CONTROL_DT / PLANT_SUBSTEPS, act, supply, demand)
        if settle is None and out.state == eb.CONST["ECU_STATE_RUN"] and out.loads_enabled == eb.NUM_LOADS:
            settle = 3000                      # then let the loop settle
        elif settle is not None:
            settle -= 1
            if settle == 0:
                return
    raise RuntimeError(f"prewarm: controller did not reach RUN (state {eb.STATE_NAMES[out.state]}, "
                       f"faults {eb.fault_names(out.faults)})")


def run(scenario: Scenario, cfg=None, params: PlantParams | None = None, seed: int = 0,
        fixed_valve: float | None = None, timer_offset_us: int = 0) -> Result:
    """Run one scenario.

    fixed_valve: if given, no controller is used. The valve is held at that
    opening and every load stays connected (the open-loop baseline).
    """
    params = params if params is not None else PlantParams()
    cfg = cfg if cfg is not None else eb.default_config()
    plant = Plant(params, PlantFaults(), seed, timer_offset_us)
    ecu = eb.Ecu(cfg) if fixed_valve is None else None

    if fixed_valve is None and scenario.start_running:
        _prewarm(plant, ecu, scenario)
    elif fixed_valve is not None and scenario.start_running:
        plant.w = cfg.rpm_target * 2.0 * np.pi / 60.0
    # Scenario time starts at zero; the ECU's microsecond timer carries on.
    plant.timer_offset_us = plant.now_us()
    plant.t = 0.0
    plant.faults = scenario.faults

    n = int(round(scenario.duration_s / CONTROL_DT))
    log = {k: np.zeros(n) for k in LOG_FIELDS}
    act = Actuation(fixed_valve or 0.0, fixed_valve is not None, 0xF if fixed_valve is not None else 0, 0.0)
    out = None

    for k in range(n):
        t = k * CONTROL_DT
        supply = scenario.supply_pa(t)
        demand = scenario.demand(t)

        if ecu is not None:
            out = ecu.step(run_request=int(scenario.run_request(t)), estop=int(scenario.estop(t)),
                           fault_reset=int(scenario.fault_reset(t)), **plant.sensors(supply))
            act = Actuation(out.valve_cmd, bool(out.trip_valve_open), out.load_enable_mask, out.dump_duty)

        for _ in range(PLANT_SUBSTEPS):
            plant.step(CONTROL_DT / PLANT_SUBSTEPS, act, supply, demand)

        log["t"][k] = t
        log["rpm"][k] = plant.rpm
        log["plenum_pa"][k] = plant.p_plenum
        log["supply_pa"][k] = supply
        log["valve"][k] = plant.valve
        log["valve_cmd"][k] = act.valve_cmd
        log["dump_duty"][k] = act.dump_duty
        log["load_mask"][k] = act.load_mask
        log["trip_open"][k] = act.trip_open
        log["load_w"][k] = plant.load_w
        log["dump_w"][k] = plant.dump_w
        log["bus_v"][k] = plant.bus_v
        log["mdot"][k] = plant.mdot
        log["v_jet"][k] = plant.v_jet
        log["torque_turbine"][k] = plant.torque_turbine
        log["demand_w"][k] = sum(params.load_nominal_w[i] * demand[i] for i in range(len(demand)))
        if out is not None:
            log["rpm_meas"][k] = out.rpm
            log["rpm_set"][k] = out.rpm_setpoint
            log["plenum_set_pa"][k] = out.plenum_set_pa
            log["loads_enabled"][k] = out.loads_enabled
            log["state"][k] = out.state
            log["faults"][k] = out.faults
            log["warnings"][k] = out.warnings
            log["torque_demand"][k] = out.torque_demand_nm
            log["torque_ff"][k] = out.torque_ff_nm
            log["torque_max"][k] = out.torque_max_nm
        else:
            log["rpm_meas"][k] = plant.rpm
            log["rpm_set"][k] = cfg.rpm_target
            log["loads_enabled"][k] = eb.NUM_LOADS

    return Result(scenario, log, params, cfg)


def rotor_efficiency(res: Result) -> np.ndarray:
    """Shaft power over jet kinetic power, sample by sample (NaN with no flow)."""
    w = res["rpm"] * 2.0 * np.pi / 60.0
    jet_power = 0.5 * res["mdot"] * res["v_jet"] ** 2
    with np.errstate(divide="ignore", invalid="ignore"):
        return np.where(jet_power > 1.0, res["torque_turbine"] * w / jet_power, np.nan)
