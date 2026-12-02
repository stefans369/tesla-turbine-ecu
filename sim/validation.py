"""Requirements and the simulation cases that verify them.

Each case runs one or more scenarios and returns a list of Measure objects:
what was measured, the limit it is held to, and whether it passed. The same
cases are used by the test suite (tests/test_requirements.py) and by the
report generator (sim/report.py), so the published numbers are the tested
numbers.
"""
from __future__ import annotations

import dataclasses
import random
from dataclasses import dataclass
from typing import Callable

import numpy as np

from . import ecu_binding as eb
from .plant import PlantFaults, PlantParams
from .runner import Result, Scenario, rotor_efficiency, run

TARGET = 20000.0
BAND = 1500.0
TRIP = 23000.0
ST = eb.CONST


@dataclass
class Measure:
    name: str
    value: float
    limit: str          # human-readable, e.g. "<= 200"
    ok: bool
    unit: str = ""

    def text(self) -> str:
        v = f"{self.value:.3g}" if abs(self.value) < 100 else f"{self.value:,.0f}"
        return f"{v} {self.unit}".strip()


@dataclass
class Case:
    req: str
    title: str
    requirement: str
    fn: Callable[[], tuple[list[Measure], dict[str, Result]]]


def _le(name, value, limit, unit=""):
    return Measure(name, float(value), f"<= {limit:g}", bool(value <= limit), unit)


def _ge(name, value, limit, unit=""):
    return Measure(name, float(value), f">= {limit:g}", bool(value >= limit), unit)


def _eq(name, value, expected):
    return Measure(name, float(value), f"= {expected:g}", bool(value == expected))


def level(f: float) -> tuple:
    return (f, f, f, f)


def profile(points: list[tuple[float, tuple]]) -> Callable[[float], tuple]:
    """Piecewise-constant load demand from (start time, per-branch demand) pairs."""
    def demand(t: float) -> tuple:
        current = points[0][1]
        for start, value in points:
            if t >= start:
                current = value
        return current
    return demand


def _settle_time(res: Result, t_event: float, t_end: float, tol: float) -> float:
    """Time after t_event from which speed stays within tol of target until t_end."""
    m = res.window(t_event, t_end)
    outside = np.where(np.abs(res["rpm"][m] - TARGET) > tol)[0]
    return 0.0 if len(outside) == 0 else (outside[-1] + 1) * 0.001


def _first_time(res: Result, mask: np.ndarray) -> float:
    idx = np.argmax(mask)
    return float(res["t"][idx]) if mask[idx] else float("inf")


def _fault_bits(res: Result) -> int:
    return int(res["faults"].max())


# --------------------------------------------------------------------------
# REQ-01  Start
# --------------------------------------------------------------------------
def case_start():
    res = run(Scenario("cold_start", 25.0, start_running=False,
                       description="Start from standstill into full rated load"))
    t_run = _first_time(res, res["state"] == ST["ECU_STATE_RUN"])
    t_all = _first_time(res, res["loads_enabled"] == eb.NUM_LOADS)
    before_run = res["state"] != ST["ECU_STATE_RUN"]
    return [
        _le("time from run request to RUN", t_run, 20.0, "s"),
        _le("overshoot above target", res["rpm"].max() - TARGET, 400.0, "rpm"),
        _eq("loads connected before RUN", res["load_mask"][before_run].max(), 0),
        _le("time from RUN to all loads connected", t_all - t_run, 2.0, "s"),
        _eq("faults", _fault_bits(res), 0),
    ], {"cold_start": res}


# --------------------------------------------------------------------------
# REQ-02  Steady state
# --------------------------------------------------------------------------
def case_steady():
    worst_err, worst_ripple = 0.0, 0.0
    results = {}
    for frac in (0.0, 0.25, 0.5, 0.75, 1.0):
        res = run(Scenario(f"steady_{int(frac * 100)}", 6.0, demand=lambda t, f=frac: level(f)))
        m = res.window(1.0, 6.0)
        worst_err = max(worst_err, abs(res["rpm"][m].mean() - TARGET))
        worst_ripple = max(worst_ripple, np.ptp(res["rpm"][m]))
        results[res.scenario.name] = res
    return [
        _le("worst mean speed error, 0-100 % load", worst_err, 20.0, "rpm"),
        _le("worst peak-to-peak ripple, 0-100 % load", worst_ripple, 50.0, "rpm"),
    ], results


# --------------------------------------------------------------------------
# REQ-03 / REQ-04  Load steps
# --------------------------------------------------------------------------
STEP_SEQUENCE = [(0.0, level(0.25)), (2.0, level(0.75)), (5.0, level(0.25)), (8.0, level(1.0)),
                 (11.0, level(0.5)), (14.0, level(0.0)), (17.0, level(0.5))]
FULL_SEQUENCE = [(0.0, level(1.0)), (2.0, level(0.0)), (7.0, level(1.0))]


def _scaled(sequence, scale):
    return [(t, tuple(scale * x for x in d)) for t, d in sequence]


def step_metrics(cfg=None, params=None, seed=0, scale=1.0):
    """Worst deviation and settling time over the 50 % step sequence."""
    res = run(Scenario("load_steps", 20.0, demand=profile(_scaled(STEP_SEQUENCE, scale)),
                       description="Load steps of 50 % of rating, both directions"),
              cfg=cfg, params=params, seed=seed)
    dev = np.abs(res["rpm"] - TARGET).max()
    settle = max(_settle_time(res, t0, t0 + 3.0, 50.0) for t0, _ in STEP_SEQUENCE[1:])
    return res, dev, settle


def full_metrics(cfg=None, params=None, seed=0, scale=1.0):
    res = run(Scenario("full_load_swing", 12.0, demand=profile(_scaled(FULL_SEQUENCE, scale)),
                       description="Full rated load removed at 2 s and reapplied at 7 s"),
              cfg=cfg, params=params, seed=seed)
    dev = np.abs(res["rpm"] - TARGET).max()
    settle = max(_settle_time(res, 2.0, 7.0, 50.0), _settle_time(res, 7.0, 12.0, 50.0))
    return res, dev, settle


def case_steps():
    res, dev, settle = step_metrics()
    return [
        _le("largest speed deviation", dev, 200.0, "rpm"),
        _le("time to return within 50 rpm", settle, 1.5, "s"),
        _eq("faults", _fault_bits(res), 0),
        _eq("fewest loads connected", res["loads_enabled"].min(), eb.NUM_LOADS),
    ], {"load_steps": res}


def case_full_swing():
    res, dev, settle = full_metrics()
    return [
        _le("largest speed deviation", dev, BAND, "rpm"),
        _le("time to return within 50 rpm", settle, 2.0, "s"),
        _eq("faults", _fault_bits(res), 0),
    ], {"full_load_swing": res}


# --------------------------------------------------------------------------
# REQ-05  Overload
# --------------------------------------------------------------------------
def case_overload():
    res = run(Scenario("overload", 35.0,
                       demand=profile([(0.0, level(1.0)), (3.0, level(1.5)), (18.0, level(1.0))]),
                       description="Demand rises to 150 % of rating at 3 s, back to 100 % at 18 s"))
    switches = int(np.count_nonzero(np.diff(res["loads_enabled"])))
    t_shed = _first_time(res, res["loads_enabled"] < eb.NUM_LOADS)
    after = res["t"] >= 18.0
    t_back = _first_time(res, after & (res["loads_enabled"] == eb.NUM_LOADS))
    return [
        _le("largest speed deviation", np.abs(res["rpm"] - TARGET).max(), BAND, "rpm"),
        _le("time from overload to first shed", t_shed - 3.0, 2.0, "s"),
        _eq("highest-priority branch stayed connected (min of bit 0)",
            (res["load_mask"].astype(int) & 1).min(), 1),
        _le("time from end of overload to all loads back", t_back - 18.0, 10.0, "s"),
        _le("contactor operations", switches, 4),
        _eq("faults", _fault_bits(res), 0),
    ], {"overload": res}


# --------------------------------------------------------------------------
# REQ-06  Supply pressure sag
# --------------------------------------------------------------------------
def case_supply_sag():
    def supply(t):
        if t < 3.0:
            return 8.0e5
        if t < 5.0:
            return 8.0e5 - (t - 3.0) / 2.0 * 3.5e5      # 2 s ramp down to 4.5 bar
        if t < 18.0:
            return 4.5e5
        return 8.0e5
    res = run(Scenario("supply_sag", 40.0, supply_pa=supply,
                       description="Supply falls from 8 to 4.5 bar abs under full load, recovers at 18 s"))
    low = res.window(6.0, 17.9)
    warn = (res["warnings"][low].astype(int) & ST["ECU_WARN_SUPPLY_LOW"]) != 0
    t_back = _first_time(res, (res["t"] >= 18.0) & (res["loads_enabled"] == eb.NUM_LOADS))
    return [
        _le("largest speed deviation", np.abs(res["rpm"] - TARGET).max(), BAND, "rpm"),
        _eq("highest-priority branch stayed connected (min of bit 0)",
            (res["load_mask"].astype(int) & 1).min(), 1),
        _eq("supply-low warning raised while low", float(warn.all()), 1),
        _le("time from supply recovery to all loads back", t_back - 18.0, 15.0, "s"),
        _eq("faults", _fault_bits(res), 0),
    ], {"supply_sag": res}


# --------------------------------------------------------------------------
# REQ-07 / REQ-08  Stuck valve and overspeed
# --------------------------------------------------------------------------
REJECT = profile([(0.0, level(1.0)), (2.0, level(0.0))])


def case_stuck_valve():
    res = run(Scenario("stuck_valve", 10.0, demand=REJECT, faults=PlantFaults(valve_stuck_at_s=1.0),
                       description="Valve seizes at its full-load opening, then all load is removed at 2 s"))
    t_fault = _first_time(res, res["faults"] > 0)
    return [
        _eq("fault raised is VALVE_STUCK", _fault_bits(res), ST["ECU_FAULT_VALVE_STUCK"]),
        _le("time from load rejection to trip", t_fault - 2.0, 1.0, "s"),
        _le("peak speed", res["rpm"].max(), TRIP - 1.0, "rpm"),
        _eq("final state is FAULT", res["state"][-1], ST["ECU_STATE_FAULT"]),
    ], {"stuck_valve": res}


def case_overspeed():
    # Same event with the two layers in front of the overspeed trip switched
    # off (dump resistor and valve monitor), so the trip itself is exercised.
    cfg = eb.default_config(dump_start_rpm=1e9, dump_full_rpm=2e9, valve_stuck_err=2.0)
    res = run(Scenario("overspeed_trip", 10.0, demand=REJECT, faults=PlantFaults(valve_stuck_at_s=1.0),
                       description="As stuck_valve, with dump resistor and valve monitor disabled"), cfg=cfg)
    i_cross = int(np.argmax(res["rpm"] >= TRIP))
    i_trip = int(np.argmax(res["faults"] > 0))
    at_trip = slice(i_trip, i_trip + 1)
    return [
        _eq("fault raised is OVERSPEED", _fault_bits(res), ST["ECU_FAULT_OVERSPEED"]),
        _le("delay from true speed crossing trip to outputs tripped", (i_trip - i_cross) * 1.0, 15.0, "ms"),
        _le("peak speed above trip threshold", res["rpm"].max() - TRIP, 100.0, "rpm"),
        _eq("shutoff valve command at trip", res["trip_open"][at_trip][0], 0),
        _eq("control valve command at trip", res["valve_cmd"][at_trip][0], 0),
        _eq("dump duty at trip", res["dump_duty"][at_trip][0], 1),
        _eq("loads connected at trip", res["load_mask"][at_trip][0], 0),
    ], {"overspeed_trip": res}


# --------------------------------------------------------------------------
# REQ-09 .. REQ-11  Tachometer failures
# --------------------------------------------------------------------------
def case_tach_loss():
    res = run(Scenario("tach_loss", 8.0, faults=PlantFaults(tach_dead_at_s=2.0),
                       fault_reset=lambda t: t > 4.0, run_request=lambda t: t < 3.0,
                       description="Tachometer signal disappears at 2 s; operator tries to reset at 4 s"))
    t_fault = _first_time(res, res["faults"] > 0)
    return [
        _eq("fault raised is TACH_LOSS", _fault_bits(res), ST["ECU_FAULT_TACH_LOSS"]),
        _le("time from last edge to trip", (t_fault - 2.0) * 1000.0, 60.0, "ms"),
        _le("peak speed", res["rpm"].max(), TARGET + 200.0, "rpm"),
        _eq("still latched after early reset attempt", res["state"][-1], ST["ECU_STATE_FAULT"]),
    ], {"tach_loss": res}


def case_tach_noise():
    ok = run(Scenario("tach_noise", 20.0, faults=PlantFaults(tach_glitch_hz=5.0, tach_miss_prob=0.01),
                      description="5 false edges per second and 1 % of real edges missing"), seed=3)
    bad = run(Scenario("tach_noise_heavy", 6.0, faults=PlantFaults(tach_glitch_hz=60.0, tach_miss_prob=0.05),
                       description="60 false edges per second and 5 % of real edges missing"), seed=6)
    return [
        _eq("faults at 5 false edges/s, 1 % missing", _fault_bits(ok), 0),
        _le("true speed deviation under that noise", np.abs(ok["rpm"] - TARGET).max(), 100.0, "rpm"),
        _eq("fewest loads connected under that noise", ok["loads_enabled"].min(), eb.NUM_LOADS),
        _eq("final state at 60 false edges/s is FAULT", bad["state"][-1], ST["ECU_STATE_FAULT"]),
        _le("peak true speed at 60 false edges/s", bad["rpm"].max(), TARGET + BAND, "rpm"),
    ], {"tach_noise": ok, "tach_noise_heavy": bad}


def case_tach_half():
    res = run(Scenario("tach_half_rate", 8.0, faults=PlantFaults(tach_half_at_s=2.0),
                       description="From 2 s every other tachometer edge is lost (reads half speed)"))
    t_fault = _first_time(res, res["faults"] > 0)
    return [
        _eq("fault raised is SPEED_MISMATCH", _fault_bits(res), ST["ECU_FAULT_SPEED_MISMATCH"]),
        _le("time to trip", t_fault - 2.0, 0.5, "s"),
        _le("peak true speed", res["rpm"].max(), TARGET + BAND, "rpm"),
    ], {"tach_half_rate": res}


# --------------------------------------------------------------------------
# REQ-12  Stop and emergency stop
# --------------------------------------------------------------------------
def case_stops():
    stop = run(Scenario("normal_stop", 60.0, run_request=lambda t: t < 2.0,
                        description="Run request removed at 2 s"))
    estop = run(Scenario("emergency_stop", 60.0, estop=lambda t: 2.0 <= t < 2.5,
                         run_request=lambda t: t < 5.0, fault_reset=lambda t: 6.0 <= t < 7.0 or t >= 50.0,
                         description="E-stop pressed at 2 s; reset tried at 6 s (still turning) and at 50 s"))
    i = 2000  # control period in which the request is seen
    safe = lambda r: float(r["valve_cmd"][i] == 0 and r["trip_open"][i] == 0 and r["load_mask"][i] == 0)
    return [
        _eq("normal stop: outputs safe in the same control period", safe(stop), 1),
        _eq("normal stop: ends in STANDBY", stop["state"][-1], ST["ECU_STATE_STANDBY"]),
        _eq("normal stop: faults", _fault_bits(stop), 0),
        _eq("e-stop: outputs safe in the same control period", safe(estop), 1),
        _eq("e-stop: still FAULT after reset while turning", estop["state"][int(7.5 / 0.001)], ST["ECU_STATE_FAULT"]),
        _eq("e-stop: STANDBY after reset at standstill", estop["state"][-1], ST["ECU_STATE_STANDBY"]),
    ], {"normal_stop": stop, "emergency_stop": estop}


# --------------------------------------------------------------------------
# REQ-13  Robustness to plant uncertainty
# --------------------------------------------------------------------------
def random_plant(rng: random.Random) -> PlantParams:
    base = PlantParams()
    u = rng.uniform
    return dataclasses.replace(
        base,
        momentum_eff=base.momentum_eff * u(0.85, 1.15),
        inertia=base.inertia * u(0.7, 1.3),
        cda_nozzle=base.cda_nozzle * u(0.95, 1.05),
        cda_valve=base.cda_valve * u(0.85, 1.15),
        plenum_volume=base.plenum_volume * u(0.5, 1.5),
        valve_tau=base.valve_tau * u(0.5, 2.0),
        loss_c0=base.loss_c0 * u(0.5, 1.5),
        loss_c1=base.loss_c1 * u(0.5, 1.5),
        loss_c2=base.loss_c2 * u(0.5, 1.5),
        k_e=base.k_e * u(0.95, 1.05),
        r_source=base.r_source * u(0.8, 1.2),
        t0=base.t0 + u(-15.0, 15.0),
    )


# The weakest plant drawn has about 81 % of nominal torque capacity, so the
# robustness sequences are run at 85 % of rating to keep air in hand.
ROBUST_LOAD = 0.85


def robustness_runs(n: int = 50, seed: int = 2026, cfg=None):
    rng = random.Random(seed)
    rows = []
    for k in range(n):
        params = random_plant(rng)
        res_s, dev_s, settle_s = step_metrics(cfg=cfg, params=params, seed=k, scale=ROBUST_LOAD)
        res_f, dev_f, settle_f = full_metrics(cfg=cfg, params=params, seed=k, scale=ROBUST_LOAD)
        rows.append(dict(params=params, step_dev=dev_s, step_settle=settle_s, full_dev=dev_f,
                         full_settle=settle_f, faults=_fault_bits(res_s) | _fault_bits(res_f),
                         t=res_f["t"][::10], rpm_full=res_f["rpm"][::10],
                         min_loads=min(res_s["loads_enabled"].min(), res_f["loads_enabled"].min())))
    return rows


def gain_variation_runs(n: int = 15):
    """Same study with both speed-loop gains halved and doubled (6 dB either way)."""
    base = eb.default_config()
    rows = []
    for factor in (0.5, 2.0):
        cfg = eb.default_config(spd_kp=base.spd_kp * factor, spd_ki=base.spd_ki * factor)
        rows += robustness_runs(n=n, cfg=cfg)
    return rows


def case_robustness():
    rows = robustness_runs()
    gain_rows = gain_variation_runs()
    return [
        _le("worst deviation on 50 % steps, 50 plants", max(r["step_dev"] for r in rows), 200.0, "rpm"),
        _le("worst settling on 50 % steps, 50 plants", max(r["step_settle"] for r in rows), 1.5, "s"),
        _le("worst deviation on full-load swing, 50 plants", max(r["full_dev"] for r in rows), 400.0, "rpm"),
        _le("worst settling on full-load swing, 50 plants", max(r["full_settle"] for r in rows), 3.0, "s"),
        _eq("plants with a fault or a shed load", sum(1 for r in rows if r["faults"] or r["min_loads"] < eb.NUM_LOADS), 0),
        _le("worst settling with speed-loop gains x0.5 and x2, 15 plants each",
            max(max(r["step_settle"], r["full_settle"]) for r in gain_rows), 4.0, "s"),
    ], {"_robustness": rows}


# --------------------------------------------------------------------------
# REQ-14  Timer wrap
# --------------------------------------------------------------------------
def case_timer_wrap():
    # The ECU's 32-bit microsecond timer wraps about 5 s into the scenario,
    # in the middle of a load step sequence.
    demand = profile([(0.0, level(0.5)), (4.0, level(1.0)), (6.0, level(0.5))])
    offset = 2 ** 32 - 25_000_000
    res = run(Scenario("timer_wrap", 10.0, demand=demand,
                       description="Microsecond timer wraps to zero during a load step sequence"),
              timer_offset_us=offset)
    ref = run(Scenario("timer_wrap_ref", 10.0, demand=demand), timer_offset_us=0)
    return [
        _eq("faults", _fault_bits(res), 0),
        _le("difference in worst deviation against a run without the wrap",
            abs(np.abs(res["rpm"] - TARGET).max() - np.abs(ref["rpm"] - TARGET).max()), 5.0, "rpm"),
        _le("largest step in measured speed between control periods", np.abs(np.diff(res["rpm_meas"])).max(), 50.0, "rpm"),
    ], {"timer_wrap": res}


# --------------------------------------------------------------------------
# REQ-15  The band is where the efficiency is
# --------------------------------------------------------------------------
def efficiency_map(params: PlantParams | None = None, pressures=(3.0e5, 4.5e5, 5.7e5, 7.0e5)):
    """Net shaft efficiency (after drag) against jet kinetic power, per plenum pressure."""
    p = params if params is not None else PlantParams()
    rpm = np.linspace(4000.0, 36000.0, 321)
    curves = {}
    for pp in pressures:
        eta = []
        for n in rpm:
            w = n * 2.0 * np.pi / 60.0
            torque, mdot, vj = p.turbine_torque(pp, w)
            eta.append((torque - p.loss_torque(w)) * w / (0.5 * mdot * vj * vj))
        curves[pp] = np.array(eta)
    return rpm, curves


def case_band():
    rpm, curves = efficiency_map()
    in_band = (rpm >= TARGET - BAND) & (rpm <= TARGET + BAND)
    at_target = int(np.argmin(np.abs(rpm - TARGET)))
    worst_band = min(curves[pp][in_band].min() / curves[pp].max() for pp in curves)
    worst_target = min(curves[pp][at_target] / curves[pp].max() for pp in curves)
    return [
        _ge("efficiency at target speed as a share of the peak, 3.0-7.0 bar", worst_target * 100.0, 97.0, "%"),
        _ge("lowest efficiency anywhere in the band as a share of the peak", worst_band * 100.0, 94.0, "%"),
    ], {}


# --------------------------------------------------------------------------
# Benchmark (not a requirement): varying load, with and without the ECU
# --------------------------------------------------------------------------
def duty_profile(duration: float = 90.0, seed: int = 11) -> Callable[[float], tuple]:
    rng = random.Random(seed)
    points, t = [(0.0, level(1.0))], 3.0
    while t < duration:
        points.append((t, tuple(float(rng.random() < 0.6) for _ in range(eb.NUM_LOADS))))
        t += rng.uniform(1.5, 5.0)
    return profile(points)


def benchmark():
    demand = duty_profile()
    closed = run(Scenario("duty_closed_loop", 90.0, demand=demand,
                          description="Random switching of the four branches, ECU in control"))
    # Open loop: valve fixed at the opening that holds 20,000 rpm at full load.
    x_full = float(closed["valve"][closed.window(1.0, 3.0)].mean())
    opened = run(Scenario("duty_open_loop", 90.0, demand=demand,
                          description="Same load sequence, valve fixed at its full-load opening"),
                 fixed_valve=x_full)
    stats = {}
    for name, res in (("closed", closed), ("open", opened)):
        rpm = res["rpm"]
        eta = rotor_efficiency(res)
        air = np.trapezoid(res["mdot"], res["t"])
        energy = np.trapezoid(res["load_w"], res["t"])
        stats[name] = dict(
            rpm_min=rpm.min(), rpm_max=rpm.max(),
            in_band=float(np.mean(np.abs(rpm - TARGET) <= BAND)) * 100.0,
            v_min=res["bus_v"].min(), v_max=res["bus_v"].max(),
            eta_mean=float(np.nanmean(eta)) * 100.0,
            air_kg=air, energy_wh=energy / 3600.0,
            wh_per_kg=energy / 3600.0 / air,
            above_trip=float(np.mean(rpm >= TRIP)) * 100.0,
        )
    return stats, {"duty_closed_loop": closed, "duty_open_loop": opened}


CASES = [
    Case("REQ-01", "Start", "From standstill the turbine reaches RUN within 20 s with no more than 2 % "
         "overshoot. No load is connected before RUN; all are connected within 2 s after.", case_start),
    Case("REQ-02", "Steady state", "At any constant load from 0 to 100 % of rating, mean speed is within "
         "20 rpm (0.1 %) of target and peak-to-peak ripple is under 50 rpm.", case_steady),
    Case("REQ-03", "Load steps", "For load steps of up to 50 % of rating in either direction, speed stays "
         "within 200 rpm (1 %) of target and is back within 50 rpm in 1.5 s. No load is shed.", case_steps),
    Case("REQ-04", "Full-load swing", "Removing or applying the full rated load in one step keeps speed "
         "inside the band (20,000 +/- 1,500 rpm) without a trip, and back within 50 rpm in 2 s.", case_full_swing),
    Case("REQ-05", "Overload", "When demand exceeds what the air supply can deliver, the lowest-priority "
         "branches are shed within 2 s and speed stays inside the band. The highest-priority branch stays "
         "connected. Shed branches return within 10 s of capacity returning, without contactor chatter.",
         case_overload),
    Case("REQ-06", "Supply sag", "If supply pressure falls to 4.5 bar abs under full load, speed stays "
         "inside the band by shedding load, a warning is raised, and all loads return within 15 s of "
         "the supply recovering.", case_supply_sag),
    Case("REQ-07", "Stuck valve", "If the control valve seizes open and the load is then removed, the "
         "dump resistor holds speed below the overspeed threshold and the valve monitor trips the "
         "turbine within 1 s.", case_stuck_valve),
    Case("REQ-08", "Overspeed trip", "With the other layers disabled, the overspeed trip closes both "
         "valves, drops the loads and applies the dump resistor within 15 ms of true speed reaching "
         "23,000 rpm, and speed peaks less than 100 rpm above that.", case_overspeed),
    Case("REQ-09", "Tachometer loss", "Loss of the tachometer signal trips the turbine within 60 ms. "
         "The fault cannot be reset while speed is unknown and the hold time has not elapsed.", case_tach_loss),
    Case("REQ-10", "Tachometer noise", "5 false edges per second and 1 % missing edges cause no fault, "
         "no shed and less than 100 rpm deviation. Noise an order of magnitude worse ends in a trip, "
         "never in a speed excursion.", case_tach_noise),
    Case("REQ-11", "Tachometer reading low", "A tachometer that consistently reads half speed is caught "
         "by the generator-voltage cross-check within 0.5 s, before true speed leaves the band.",
         case_tach_half),
    Case("REQ-12", "Stop and e-stop", "A stop request or e-stop closes both valves and drops the loads "
         "in the same control period. An e-stop stays latched until reset at standstill.", case_stops),
    Case("REQ-13", "Robustness", "With no retuning, the REQ-03 limits hold across 50 random plants "
         "(momentum transfer +/-15 %, inertia +/-30 %, valve lag x0.5 to x2, plenum volume +/-50 %, "
         "drag +/-50 %, and others) and the full-load swing stays within 400 rpm and settles in 3 s. "
         "The loop still settles with both speed-loop gains halved or doubled.", case_robustness),
    Case("REQ-14", "Timer wrap", "Speed measurement and control are unaffected when the 32-bit "
         "microsecond timer wraps.", case_timer_wrap),
    Case("REQ-15", "Band placement", "For plenum pressures from 3.0 to 7.0 bar abs (about half load "
         "upward), net efficiency at the target speed is at least 97 % of the peak at that pressure, "
         "and at least 94 % anywhere inside the band.", case_band),
]
