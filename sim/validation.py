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
from . import sizing
from .plant import PlantFaults, PlantParams
from .runner import BOILER_PA, STEAM_K, Result, Scenario, run

TARGET = 23000.0
BAND = 1000.0            # the machine must stay within TARGET +/- BAND
DITHER = 600.0           # economy pulsing turns round at TARGET +/- DITHER
TRIP = 25300.0
ST = eb.CONST

HOLD = dict(economy_enable=0)
ECONOMY = dict(economy_enable=1)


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
    fn: Callable[[], tuple[list[Measure], dict]]
    headline: Callable[[list[Measure]], str] | None = None   # one-line result for the README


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


def _first_time(res: Result, mask: np.ndarray) -> float:
    idx = np.argmax(mask)
    return float(res["t"][idx]) if mask[idx] else float("inf")


def _fault_bits(res: Result) -> int:
    return int(res["faults"].max())


def _warned(res: Result, name: str, t0: float = 0.0, t1: float | None = None) -> bool:
    m = res.window(t0, res.scenario.duration_s if t1 is None else t1)
    return bool(((res["warnings"][m].astype(int)) & ST[name]).any())


def _band_dev(res: Result, t0: float = 0.0) -> float:
    m = res["t"] >= t0
    return float(np.abs(res["rpm"][m] - TARGET).max())


def _asymmetric_spans(res: Result) -> float:
    """Longest continuous time the set of open nozzles was not a symmetric pattern."""
    sym = np.isin(res["open_mask"].astype(int), eb.SYMMETRIC_PATTERNS)
    longest = run_len = 0
    for ok in sym:
        run_len = 0 if ok else run_len + 1
        longest = max(longest, run_len)
    return longest * 0.001


def _stage_changes(res: Result) -> list[tuple[float, int, int]]:
    stage = res["stage"].astype(int)
    idx = np.where(np.diff(stage) != 0)[0]
    return [(float(res["t"][i + 1]), int(stage[i]), int(stage[i + 1])) for i in idx]


# --------------------------------------------------------------------------
# REQ-01  Start
# --------------------------------------------------------------------------
def case_start():
    res = run(Scenario("cold_start", 100.0, start_running=False,
                       description="Start from standstill into full rated load"))
    t_run = _first_time(res, res["state"] == ST["ECU_STATE_RUN"])
    t_all = _first_time(res, res["loads_enabled"] == eb.NUM_LOADS)
    spinup = res["state"] == ST["ECU_STATE_SPINUP"]
    masks = set(res["valve_mask"][spinup].astype(int))
    return [
        _le("time from run request to RUN", t_run, 90.0, "s"),
        _le("highest speed", res["rpm"].max(), TARGET + BAND, "rpm"),
        _eq("run-up used only the opposed pair (BOTTOM + TOP)", float(masks - {0} == {eb.BOTTOM | eb.TOP}), 1),
        _eq("loads connected before RUN", res["load_mask"][res["state"] != ST["ECU_STATE_RUN"]].max(), 0),
        _le("time from RUN to all loads connected", t_all - t_run, 2.0, "s"),
        _eq("faults", _fault_bits(res), 0),
    ], {"cold_start": res}


# --------------------------------------------------------------------------
# REQ-02 / REQ-03  Steady loads under each policy
# --------------------------------------------------------------------------
STEADY_LOADS = (0.0, 0.25, 0.5, 0.75, 1.0)


def steady_run(frac: float, policy: dict, duration: float = 240.0, name: str | None = None) -> Result:
    return run(Scenario(name or f"steady_{int(frac * 100)}", duration, demand=lambda t, f=frac: level(f)),
               cfg=eb.default_config(**policy))


def case_hold_steady():
    worst_dev, ops = 0.0, 0
    results = {}
    for frac in STEADY_LOADS:
        res = steady_run(frac, HOLD, 60.0)
        worst_dev = max(worst_dev, _band_dev(res))
        ops += res.valve_openings()
        results[f"hold_{int(frac * 100)}"] = res
    return [
        _le("largest speed deviation, 0-100 % load", worst_dev, 50.0, "rpm"),
        _eq("valve operations in 5 x 60 s of steady load", ops, 0),
    ], results


def case_economy_steady():
    worst_dev, ballast_j, shortest = 0.0, 0.0, float("inf")
    saving = {}
    results = {}
    for frac in STEADY_LOADS:
        eco = steady_run(frac, ECONOMY)
        hold = steady_run(frac, HOLD, 60.0)
        worst_dev = max(worst_dev, _band_dev(eco))
        ballast_j += float(np.trapezoid(eco["ballast_w"], eco["t"]))
        ups = [t for t, a, b in _stage_changes(eco) if b > a]
        if len(ups) >= 2:
            shortest = min(shortest, float(np.min(np.diff(ups))))
        # steam per second over whole pulses, against the hold policy at the same load
        if len(ups) >= 2:
            eco_rate = eco.steam_kg(ups[0], ups[-1]) / (ups[-1] - ups[0])
        else:
            eco_rate = eco.steam_kg(60.0) / (eco.scenario.duration_s - 60.0)
        hold_rate = hold.steam_kg(10.0) / 50.0
        saving[frac] = 1.0 - eco_rate / hold_rate
        results[f"economy_{int(frac * 100)}"] = eco
    return [
        _le("largest speed deviation, 0-100 % load", worst_dev, DITHER + 60.0, "rpm"),
        _ge("shortest time between pulses", shortest, 25.0, "s"),
        _le("energy sent to the ballast", ballast_j, 1.0, "J"),
        _ge("steam saved against HOLD at 50 % load", saving[0.5] * 100.0, 25.0, "%"),
        _ge("steam saved against HOLD at no load", saving[0.0] * 100.0, 70.0, "%"),
        _ge("smallest steam saving at any tested load", min(saving.values()) * 100.0, 0.0, "%"),
    ], results


# --------------------------------------------------------------------------
# REQ-04 / REQ-05  Load steps and full-load swing
# --------------------------------------------------------------------------
STEP_SEQUENCE = [(0.0, level(0.2)), (5.0, level(0.9)), (15.0, level(0.4)), (25.0, level(1.0)),
                 (35.0, level(0.0)), (45.0, level(0.6))]
SWING_SEQUENCE = [(0.0, level(1.0)), (5.0, level(0.0)), (15.0, level(1.0))]


def _scaled(sequence, scale):
    return [(t, tuple(scale * x for x in d)) for t, d in sequence]


def steps_run(policy: dict, params=None, seed=0, scale=1.0, name="load_steps") -> Result:
    return run(Scenario(name, 60.0, demand=profile(_scaled(STEP_SEQUENCE, scale)),
                        description="Load steps across every stage boundary"),
               cfg=eb.default_config(**policy), params=params, seed=seed)


def swing_run(policy: dict, params=None, seed=0, scale=1.0, name="full_load_swing") -> Result:
    return run(Scenario(name, 30.0, demand=profile(_scaled(SWING_SEQUENCE, scale)),
                        description="Full rated load removed at 5 s and reapplied at 15 s"),
               cfg=eb.default_config(**policy), params=params, seed=seed)


def case_steps():
    hold, eco = steps_run(HOLD, name="load_steps_hold"), steps_run(ECONOMY, name="load_steps_economy")
    return [
        _le("HOLD: largest speed deviation", _band_dev(hold), 100.0, "rpm"),
        _le("HOLD: valve operations for 5 load steps", hold.valve_openings(), 8),
        _le("ECONOMY: largest speed deviation", _band_dev(eco), DITHER + 60.0, "rpm"),
        _le("ECONOMY: valve operations for 5 load steps", eco.valve_openings(), 8),
        _eq("fewest loads connected, either policy",
            min(hold["loads_enabled"].min(), eco["loads_enabled"].min()), eb.NUM_LOADS),
        _eq("faults", _fault_bits(hold) | _fault_bits(eco), 0),
    ], {"load_steps_hold": hold, "load_steps_economy": eco}


def case_swing():
    hold, eco = swing_run(HOLD, name="full_load_swing_hold"), swing_run(ECONOMY, name="full_load_swing_economy")
    return [
        _le("HOLD: largest speed deviation", _band_dev(hold), 150.0, "rpm"),
        _le("ECONOMY: largest speed deviation", _band_dev(eco), DITHER + 60.0, "rpm"),
        _le("highest speed, either policy", max(hold["rpm"].max(), eco["rpm"].max()), TARGET + BAND, "rpm"),
        _eq("faults", _fault_bits(hold) | _fault_bits(eco), 0),
    ], {"full_load_swing_hold": hold, "full_load_swing_economy": eco}


# --------------------------------------------------------------------------
# REQ-06  Symmetric admission and make-before-break
# --------------------------------------------------------------------------
def case_symmetry():
    res = steps_run(HOLD)
    around_23 = np.zeros(len(res["t"]), dtype=bool)
    for t, a, b in _stage_changes(res):
        if {a, b} == {2, 3}:
            around_23 |= res.window(t - 0.5, t + 1.0)
    steady = np.ones(len(res["t"]), dtype=bool)
    for t, a, b in _stage_changes(res):
        steady &= ~res.window(t - 0.05, t + 0.6)
    sym_steady = np.isin(res["open_mask"][steady].astype(int), eb.SYMMETRIC_PATTERNS)
    return [
        _eq("steady-state samples with a symmetric set of nozzles open", float(sym_steady.all()), 1),
        _le("longest time on a transitional (asymmetric) set", _asymmetric_spans(res), 0.5, "s"),
        _ge("fewest nozzles open during any 2 <-> 3 change", res["open_units"][around_23].min(), 1.95),
        _le("most nozzles open at once", res["open_units"].max(), 4.0),
    ], {}


# --------------------------------------------------------------------------
# REQ-07 / REQ-08  Hunting
# --------------------------------------------------------------------------
def flicker(t: float) -> tuple:
    """A load that crosses the 1 | 2 nozzle boundary every 4 s (about 0.7 and 1.2 kW)."""
    return (0.9, 0.0, 0.0, 0.0) if int(t / 4.0) % 2 == 0 else (1.0, 0.6, 0.0, 0.0)


def case_hunting_hold():
    cfg = eb.default_config(**HOLD)
    flick = run(Scenario("flicker_hold", 400.0, demand=flicker,
                         description="Load crossing a stage boundary every 4 s, HOLD policy"), cfg=cfg)
    naive_flick = run(Scenario("flicker_naive", 400.0, demand=flicker), controller="naive")
    naive_const = run(Scenario("steady_naive", 400.0, demand=lambda t: level(0.5)), controller="naive")
    ecu_const = steady_run(0.5, HOLD, 400.0, name="steady_hold")
    late = flick.valve_openings(200.0, 400.0)
    return [
        _le("valve operations, flickering load, 400 s", flick.valve_openings(), 12),
        _le("of which in the second 200 s", late, 3),
        _eq("lockout warning raised", float(_warned(flick, "ECU_WARN_HUNT_LOCKOUT")), 1),
        _le("largest speed deviation, flickering load", _band_dev(flick), 100.0, "rpm"),
        _eq("valve operations, steady 1.5 kW, 400 s", ecu_const.valve_openings(), 0),
        _ge("naive speed-chasing governor, same flickering load: valve operations", naive_flick["valve_ops"][-1], 100),
        _ge("naive speed-chasing governor, steady 1.5 kW: valve operations", naive_const["valve_ops"][-1], 100),
    ], {"flicker_hold": flick, "flicker_naive": naive_flick, "steady_naive": naive_const}


def case_hunting_economy():
    flick = run(Scenario("flicker_economy", 400.0, demand=flicker,
                         description="Load crossing a stage boundary every 4 s, ECONOMY policy"),
                cfg=eb.default_config(**ECONOMY))
    # Same machine with a deliberately small valve budget, at a load that
    # pulses the costly 2 <-> 3 pair (three valve openings per pulse).
    tight = run(Scenario("budget_exhausted", 600.0, demand=lambda t: level(0.85),
                         description="2.55 kW with the valve budget cut to 30 operations per hour"),
                cfg=eb.default_config(economy_enable=1, valve_ops_per_hour=30.0, valve_ops_burst=6.0))
    ups = [t for t, a, b in _stage_changes(flick) if b > a]
    return [
        _le("flickering load: largest speed deviation", _band_dev(flick), DITHER + 60.0, "rpm"),
        _le("flickering load: valve operations in 400 s (budget allows 12 + 26)", flick.valve_openings(), 38),
        _ge("flickering load: mean time between pulses", float(np.mean(np.diff(ups))), 15.0, "s"),
        _le("small budget: valve operations in 600 s (budget allows 6 + 5)", tight.valve_openings(), 11),
        _eq("small budget: warning raised", float(_warned(tight, "ECU_WARN_VALVE_BUDGET")), 1),
        _le("small budget: highest speed (ballast ceiling holds)", tight["rpm"].max(), TARGET + BAND, "rpm"),
        _eq("faults", _fault_bits(flick) | _fault_bits(tight), 0),
    ], {"flicker_economy": flick, "budget_exhausted": tight}


# --------------------------------------------------------------------------
# REQ-09 / REQ-10  Valve failures
# --------------------------------------------------------------------------
def case_valve_failed_closed():
    left = run(Scenario("valve_left_fails_closed", 40.0, demand=profile([(0.0, level(0.6)), (5.0, level(1.0))]),
                        faults=PlantFaults(valve_fail_closed={ST["ECU_VALVE_LEFT"]: 2.0}),
                        description="LEFT stops opening at 2 s; full load asked for at 5 s"),
               cfg=eb.default_config(**HOLD))
    top = run(Scenario("valve_top_fails_closed", 40.0, demand=profile([(0.0, level(0.2)), (5.0, level(0.6))]),
                       faults=PlantFaults(valve_fail_closed={ST["ECU_VALVE_TOP"]: 2.0}),
                       description="TOP stops opening at 2 s; a two-nozzle load asked for at 5 s"),
              cfg=eb.default_config(**HOLD))
    t_warn_left = _first_time(left, (left["warnings"].astype(int) & ST["ECU_WARN_VALVE_DEGRADED"]) != 0)
    final_left = int(left["open_mask"][-1])
    final_top = int(top["open_mask"][-1])
    return [
        _le("LEFT failed: time from command to degraded warning", t_warn_left - 5.0, 0.6, "s"),
        _eq("LEFT failed: fallback is BOTTOM + TOP + RIGHT", float(final_left == (eb.BOTTOM | eb.TOP | eb.RIGHT)), 1),
        _eq("TOP failed: fallback is LEFT + RIGHT", float(final_top == (eb.LEFT | eb.RIGHT)), 1),
        _le("largest speed deviation, either case", max(_band_dev(left), _band_dev(top)), BAND, "rpm"),
        _eq("fewest loads connected", min(left["loads_enabled"].min(), top["loads_enabled"].min()), eb.NUM_LOADS),
        _eq("faults", _fault_bits(left) | _fault_bits(top), 0),
    ], {"valve_left_fails_closed": left, "valve_top_fails_closed": top}


def case_valve_stuck_open():
    res = run(Scenario("valve_stuck_open", 30.0, demand=profile([(0.0, level(1.0)), (5.0, level(0.2))]),
                       faults=PlantFaults(valve_stuck_open={ST["ECU_VALVE_RIGHT"]: 2.0}),
                       description="RIGHT will not close from 2 s; load falls at 5 s"),
              cfg=eb.default_config(**HOLD))
    t_fault = _first_time(res, res["faults"] > 0)
    i = int(np.argmax(res["faults"] > 0))
    t_close_cmd = _first_time(res, (res["t"] > 5.0) & ((res["valve_mask"].astype(int) & eb.RIGHT) == 0))
    return [
        _eq("fault raised is VALVE_STUCK_OPEN", _fault_bits(res), ST["ECU_FAULT_VALVE_STUCK_OPEN"]),
        _le("time from close command to trip", t_fault - t_close_cmd, 0.5, "s"),
        _eq("main stop valve command at trip", res["stop_valve"][i], 0),
        _le("highest speed", res["rpm"].max(), TARGET + BAND, "rpm"),
    ], {"valve_stuck_open": res}


# --------------------------------------------------------------------------
# REQ-11 / REQ-12  Steam conditions
# --------------------------------------------------------------------------
def _sag(t: float, low: float) -> float:
    if t < 10.0:
        return BOILER_PA
    if t < 30.0:
        return BOILER_PA - (t - 10.0) / 20.0 * (BOILER_PA - low)
    if t < 60.0:
        return low
    if t < 70.0:
        return low + (t - 60.0) / 10.0 * (BOILER_PA - low)
    return BOILER_PA


def case_steam_sag():
    part = run(Scenario("steam_sag_part_load", 100.0, demand=lambda t: (1.0, 1.0, 0.1, 0.0),
                        boiler_pa=lambda t: _sag(t, 6.5e5),
                        description="Boiler falls from 10 to 6.5 bar abs at 1.6 kW, then recovers"),
               cfg=eb.default_config(**HOLD))
    full = run(Scenario("steam_sag_full_load", 100.0, boiler_pa=lambda t: _sag(t, 7.0e5),
                        description="Boiler falls from 10 to 7 bar abs at full load, then recovers"),
               cfg=eb.default_config(**HOLD))
    low = part.window(35.0, 58.0)
    t_back = _first_time(full, (full["t"] >= 70.0) & (full["loads_enabled"] == eb.NUM_LOADS))
    return [
        _eq("part load: stage before the sag", part["stage"][5000], 2),
        _eq("part load: stage at low pressure (third nozzle added unprompted)", part["stage"][low].min(), 3),
        _eq("part load: stage after recovery", part["stage"][-1], 2),
        _eq("part load: fewest loads connected", part["loads_enabled"].min(), eb.NUM_LOADS),
        _le("part load: largest speed deviation", _band_dev(part), 150.0, "rpm"),
        _le("full load: largest speed deviation", _band_dev(full), BAND, "rpm"),
        _eq("full load: highest-priority branch stayed connected (min of bit 0)",
            (full["load_mask"].astype(int) & 1).min(), 1),
        _le("full load: time from recovery to all loads back", t_back - 70.0, 15.0, "s"),
        _eq("faults", _fault_bits(part) | _fault_bits(full), 0),
    ], {"steam_sag_part_load": part, "steam_sag_full_load": full}


def case_wet_steam():
    # 10 bar saturates at 180 C. Steam at 181 C is too close to wet to admit.
    cold = run(Scenario("wet_steam_start", 8.0, start_running=False, steam_k=lambda t: 454.15,
                        description="Start requested with steam at 181 C and 10 bar abs"))
    # Running on good steam, then temperature falls to 178 C.
    cool = run(Scenario("steam_cools", 60.0, demand=lambda t: level(0.5),
                        steam_k=lambda t: STEAM_K if t < 5.0 else max(451.15, STEAM_K - (t - 5.0) * 1.5),
                        description="Steam temperature falls from 200 C to 178 C while running"))
    return [
        _eq("wet start: state stays STANDBY", cold["state"].max(), ST["ECU_STATE_STANDBY"]),
        _eq("wet start: any nozzle or stop valve opened", cold["valve_mask"].max() + cold["stop_valve"].max(), 0),
        _eq("wet start: not-ready warning raised", float(_warned(cold, "ECU_WARN_NOT_READY")), 1),
        _eq("cooling steam: wet-steam warning raised", float(_warned(cool, "ECU_WARN_WET_STEAM", 40.0)), 1),
        _le("cooling steam: largest speed deviation", _band_dev(cool), BAND, "rpm"),
        _eq("cooling steam: faults", _fault_bits(cool), 0),
    ], {"steam_cools": cool}


# --------------------------------------------------------------------------
# REQ-13  Overspeed
# --------------------------------------------------------------------------
def case_overspeed():
    # Worst case made on purpose: all three open nozzle valves seize, the
    # ballast resistor is open-circuit, and the valve monitor is disabled so
    # that the overspeed trip is the only layer left. Then the load is removed.
    stuck = {ST["ECU_VALVE_BOTTOM"]: 1.0, ST["ECU_VALVE_LEFT"]: 1.0, ST["ECU_VALVE_RIGHT"]: 1.0}
    params = dataclasses.replace(PlantParams(), r_ballast=1.0e9)
    res = run(Scenario("overspeed_trip", 14.0, demand=profile([(0.0, level(1.0)), (2.0, level(0.0))]),
                       faults=PlantFaults(valve_stuck_open=stuck),
                       description="Three nozzles seized open, ballast open-circuit, valve monitor and voltage "
                                   "cross-check off; load removed at 2 s"),
              cfg=eb.default_config(economy_enable=0, valve_fault_ms=3_600_000,
                                    emf_overspeed_rpm=1.0e9, speed_mismatch_rpm=1.0e9), params=params)
    i_cross = int(np.argmax(res["rpm"] >= TRIP))
    i_trip = int(np.argmax(res["faults"] > 0))
    return [
        _eq("fault raised is OVERSPEED", _fault_bits(res), ST["ECU_FAULT_OVERSPEED"]),
        _le("delay from true speed crossing trip to outputs tripped", (i_trip - i_cross) * 1.0, 25.0, "ms"),
        _le("peak speed above trip threshold", res["rpm"].max() - TRIP, 150.0, "rpm"),
        _eq("main stop valve command at trip", res["stop_valve"][i_trip], 0),
        _eq("nozzle valve commands at trip", res["valve_mask"][i_trip], 0),
        _eq("loads connected at trip", res["load_mask"][i_trip], 0),
    ], {"overspeed_trip": res}


# --------------------------------------------------------------------------
# REQ-14 .. REQ-16  Speed signal failures
# --------------------------------------------------------------------------
def case_tach_loss():
    res = run(Scenario("speed_signal_lost", 8.0, faults=PlantFaults(tach_dead_at_s=2.0),
                       fault_reset=lambda t: t > 4.0, run_request=lambda t: t < 3.0,
                       description="Generator frequency signal disappears at 2 s; reset tried at 4 s"),
              cfg=eb.default_config(**HOLD))
    t_fault = _first_time(res, res["faults"] > 0)
    return [
        _eq("fault raised is TACH_LOSS", _fault_bits(res), ST["ECU_FAULT_TACH_LOSS"]),
        _le("time from last edge to trip", (t_fault - 2.0) * 1000.0, 60.0, "ms"),
        _le("highest speed", res["rpm"].max(), TARGET + 200.0, "rpm"),
        _eq("still latched after early reset attempt", res["state"][-1], ST["ECU_STATE_FAULT"]),
    ], {"speed_signal_lost": res}


def case_tach_noise():
    ok = run(Scenario("speed_signal_noise", 30.0, demand=lambda t: level(0.75),
                      faults=PlantFaults(tach_glitch_hz=5.0, tach_miss_prob=0.01),
                      description="5 false edges per second and 1 % of real edges missing"),
             cfg=eb.default_config(**HOLD), seed=3)
    bad = run(Scenario("speed_signal_noise_heavy", 6.0, demand=lambda t: level(0.75),
                       faults=PlantFaults(tach_glitch_hz=150.0, tach_miss_prob=0.10),
                       description="150 false edges per second and 10 % of real edges missing"),
              cfg=eb.default_config(**HOLD), seed=6)
    return [
        _eq("faults at 5 false edges/s, 1 % missing", _fault_bits(ok), 0),
        _le("true speed deviation under that noise", _band_dev(ok), 100.0, "rpm"),
        _eq("valve operations under that noise", ok.valve_openings(), 0),
        _eq("final state at 150 false edges/s is FAULT", bad["state"][-1], ST["ECU_STATE_FAULT"]),
        _le("highest true speed at 150 false edges/s", bad["rpm"].max(), TARGET + BAND, "rpm"),
    ], {"speed_signal_noise": ok}


def case_tach_half():
    res = run(Scenario("speed_signal_half", 8.0, faults=PlantFaults(tach_half_at_s=2.0),
                       description="From 2 s the detector fires on every other zero-crossing (reads half speed)"),
              cfg=eb.default_config(**HOLD))
    t_fault = _first_time(res, res["faults"] > 0)
    return [
        _eq("fault raised is SPEED_MISMATCH", _fault_bits(res), ST["ECU_FAULT_SPEED_MISMATCH"]),
        _le("time to trip", t_fault - 2.0, 0.5, "s"),
        _le("highest true speed", res["rpm"].max(), TARGET + BAND, "rpm"),
    ], {"speed_signal_half": res}


# --------------------------------------------------------------------------
# REQ-17  Stop and emergency stop
# --------------------------------------------------------------------------
def case_stops():
    stop = run(Scenario("normal_stop", 270.0, run_request=lambda t: t < 2.0,
                        description="Run request removed at 2 s"))
    estop = run(Scenario("emergency_stop", 270.0, estop=lambda t: 2.0 <= t < 2.5,
                         run_request=lambda t: t < 5.0, fault_reset=lambda t: 6.0 <= t < 7.0 or t >= 260.0,
                         description="E-stop pressed at 2 s; reset tried at 6 s (still turning) and at 260 s"))
    i = 2000  # control period in which the request is seen
    safe = lambda r: float(r["valve_mask"][i] == 0 and r["stop_valve"][i] == 0 and r["load_mask"][i] == 0)
    return [
        _eq("normal stop: outputs safe in the same control period", safe(stop), 1),
        _eq("normal stop: ends in STANDBY", stop["state"][-1], ST["ECU_STATE_STANDBY"]),
        _eq("normal stop: faults", _fault_bits(stop), 0),
        _eq("e-stop: outputs safe in the same control period", safe(estop), 1),
        _eq("e-stop: still FAULT after reset while turning", estop["state"][7500], ST["ECU_STATE_FAULT"]),
        _eq("e-stop: STANDBY after reset at standstill", estop["state"][-1], ST["ECU_STATE_STANDBY"]),
    ], {"normal_stop": stop}


# --------------------------------------------------------------------------
# REQ-18  Robustness to plant uncertainty
# --------------------------------------------------------------------------
# The weakest plant drawn has about 81 % of nominal torque capacity, so the
# robustness sequences are run at 80 % of rating to keep steam in hand.
ROBUST_LOAD = 0.80


def random_plant(rng: random.Random) -> PlantParams:
    base = PlantParams()
    u = rng.uniform
    return dataclasses.replace(
        base,
        momentum_eff=base.momentum_eff * u(0.87, 1.13),
        velocity_coeff=base.velocity_coeff * u(0.95, 1.05),
        cda_nozzle=base.cda_nozzle * u(0.95, 1.05),
        inertia=base.inertia * u(0.7, 1.3),
        loss_c0=base.loss_c0 * u(0.5, 1.5),
        loss_c1=base.loss_c1 * u(0.5, 1.5),
        loss_c2=base.loss_c2 * u(0.5, 1.5),
        k_e=base.k_e * u(0.97, 1.03),
        r_source=base.r_source * u(0.8, 1.2),
        line_drop_k=base.line_drop_k * u(0.0, 2.5),
        valve_delay=base.valve_delay * u(0.5, 2.0),
        valve_stroke=base.valve_stroke * u(0.5, 2.5),
        temp_sensor_tau=base.temp_sensor_tau * u(0.5, 2.0),
    )


def robustness_runs(n: int = 30, seed: int = 2026):
    rng = random.Random(seed)
    rows = []
    for k in range(n):
        params = random_plant(rng)
        hold = steps_run(HOLD, params=params, seed=k, scale=ROBUST_LOAD)
        eco = steps_run(ECONOMY, params=params, seed=k, scale=ROBUST_LOAD)
        rows.append(dict(
            params=params,
            hold_dev=_band_dev(hold), eco_dev=_band_dev(eco),
            hold_ops=hold.valve_openings(), eco_ops=eco.valve_openings(),
            faults=_fault_bits(hold) | _fault_bits(eco),
            min_loads=min(hold["loads_enabled"].min(), eco["loads_enabled"].min()),
            t=hold["t"][::20], rpm_hold=hold["rpm"][::20], rpm_eco=eco["rpm"][::20],
        ))
    return rows


def case_robustness():
    rows = robustness_runs()
    return [
        _le("HOLD: worst speed deviation, 30 plants", max(r["hold_dev"] for r in rows), 300.0, "rpm"),
        _le("HOLD: most valve operations in the 5-step sequence", max(r["hold_ops"] for r in rows), 10),
        _le("ECONOMY: worst speed deviation, 30 plants", max(r["eco_dev"] for r in rows), BAND, "rpm"),
        _le("ECONOMY: most valve operations in the 5-step sequence", max(r["eco_ops"] for r in rows), 12),
        _eq("plants with a fault or a shed load", sum(1 for r in rows if r["faults"] or r["min_loads"] < eb.NUM_LOADS), 0),
    ], {"_robustness": rows}


# --------------------------------------------------------------------------
# REQ-19  Timer wrap
# --------------------------------------------------------------------------
def case_timer_wrap():
    demand = profile([(0.0, level(0.5)), (4.0, level(1.0)), (6.0, level(0.5))])
    offset = 2 ** 32 - 12_000_000        # wraps about 5 s into the scenario (after the pre-run)
    cfg = eb.default_config(**HOLD)
    res = run(Scenario("timer_wrap", 10.0, demand=demand,
                       description="Microsecond timer wraps to zero during a load step sequence"),
              cfg=cfg, timer_offset_us=offset)
    ref = run(Scenario("timer_wrap_ref", 10.0, demand=demand), cfg=cfg, timer_offset_us=0)
    wrapped = res.timer_start_us + int(res.scenario.duration_s * 1e6) > 2 ** 32
    return [
        _eq("timer wrapped during the run", float(wrapped), 1),
        _eq("faults", _fault_bits(res), 0),
        _le("difference in worst deviation against a run without the wrap",
            abs(_band_dev(res) - _band_dev(ref)), 10.0, "rpm"),
        _le("largest step in measured speed between control periods", np.abs(np.diff(res["rpm_meas"])).max(), 50.0, "rpm"),
    ], {}


# --------------------------------------------------------------------------
# REQ-20  Speed target: efficiency against rotor stress
# --------------------------------------------------------------------------
def case_speed_target():
    s = sizing.summary()
    return [
        _ge("net efficiency at target as a share of the model's peak",
            100.0 * s["net_efficiency"] / s["peak_efficiency"], 90.0, "%"),
        _le("disc stress at the trip speed as a share of yield",
            100.0 * s["stress_trip_mpa"] / sizing.DISC_YIELD_MPA, 50.0, "%"),
        _ge("speed margin from trip to disc yield", 100.0 * (s["yield_rpm"] / TRIP - 1.0), 40.0, "%"),
        _ge("rated load as a share of 3-nozzle capacity (reserve is the remainder)",
            100.0 * s["stages"][2].load_units_at_rated / 3.0, 85.0, "%"),
        _le("rated load as a share of 3-nozzle capacity", 100.0 * s["stages"][2].load_units_at_rated / 3.0, 96.0, "%"),
    ], {"_sizing": s}


# --------------------------------------------------------------------------
# Benchmark (not a requirement): ten minutes of varying load, three governors
# --------------------------------------------------------------------------
def duty_profile(duration: float = 600.0, seed: int = 11) -> Callable[[float], tuple]:
    rng = random.Random(seed)
    points, t = [(0.0, level(0.5))], 10.0
    while t < duration:
        points.append((t, tuple(float(rng.random() < 0.55) for _ in range(eb.NUM_LOADS))))
        t += rng.uniform(8.0, 40.0)
    return profile(points)


def benchmark():
    demand = duty_profile()
    runs = {
        "naive": run(Scenario("duty_naive", 600.0, demand=demand,
                              description="Speed-chasing governor: stage up or down whenever speed is 100 rpm off"),
                     controller="naive"),
        "hold": run(Scenario("duty_hold", 600.0, demand=demand), cfg=eb.default_config(**HOLD)),
        "economy": run(Scenario("duty_economy", 600.0, demand=demand), cfg=eb.default_config(**ECONOMY)),
    }
    stats = {}
    for name, res in runs.items():
        steam, energy = res.steam_kg(), res.load_kwh()
        stats[name] = dict(
            rpm_min=res["rpm"].min(), rpm_max=res["rpm"].max(),
            in_band=float(np.mean(np.abs(res["rpm"] - TARGET) <= BAND)) * 100.0,
            valve_ops=int(res["valve_ops"][-1]), ops_per_hour=res["valve_ops"][-1] * 6.0,
            steam_kg=steam, energy_kwh=energy, kg_per_kwh=steam / energy,
            ballast_kwh=float(np.trapezoid(res["ballast_w"], res["t"])) / 3.6e6,
            v_min=res["bus_v"].min(), v_max=res["bus_v"].max(),
        )
    return stats, runs


def policy_sweep(loads=None, duration: float = 400.0):
    """Steam use and valve operations against load, for the two policies (report only)."""
    loads = loads if loads is not None else [k / 16.0 for k in range(0, 17)]
    rows = []
    unlimited = dict(economy_enable=1, valve_ops_per_hour=1.0e6, valve_ops_burst=1.0e6)
    for frac in loads:
        eco = steady_run(frac, unlimited, duration)
        hold = steady_run(frac, HOLD, 60.0)
        ups = [t for t, a, b in _stage_changes(eco) if b > a]
        if len(ups) >= 2:
            span = (ups[0], ups[-1])
        else:
            span = (60.0, duration)
        rows.append(dict(
            load_w=3000.0 * frac,
            eco_steam=eco.steam_kg(*span) / (span[1] - span[0]),
            hold_steam=hold.steam_kg(10.0) / 50.0,
            eco_ops_h=eco.valve_openings(*span) / (span[1] - span[0]) * 3600.0,
            hold_ballast_w=float(hold["ballast_w"][hold.window(10.0, 60.0)].mean()),
        ))
    return rows


def _first(measures, text):
    return next(m for m in measures if text in m.name)


CASES = [
    Case("REQ-01", "Start", "From standstill the turbine reaches RUN within 90 s on the opposed pair of "
         "nozzles, without leaving the band at the top. No load is connected before RUN; all are "
         "connected within 2 s after.", case_start,
         lambda m: f"{_first(m, 'run request').value:.0f} s to RUN"),
    Case("REQ-02", "Steady load, HOLD", "At any constant load from 0 to 100 % of rating, HOLD keeps speed "
         "within 50 rpm of target and does not operate a valve.", case_hold_steady,
         lambda m: f"{_first(m, 'deviation').value:.0f} rpm, {_first(m, 'operations').value:.0f} valve operations"),
    Case("REQ-03", "Steady load, ECONOMY", "At any constant load, ECONOMY keeps speed between its two "
         "turn-round points, pulses no more often than once per 25 s, sends nothing to the ballast, and "
         "uses at least 25 % less steam than HOLD at half load.", case_economy_steady,
         lambda m: f"{_first(m, 'at 50 %').value:.0f} % less steam at half load, "
                   f"{_first(m, 'no load').value:.0f} % less at no load; pulses {_first(m, 'shortest').value:.0f} s apart or more"),
    Case("REQ-04", "Load steps", "Load steps across every stage boundary keep speed inside the band under "
         "both policies, with HOLD within 100 rpm, no load shed, and no more valve operations than the "
         "steps themselves require.", case_steps,
         lambda m: f"HOLD within {_first(m, 'HOLD: largest').value:.0f} rpm; "
                   f"{_first(m, 'HOLD: valve').value:.0f} valve operations for 5 steps"),
    Case("REQ-05", "Full-load swing", "Removing or applying the full rated load in one step keeps speed "
         "inside the band without a trip.", case_swing,
         lambda m: f"HOLD within {_first(m, 'HOLD').value:.0f} rpm of target"),
    Case("REQ-06", "Symmetric admission", "In steady running the open nozzles are always one of the "
         "symmetric patterns. Changes are make-before-break: the turbine is never on fewer nozzles than "
         "either pattern, and a transitional set lasts under 0.5 s.", case_symmetry,
         lambda m: f"transitions take {_first(m, 'longest').value:.2f} s; never below 2 nozzles in a 2-3 change"),
    Case("REQ-07", "No hunting, HOLD", "A load that crosses a stage boundary every 4 s causes at most 12 "
         "valve operations in 400 s, with the lockout taking over. A steady load causes none.",
         case_hunting_hold,
         lambda m: f"{_first(m, 'flickering load, 400 s').value:.0f} valve operations in 400 s "
                   f"(naive governor: {_first(m, 'naive speed-chasing governor, same').value:.0f})"),
    Case("REQ-08", "Bounded pulsing, ECONOMY", "Under the same flickering load ECONOMY stays within its "
         "valve budget, because valves move only at the turn-round speeds. With the budget cut to 30 "
         "operations per hour it stops pulsing and the ballast holds the ceiling.", case_hunting_economy,
         lambda m: f"{_first(m, 'in 400 s').value:.0f} valve operations in 400 s, inside the budget"),
    Case("REQ-09", "Valve fails closed", "A nozzle valve that does not open is detected within 0.6 s and "
         "designed around with the best remaining pattern. No trip, no load shed.", case_valve_failed_closed,
         lambda m: f"detected in {_first(m, 'time from command').value:.2f} s, carried on with three nozzles"),
    Case("REQ-10", "Valve stuck open", "A nozzle valve that does not close trips the turbine within 0.5 s "
         "and closes the main stop valve.", case_valve_stuck_open,
         lambda m: f"tripped in {_first(m, 'time from close').value:.2f} s"),
    Case("REQ-11", "Steam pressure sag", "As boiler pressure falls each nozzle is worth less. At part load "
         "the scheduler adds a nozzle unprompted and removes it when pressure recovers. At full load it "
         "sheds by priority, stays in the band, and reconnects within 15 s of recovery.", case_steam_sag,
         lambda m: f"third nozzle added at 6.5 bar; speed within {_first(m, 'part load: largest').value:.0f} rpm"),
    Case("REQ-12", "Wet steam", "Steam with less than 5 K of superheat is not admitted at start. Steam that "
         "cools while running raises a warning.", case_wet_steam,
         lambda m: "start refused at 181 C; warning raised when running steam cooled"),
    Case("REQ-13", "Overspeed trip", "With three nozzles seized open, the ballast open-circuit, and the "
         "valve monitor and voltage cross-check disabled, the overspeed trip closes the main stop valve within 25 ms of true "
         "speed reaching 25,300 rpm and speed peaks less than 150 rpm above that.", case_overspeed,
         lambda m: f"{_first(m, 'delay').value:.0f} ms, {_first(m, 'peak').value:.0f} rpm above threshold"),
    Case("REQ-14", "Speed signal lost", "Loss of the generator frequency signal trips the turbine within "
         "60 ms. The fault cannot be reset while speed is unknown and the hold time has not elapsed.",
         case_tach_loss, lambda m: f"{_first(m, 'last edge').value:.0f} ms"),
    Case("REQ-15", "Speed signal noise", "5 false edges per second and 1 % missing edges cause no fault, "
         "no valve operation and less than 100 rpm deviation. Noise thirty times worse ends in a trip, "
         "never in a speed excursion.", case_tach_noise,
         lambda m: f"no fault, {_first(m, 'true speed deviation').value:.0f} rpm deviation"),
    Case("REQ-16", "Speed signal reading low", "A frequency signal that consistently reads half speed is "
         "caught by the generator-voltage cross-check within 0.5 s, before true speed leaves the band.",
         case_tach_half, lambda m: f"tripped in {_first(m, 'time to trip').value:.2f} s"),
    Case("REQ-17", "Stop and e-stop", "A stop request or e-stop closes every steam valve and drops the "
         "loads in the same control period. An e-stop stays latched until reset at standstill.", case_stops,
         lambda m: "yes"),
    Case("REQ-18", "Robustness", "With no retuning, both policies keep the load-step sequence inside the "
         "band on 30 random plants (momentum transfer +/-13 %, nozzle velocity +/-5 %, inertia +/-30 %, "
         "valve stroke x0.5 to x2.5, drag +/-50 %, line droop x0 to x2.5 and others), with no hunting, no "
         "fault and no load shed.", case_robustness,
         lambda m: f"worst case {_first(m, 'HOLD: worst').value:.0f} rpm (HOLD), "
                   f"{_first(m, 'ECONOMY: worst').value:.0f} rpm (ECONOMY)"),
    Case("REQ-19", "Timer wrap", "Speed measurement and control are unaffected when the 32-bit "
         "microsecond timer wraps.", case_timer_wrap, lambda m: "yes"),
    Case("REQ-20", "Speed target", "The target speed gives at least 90 % of the model's peak efficiency "
         "while keeping disc stress at the trip speed under half of yield, and three nozzles carry the "
         "rated load with 4 to 15 % in reserve.", case_speed_target,
         lambda m: f"{_first(m, 'net efficiency').value:.0f} % of peak efficiency at "
                   f"{_first(m, 'disc stress').value:.0f} % of yield"),
]
