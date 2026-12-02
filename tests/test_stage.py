"""Stage scheduler behaviours that are easiest to see in closed loop."""
import dataclasses

import numpy as np

from sim import ecu_binding as eb
from sim.plant import PlantParams
from sim.runner import Scenario, run
from sim.validation import ECONOMY, HOLD, TARGET, _stage_changes, flicker, level


def test_hold_does_not_toggle_on_a_noisy_load_at_a_stage_boundary():
    # 0.99 kW is just what one nozzle carries with its reserve; make the load
    # current five times noisier than the reference sensor.
    params = dataclasses.replace(PlantParams(), current_noise_a=0.10)
    res = run(Scenario("boundary", 120.0, demand=lambda t: (1.0, 0.32, 0.0, 0.0)),
              cfg=eb.default_config(**HOLD), params=params)
    assert res.valve_openings() <= 1
    assert np.abs(res["rpm"] - TARGET).max() < 100.0


def test_hold_lockout_backs_off():
    res = run(Scenario("flicker", 400.0, demand=flicker), cfg=eb.default_config(**HOLD))
    # the first lockout is 30 s; by the end it has doubled at least twice
    assert res["lockout_s"].max() >= 119.0


def test_real_load_swings_are_followed_not_locked_out():
    # A load that genuinely moves by more than half a nozzle each time is not hunting.
    big = lambda t: level(0.2) if int(t / 8.0) % 2 == 0 else level(0.9)
    res = run(Scenario("big_swings", 120.0, demand=big), cfg=eb.default_config(**HOLD))
    assert res["lockout_s"].max() == 0.0
    assert len(_stage_changes(res)) >= 14


def test_economy_pulse_period_is_set_by_rotor_inertia():
    def period(inertia_scale):
        params = dataclasses.replace(PlantParams(), inertia=PlantParams().inertia * inertia_scale)
        res = run(Scenario("period", 400.0, demand=lambda t: level(0.5)),
                  cfg=eb.default_config(**ECONOMY), params=params)
        ups = [t for t, a, b in _stage_changes(res) if b > a]
        return float(np.mean(np.diff(ups)))
    full, lighter = period(1.0), period(0.75)
    assert 0.65 < lighter / full < 0.85


def test_economy_suspends_itself_if_pulses_come_too_fast():
    # A rotor with a fifth of the inertia would pulse every few seconds.
    params = dataclasses.replace(PlantParams(), inertia=PlantParams().inertia * 0.2)
    res = run(Scenario("light_rotor", 300.0, demand=lambda t: level(0.5)),
              cfg=eb.default_config(**ECONOMY), params=params)
    assert (res["policy"] == eb.CONST["ECU_POLICY_HOLD"]).mean() > 0.5       # mostly holding
    assert res.valve_openings() <= 12
    assert res["faults"].max() == 0
    assert np.abs(res["rpm"] - TARGET).max() <= 1000.0


def test_ballast_feed_forward_catches_a_load_rejection():
    demand = lambda t: level(1.0) if t < 3.0 else level(0.0)
    with_ff = run(Scenario("rejection", 10.0, demand=demand), cfg=eb.default_config(**HOLD))
    assert with_ff["rpm"].max() - TARGET < 150.0
    assert with_ff["ballast_w"].max() > 2500.0     # the ballast took the load for a moment
