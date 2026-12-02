"""Governor behaviours that are easiest to see in closed loop."""
import numpy as np

from sim import ecu_binding as eb
from sim.runner import Scenario, run
from sim.validation import TARGET, level, profile


def test_no_windup_after_long_saturation():
    # Supply collapses for 12 s (governor saturated, loads shed), then returns.
    supply = lambda t: 3.0e5 if 2.0 <= t < 14.0 else 8.0e5
    res = run(Scenario("windup", 30.0, supply_pa=supply))
    after = res.window(14.0, 30.0)
    assert res["faults"].max() == 0
    assert res["rpm"][after].max() - TARGET < 300.0
    assert res["loads_enabled"][-1] == eb.NUM_LOADS


def test_feed_forward_does_the_work_on_a_load_step():
    demand = profile([(0.0, level(0.25)), (2.0, level(0.75))])
    with_ff = run(Scenario("ff", 5.0, demand=demand))
    without = run(Scenario("no_ff", 5.0, demand=demand), cfg=eb.default_config(gen_kt_nm_per_a=0.0))
    dip_ff = TARGET - with_ff["rpm"].min()
    dip_no = TARGET - without["rpm"].min()
    assert dip_ff < 0.5 * dip_no


def test_valve_map_tracks_supply_changes():
    # A 2 bar supply swing at constant load should barely move plenum pressure or speed.
    supply = lambda t: 8.0e5 if t < 2.0 else 6.5e5 + 1.5e5 * np.cos(2.0 * np.pi * 0.5 * (t - 2.0))
    res = run(Scenario("supply_swing", 10.0, demand=lambda t: level(0.6), supply_pa=supply))
    m = res.window(2.0, 10.0)
    assert np.abs(res["rpm"][m] - TARGET).max() < 100.0
    assert res["faults"].max() == 0


def test_idle_is_stable_with_nozzle_unchoked():
    res = run(Scenario("idle", 8.0, demand=lambda t: level(0.0)))
    m = res.window(2.0, 8.0)
    assert res["plenum_pa"][m].mean() < 1.9e5                 # below the choking pressure
    assert np.ptp(res["rpm"][m]) < 30.0
