"""Valve patterns, sequencing and health monitoring."""
import ctypes
import itertools

from bench import Bench
from sim import ecu_binding as eb

ST = eb.CONST
ALL = eb.BOTTOM | eb.TOP | eb.LEFT | eb.RIGHT


def pattern(stages, available):
    got = ctypes.c_uint32()
    mask = eb.LIB.ecu_valve_pattern(stages, available, ctypes.byref(got))
    return mask, got.value


def test_normal_patterns_are_the_symmetric_ones():
    assert pattern(0, ALL) == (0, 0)
    assert pattern(1, ALL) == (eb.BOTTOM, 1)
    assert pattern(2, ALL) == (eb.BOTTOM | eb.TOP, 2)
    assert pattern(3, ALL) == (eb.BOTTOM | eb.LEFT | eb.RIGHT, 3)


def test_pattern_table_for_every_combination_of_failed_valves():
    for available, stages in itertools.product(range(16), range(5)):
        mask, got = pattern(stages, available)
        assert mask & ~available == 0                       # never a failed valve
        assert bin(mask).count("1") == got
        assert got == min(stages, bin(available).count("1"))  # as many as asked for, if they exist


def test_fallbacks_prefer_the_most_balanced_set():
    assert pattern(2, ALL & ~eb.TOP)[0] == eb.LEFT | eb.RIGHT        # 120 degrees apart
    assert pattern(2, ALL & ~eb.BOTTOM)[0] == eb.LEFT | eb.RIGHT
    assert pattern(3, ALL & ~eb.LEFT)[0] == eb.BOTTOM | eb.TOP | eb.RIGHT
    assert pattern(1, ALL & ~eb.BOTTOM)[0] == eb.TOP


def test_runup_opens_the_opposed_pair():
    b = Bench()
    out = b.to_spinup()
    assert out.state == ST["ECU_STATE_SPINUP"]
    assert out.valve_mask == eb.BOTTOM | eb.TOP
    assert out.trip_valve_open == 1
    assert out.load_enable_mask == 0


def test_valve_that_does_not_open_is_designed_around():
    b = Bench()
    b.valve_follows = ALL & ~eb.TOP                         # TOP never reports open
    out = b.to_spinup()
    out = b.step(500)
    assert out.faults == 0
    assert out.warnings & ST["ECU_WARN_VALVE_DEGRADED"]
    assert out.valves_available == ALL & ~eb.TOP
    assert out.valve_mask == eb.LEFT | eb.RIGHT             # next best pair


def test_valve_that_reports_open_when_commanded_closed_trips():
    b = Bench()
    b.to_standby()
    b.valve_forced_open = eb.RIGHT
    out = b.step(400)
    assert out.faults == ST["ECU_FAULT_VALVE_STUCK_OPEN"]
    assert out.valve_mask == 0 and out.trip_valve_open == 0


def test_openings_are_counted_per_valve():
    b = Bench()
    b.to_spinup()
    out = b.step(10)
    assert list(out.valve_ops) == [1, 1, 0, 0]
