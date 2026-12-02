"""Speed measurement, exercised through the public step function."""
import pytest

from bench import Bench
from sim import ecu_binding as eb


@pytest.mark.parametrize("rpm", [500.0, 3000.0, 12345.0, 20000.0, 23000.0])
def test_reads_constant_speed(rpm):
    b = Bench()
    out = b.step(1500, rpm=rpm)
    assert out.rpm_raw == pytest.approx(rpm, rel=1e-3)
    assert out.rpm == pytest.approx(rpm, rel=2e-3)


def test_unaffected_by_timer_wrap():
    b = Bench(start_us=2 ** 32 - 300_000)        # wraps 0.3 s in
    worst = 0.0
    b.step(200, rpm=20000.0)
    for _ in range(600):
        out = b.step(1)
        worst = max(worst, abs(out.rpm_raw - 20000.0))
    assert b.now_us < 1_000_000                   # the wrap did happen
    assert worst < 20.0


def test_single_false_edge_is_ignored():
    b = Bench()
    b.step(1000, rpm=20000.0)
    b.false_edge(offset_us=100)
    worst = 0.0
    for _ in range(50):
        out = b.step(1)
        worst = max(worst, abs(out.rpm_raw - 20000.0))
    assert worst < 20.0


def test_single_missed_edge_is_ignored():
    b = Bench()
    b.step(1000, rpm=20000.0)
    b.step(3, drop_edges=True)                    # exactly one edge falls in 3 ms at 20,000 rpm
    worst = 0.0
    for _ in range(50):
        out = b.step(1)
        worst = max(worst, abs(out.rpm_raw - 20000.0))
    assert worst < 20.0


def test_consistent_new_level_is_accepted():
    # A real change that arrives as a jump (signal back after a dropout) must be believed.
    b = Bench()
    b.step(1000, rpm=20000.0)
    out = b.step(60, rpm=14000.0)
    assert out.rpm_raw == pytest.approx(14000.0, rel=1e-3)


def test_speed_decays_when_edges_stop():
    b = Bench()
    b.step(1000, rpm=20000.0)
    out = b.step(8, drop_edges=True)              # under 4 periods of silence: hold
    assert out.rpm_raw == pytest.approx(20000.0, rel=1e-3)
    out = b.step(40, drop_edges=True)             # 48 ms of silence: capped at 4 edges / 48 ms
    assert out.rpm_raw < 6000.0
    out = b.step(300, drop_edges=True)            # past the standstill timeout
    assert out.rpm_raw == 0.0


def test_first_period_after_standstill_is_not_a_speed():
    b = Bench()
    b.step(1000, rpm=20000.0)
    b.step(1000, rpm=0.0)                         # stopped for 1 s
    readings = [b.step(1, rpm=600.0).rpm_raw for _ in range(400)]
    # Never anything wild: the first edge only re-arms, later ones measure 600 rpm.
    assert max(readings) == pytest.approx(600.0, rel=1e-2)


def test_noise_flag_trips_only_when_turning():
    b = Bench()
    b.analog["bus_v"] = 50.06                     # consistent with 20,000 rpm, so no mismatch fault
    for _ in range(1500):
        b.step(1, rpm=20000.0)
        if b.now_us % 7000 == 0:
            b.false_edge(offset_us=300)
    out = b.step(1)
    assert out.faults == 0                        # STANDBY: tachometer noise is not acted on
    assert out.state == eb.CONST["ECU_STATE_STANDBY"]
