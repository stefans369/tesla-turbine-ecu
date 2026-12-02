"""Sequencing, fault latching and output safety, without the plant model."""
import math

import pytest

from bench import Bench
from sim import ecu_binding as eb

ST = eb.CONST


def outputs_safe(out):
    return out.valve_cmd == 0.0 and out.trip_valve_open == 0 and out.load_enable_mask == 0


def test_init_then_standby_with_safe_outputs():
    b = Bench()
    out = b.step(1)
    assert out.state == ST["ECU_STATE_INIT"] and outputs_safe(out)
    out = b.step(150)
    assert out.state == ST["ECU_STATE_STANDBY"] and outputs_safe(out)


def test_run_request_starts_spinup_and_opens_shutoff_valve():
    b = Bench()
    b.step(150)
    b.commands["run_request"] = 1
    out = b.step(5)
    assert out.state == ST["ECU_STATE_SPINUP"]
    assert out.trip_valve_open == 1
    assert out.load_enable_mask == 0             # never any load during spin-up
    assert 0.0 < out.valve_cmd <= 1.0


def test_start_fail_when_rotor_never_turns():
    b = Bench()
    b.step(150)
    b.commands["run_request"] = 1
    out = b.step(3100)                            # air applied, no tachometer edges
    assert out.faults == ST["ECU_FAULT_START_FAIL"]
    assert out.state == ST["ECU_STATE_FAULT"] and outputs_safe(out)


def test_valve_not_following_trips():
    b = Bench()
    b.valve_follows = False                       # feedback stays at zero
    b.step(150)
    b.commands["run_request"] = 1
    out = b.step(1500)                            # governor opens the valve, feedback does not move
    assert out.faults == ST["ECU_FAULT_VALVE_STUCK"]
    assert outputs_safe(out)


def test_estop_latches_and_needs_standstill_and_reset():
    b = Bench()
    b.step(150)
    b.commands["estop"] = 1
    out = b.step(1)
    assert out.faults == ST["ECU_FAULT_ESTOP"] and outputs_safe(out)
    b.commands["estop"] = 0
    out = b.step(500)
    assert out.state == ST["ECU_STATE_FAULT"]     # releasing the button is not a reset
    b.commands["fault_reset"] = 1
    out = b.step(2)
    assert out.state == ST["ECU_STATE_STANDBY"] and out.faults == 0


def test_no_reset_while_run_is_still_requested():
    b = Bench()
    b.step(150)
    b.commands.update(estop=1, run_request=1)
    b.step(1)
    b.commands.update(estop=0, fault_reset=1)
    out = b.step(500)
    assert out.state == ST["ECU_STATE_FAULT"]     # would restart by itself otherwise
    b.commands["run_request"] = 0
    out = b.step(2)
    assert out.state == ST["ECU_STATE_STANDBY"]


@pytest.mark.parametrize("field,value", [("plenum_pa", 0.0), ("plenum_pa", 20.0e5),
                                         ("supply_pa", 0.0), ("plenum_pa", math.nan),
                                         ("supply_pa", math.nan)])
def test_bad_pressure_reading_trips_and_never_reaches_the_valve(field, value):
    b = Bench()
    b.step(150)
    b.commands["run_request"] = 1
    b.step(50, rpm=0.0)
    b.analog[field] = value
    for _ in range(30):
        out = b.step(1)
        assert 0.0 <= out.valve_cmd <= 1.0        # in range and not NaN on the way to the trip
        assert 0.0 <= out.dump_duty <= 1.0
    assert out.faults & ST["ECU_FAULT_PRESSURE_SENSOR"]
    assert outputs_safe(out)


def test_overspeed_trips_from_standby_too():
    # Something else is driving the rotor (leaking valve, wrong plumbing).
    b = Bench()
    b.step(150)
    out = b.step(1500, rpm=23500.0)
    assert out.faults & ST["ECU_FAULT_OVERSPEED"]
    assert out.dump_duty == 1.0 and outputs_safe(out)


def test_backup_overspeed_from_generator_voltage_without_tachometer():
    b = Bench()
    b.step(150)
    b.analog["bus_v"] = 0.0239 * 25000.0 * 2.0 * math.pi / 60.0   # EMF of 25,000 rpm, no edges at all
    out = b.step(100)
    assert out.faults & ST["ECU_FAULT_OVERSPEED"]


def test_tach_fault_cannot_be_reset_before_hold_time():
    cfg = eb.default_config(fault_blind_hold_ms=2000)
    b = Bench(cfg)
    b.step(150)
    b.commands["run_request"] = 1
    b.analog["bus_v"] = 50.06
    b.step(300, rpm=20000.0)                      # turning, in SPINUP
    b.step(60, drop_edges=True)                   # signal gone
    out = b.step(1, drop_edges=True)
    assert out.faults & ST["ECU_FAULT_TACH_LOSS"]
    b.commands.update(run_request=0, fault_reset=1)
    out = b.step(1000, drop_edges=True)
    assert out.state == ST["ECU_STATE_FAULT"] and out.dump_duty == 1.0
    out = b.step(1100, drop_edges=True)
    assert out.state == ST["ECU_STATE_STANDBY"]


def test_struct_sizes_agree_with_header():
    import ctypes
    assert ctypes.sizeof(eb.Inputs) == eb.LIB.ecu_inputs_sizeof()
    assert ctypes.sizeof(eb.Outputs) == eb.LIB.ecu_outputs_sizeof()
    assert ctypes.sizeof(eb.Config) == eb.LIB.ecu_config_sizeof()
