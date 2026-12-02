"""Sequencing, fault latching and output safety, without the plant model."""
import math

import pytest

from bench import Bench, emf_volts
from sim import ecu_binding as eb

ST = eb.CONST


def outputs_safe(out):
    return out.valve_mask == 0 and out.trip_valve_open == 0 and out.load_enable_mask == 0


def test_init_then_standby_with_safe_outputs():
    b = Bench()
    out = b.step(1)
    assert out.state == ST["ECU_STATE_INIT"] and outputs_safe(out)
    out = b.step(150)
    assert out.state == ST["ECU_STATE_STANDBY"] and outputs_safe(out)


def test_steam_must_be_good_for_a_full_second_before_admission():
    b = Bench()
    b.to_standby()
    b.commands["run_request"] = 1
    out = b.step(500)
    assert out.state == ST["ECU_STATE_STANDBY"] and outputs_safe(out)
    assert out.warnings & ST["ECU_WARN_NOT_READY"]
    out = b.step(600)
    assert out.state == ST["ECU_STATE_SPINUP"]


@pytest.mark.parametrize("pressure,temp_c", [(10.0e5, 181.0), (3.0e5, 200.0), (15.0e5, 200.0)])
def test_unfit_steam_is_not_admitted(pressure, temp_c):
    # too wet, too little pressure, and wet again (15 bar saturates at 198 C)
    b = Bench(eb.default_config(steam_max_pa=20.0e5))
    b.analog.update(steam_pa=pressure, steam_temp_k=temp_c + 273.15)
    b.to_standby()
    b.commands["run_request"] = 1
    out = b.step(3000)
    assert out.state == ST["ECU_STATE_STANDBY"] and outputs_safe(out)
    assert out.warnings & ST["ECU_WARN_NOT_READY"]


def test_start_fail_when_rotor_never_turns():
    b = Bench()
    b.to_spinup()
    out = b.step(5100)                            # steam admitted, no speed signal
    assert out.faults == ST["ECU_FAULT_START_FAIL"]
    assert out.state == ST["ECU_STATE_FAULT"] and outputs_safe(out)


def test_estop_latches_and_needs_standstill_and_reset():
    b = Bench()
    b.to_standby()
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
    b.to_standby()
    b.commands.update(estop=1, run_request=1)
    b.step(1)
    b.commands.update(estop=0, fault_reset=1)
    out = b.step(500)
    assert out.state == ST["ECU_STATE_FAULT"]     # would restart by itself otherwise
    b.commands["run_request"] = 0
    out = b.step(2)
    assert out.state == ST["ECU_STATE_STANDBY"]


@pytest.mark.parametrize("field,value", [("steam_pa", 0.0), ("steam_pa", 60.0e5),
                                         ("steam_temp_k", 0.0), ("steam_temp_k", 2000.0),
                                         ("steam_pa", math.nan), ("steam_temp_k", math.nan)])
def test_bad_steam_reading_trips_and_never_reaches_an_actuator(field, value):
    b = Bench()
    b.to_spinup()
    b.analog[field] = value
    for _ in range(80):
        out = b.step(1, rpm=5000.0)
        assert 0.0 <= out.ballast_duty <= 1.0     # in range and not NaN on the way to the trip
        assert out.valve_mask in range(16)
    assert out.faults & ST["ECU_FAULT_STEAM_SENSOR"]
    assert outputs_safe(out)


def test_overpressure_trips():
    b = Bench()
    b.to_spinup()
    b.analog["steam_pa"] = 14.0e5
    out = b.step(100, rpm=5000.0)
    assert out.faults & ST["ECU_FAULT_STEAM_OVERPRESSURE"]
    assert outputs_safe(out)


def test_overspeed_trips_from_standby_too():
    # Something else is driving the rotor (a leaking valve, wrong plumbing).
    b = Bench()
    b.to_standby()
    out = b.step(1500, rpm=25800.0)
    assert out.faults & ST["ECU_FAULT_OVERSPEED"]
    assert out.ballast_duty == 1.0 and outputs_safe(out)


def test_backup_overspeed_from_generator_voltage_without_a_speed_signal():
    b = Bench()
    b.to_standby()
    b.track_voltage = False
    b.analog["bus_v"] = emf_volts(27500.0)        # EMF of 27,500 rpm, no edges at all
    out = b.step(100)
    assert out.faults & ST["ECU_FAULT_OVERSPEED"]


def test_frequency_and_voltage_disagreeing_trips_when_turning():
    b = Bench()
    b.to_spinup()
    b.track_voltage = False
    b.analog["bus_v"] = emf_volts(20000.0)
    out = b.step(400, rpm=10000.0)                # frequency says 10,000 rpm, voltage says 20,000
    assert out.faults & ST["ECU_FAULT_SPEED_MISMATCH"]
    assert outputs_safe(out)


def test_speed_signal_fault_cannot_be_reset_before_hold_time():
    cfg = eb.default_config(fault_blind_hold_ms=2000)
    b = Bench(cfg)
    b.to_spinup()
    b.step(300, rpm=20000.0)                      # turning, in SPINUP
    b.step(60, drop_edges=True)                   # signal gone
    out = b.step(1, drop_edges=True)
    assert out.faults & ST["ECU_FAULT_TACH_LOSS"]
    b.commands.update(run_request=0, fault_reset=1)
    out = b.step(1000, drop_edges=True)
    assert out.state == ST["ECU_STATE_FAULT"] and out.ballast_duty == 1.0
    out = b.step(1100, drop_edges=True)
    assert out.state == ST["ECU_STATE_STANDBY"]


def test_struct_sizes_agree_with_header():
    import ctypes
    assert ctypes.sizeof(eb.Inputs) == eb.LIB.ecu_inputs_sizeof()
    assert ctypes.sizeof(eb.Outputs) == eb.LIB.ecu_outputs_sizeof()
    assert ctypes.sizeof(eb.Config) == eb.LIB.ecu_config_sizeof()
