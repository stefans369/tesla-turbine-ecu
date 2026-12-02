"""The controller's constants, the plant model and the sizing all describe the same machine."""
import pytest

from bench import Bench
from sim import ecu_binding as eb
from sim import sizing
from sim.plant import PlantParams


def test_controller_model_matches_reference_plant():
    cfg, p = eb.default_config(), PlantParams()
    pairs = [
        (cfg.nozzle_k, p.nozzle_k),
        (cfg.nozzle_velocity_coeff, p.velocity_coeff),
        (cfg.steam_gamma, p.gamma), (cfg.steam_r, p.r_gas), (cfg.exhaust_pa, p.p_exhaust),
        (cfg.disc_radius_m, p.disc_radius),
        (cfg.momentum_eff, p.momentum_eff),
        (cfg.gen_kt_nm_per_a, p.k_e), (cfg.gen_rs_ohm, p.r_source), (cfg.ballast_r_ohm, p.r_ballast),
        (cfg.loss_c0_nm, p.loss_c0), (cfg.loss_c1, p.loss_c1), (cfg.loss_c2, p.loss_c2),
        (float(cfg.tach_ppr), float(p.pole_pairs)),
        (cfg.rpm_target, sizing.TARGET_RPM), (cfg.overspeed_trip_rpm, sizing.TRIP_RPM),
    ]
    for got, want in pairs:
        assert abs(got - want) <= 2e-3 * abs(want)
    assert list(cfg.load_nominal_w) == list(p.load_nominal_w)


def test_controller_and_plant_agree_on_what_a_nozzle_is_worth():
    b = Bench()
    out = b.step(500)
    p = PlantParams()
    w = sizing.TARGET_RPM * 2.0 * 3.141592653589793 / 60.0
    assert out.stage_power_w == pytest.approx(p.nozzle_torque(10.0e5, 473.15, w) * w, rel=5e-3)
    assert out.jet_velocity_mps == pytest.approx(p.jet_velocity(10.0e5, 473.15), rel=2e-3)


def test_three_nozzles_carry_the_rating_with_reserve():
    stages = sizing.stage_table(PlantParams())
    assert stages[2].electrical_w > 3000.0
    assert 2.6 < stages[2].load_units_at_rated < 2.9
    assert stages[0].electrical_w < stages[1].electrical_w < stages[2].electrical_w


# Saturation temperature of water, steam-table values (bar abs, deg C)
SATURATION = [(2.0, 120.2), (4.0, 143.6), (6.0, 158.8), (8.0, 170.4), (10.0, 179.9), (12.0, 188.0),
              (15.0, 198.3), (20.0, 212.4)]


@pytest.mark.parametrize("p_bar,t_sat_c", SATURATION)
def test_saturation_fit_is_within_3_kelvin(p_bar, t_sat_c):
    b = Bench(eb.default_config(steam_max_pa=25.0e5))
    b.analog.update(steam_pa=p_bar * 1.0e5, steam_temp_k=t_sat_c + 273.15 + 10.0)   # 10 K of superheat
    out = b.step(500)
    assert abs(out.superheat_k - 10.0) < 3.0
