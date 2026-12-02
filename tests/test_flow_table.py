"""The firmware's tabulated flow function against the closed-form expression."""
import numpy as np

from sim import ecu_binding as eb
from sim.plant import PSI_STAR, PlantParams, flow_fn


def test_flow_table_matches_formula():
    worst = 0.0
    for r in np.linspace(0.30, 0.9999, 2000):
        exact = flow_fn(float(r)) / PSI_STAR
        table = eb.LIB.ecu_flow_fn_norm(float(r))
        worst = max(worst, abs(table - exact))
    assert worst < 2e-3                           # 0.2 % of the choked value


def test_flow_table_limits():
    assert eb.LIB.ecu_flow_fn_norm(0.2) == 1.0
    assert eb.LIB.ecu_flow_fn_norm(1.0) == 0.0
    assert eb.LIB.ecu_flow_fn_norm(1.5) == 0.0
    assert eb.LIB.ecu_flow_fn_norm(float("nan")) == 1.0


def test_controller_model_matches_reference_plant():
    """The constants compiled into the ECU are the reference plant's, to 0.2 %."""
    cfg, p = eb.default_config(), PlantParams()
    pairs = [
        (cfg.nozzle_k_kgs_per_pa, p.nozzle_k()),
        (cfg.valve_k_kgs_per_pa, p.valve_k()),
        (cfg.jet_velocity_mps, p.choked_jet_velocity()),
        (cfg.disc_radius_m, p.disc_radius),
        (cfg.momentum_eff, p.momentum_eff),
        (cfg.gen_kt_nm_per_a, p.k_e),
        (cfg.gen_rs_ohm, p.r_source),
        (cfg.dump_r_ohm, p.r_dump),
        (cfg.loss_c0_nm, p.loss_c0), (cfg.loss_c1, p.loss_c1), (cfg.loss_c2, p.loss_c2),
    ]
    for got, want in pairs:
        assert abs(got - want) <= 2e-3 * abs(want)
    assert list(cfg.load_nominal_w) == list(p.load_nominal_w)
