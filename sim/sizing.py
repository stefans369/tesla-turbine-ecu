"""Where the reference design's numbers come from.

    python -m sim.sizing                 # the reference machine
    python -m sim.sizing --disc-mm 250   # same rim speed on a different disc

Everything here is derived from PlantParams, so the document, the plant model
and the controller's constants cannot drift apart without a test noticing.
"""
from __future__ import annotations

import argparse
import math
from dataclasses import dataclass

from .plant import RPM, PlantParams

BOILER_PA = 10.0e5
STEAM_K = 473.15
TARGET_RPM = 23000.0
TRIP_RPM = 25300.0

# Disc material: 17-4 PH stainless, condition H1025, nominal room-temperature values
DISC_DENSITY = 7800.0        # kg/m^3
DISC_POISSON = 0.29
DISC_YIELD_MPA = 1000.0


def disc_stress_mpa(rim_speed: float) -> float:
    """Peak hoop stress of a thin rotating disc with a small central hole.

    sigma = (3 + nu) / 4 * rho * u^2, at the bore. Exhaust ports and bolt
    holes raise the real figure; this is a first check, not a rotor design.
    """
    return (3.0 + DISC_POISSON) / 4.0 * DISC_DENSITY * rim_speed ** 2 / 1.0e6


@dataclass
class Stage:
    nozzles: int
    inlet_pa: float
    steam_kgs: float
    shaft_w: float           # turbine torque times speed
    net_shaft_w: float       # after rotor drag
    electrical_w: float      # what the DC bus can deliver
    load_units_at_rated: float


def stage_table(p: PlantParams, rpm: float = TARGET_RPM, boiler_pa: float = BOILER_PA,
                steam_k: float = STEAM_K, rated_w: float = 3000.0) -> list[Stage]:
    w = rpm * RPM
    emf = p.k_e * w
    rows = []
    for n in (1, 2, 3):
        inlet = p.chest_pressure(boiler_pa, steam_k, n)
        t1 = p.nozzle_torque(inlet, steam_k, w)
        shaft = n * t1 * w
        net = shaft - p.loss_torque(w) * w
        current = net / emf
        electrical = emf * current - p.r_source * current ** 2
        # rated load in units of one nozzle at this stage's inlet pressure
        i_rated = (emf - math.sqrt(emf * emf - 4.0 * p.r_source * rated_w)) / (2.0 * p.r_source)
        units = (p.k_e * i_rated + p.loss_torque(w)) / t1
        rows.append(Stage(n, inlet, n * p.nozzle_flow(inlet, steam_k), shaft, net, electrical, units))
    return rows


def net_efficiency_curve(p: PlantParams, rpms, nozzles: int = 3, boiler_pa: float = BOILER_PA,
                         steam_k: float = STEAM_K):
    """Net shaft power over the isentropic power of the steam used, against speed."""
    inlet = p.chest_pressure(boiler_pa, steam_k, nozzles)
    mdot = nozzles * p.nozzle_flow(inlet, steam_k)
    ideal = mdot * p.spouting_velocity(inlet, steam_k) ** 2 / 2.0
    out = []
    for rpm in rpms:
        w = rpm * RPM
        out.append((nozzles * p.nozzle_torque(inlet, steam_k, w) - p.loss_torque(w)) * w / ideal)
    return out


def free_run_rpm(p: PlantParams, nozzles: int, boiler_pa: float = BOILER_PA, steam_k: float = STEAM_K) -> float:
    """Speed an unloaded rotor settles at with this many nozzles open (bisection)."""
    inlet = p.chest_pressure(boiler_pa, steam_k, nozzles)
    lo, hi = 0.0, p.jet_velocity(inlet, steam_k) / p.disc_radius
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if nozzles * p.nozzle_torque(inlet, steam_k, mid) > p.loss_torque(mid):
            lo = mid
        else:
            hi = mid
    return lo / RPM


def summary(p: PlantParams | None = None, rpm: float = TARGET_RPM) -> dict:
    p = p if p is not None else PlantParams()
    w = rpm * RPM
    rim = w * p.disc_radius
    stages = stage_table(p, rpm)
    s3 = stages[2]
    spout = p.spouting_velocity(s3.inlet_pa, STEAM_K)
    jet = p.jet_velocity(s3.inlet_pa, STEAM_K)
    isentropic_w = s3.steam_kgs * spout ** 2 / 2.0
    rpms = [100.0 * k for k in range(80, 451)]
    eff = net_efficiency_curve(p, rpms)
    k_best = max(range(len(rpms)), key=lambda k: eff[k])
    eff_target = net_efficiency_curve(p, [rpm])[0]
    kinetic = 0.5 * p.inertia * w * w
    return dict(
        rpm=rpm, rim_speed=rim, spouting_velocity=spout, jet_velocity=jet, velocity_ratio=rim / spout,
        stages=stages, isentropic_w=isentropic_w,
        net_efficiency=eff_target, peak_efficiency=eff[k_best], peak_efficiency_rpm=rpms[k_best],
        stress_target_mpa=disc_stress_mpa(rim),
        stress_trip_mpa=disc_stress_mpa(TRIP_RPM * RPM * p.disc_radius),
        stress_peak_eff_mpa=disc_stress_mpa(rpms[k_best] * RPM * p.disc_radius),
        yield_rpm=math.sqrt(DISC_YIELD_MPA / disc_stress_mpa(rim)) * rpm,
        free_run_rpm=[free_run_rpm(p, n) for n in (1, 2, 3)],
        kinetic_j=kinetic, inertia_seconds=kinetic / s3.net_shaft_w,
        accel_rpm_s=s3.net_shaft_w / (p.inertia * w) / RPM,
    )


def rpm_for_disc(disc_mm: float, rim_speed: float) -> float:
    return rim_speed / (math.pi * disc_mm / 1000.0) * 60.0


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--disc-mm", type=float, default=None, help="disc outer diameter to size for")
    args = ap.parse_args()

    p = PlantParams()
    s = summary(p)
    print(f"Steam            {BOILER_PA / 1e5:.1f} bar abs, {STEAM_K - 273.15:.0f} C, exhaust {p.p_exhaust / 1e5:.2f} bar abs")
    print(f"Spouting velocity {s['spouting_velocity']:.0f} m/s, jet {s['jet_velocity']:.0f} m/s")
    print(f"Disc             {2000 * p.disc_radius:.0f} mm, rim speed {s['rim_speed']:.0f} m/s at {s['rpm']:,.0f} rpm "
          f"(velocity ratio u/c0 = {s['velocity_ratio']:.2f})")
    print(f"Net efficiency   {100 * s['net_efficiency']:.1f} % at target; model peak {100 * s['peak_efficiency']:.1f} % "
          f"at {s['peak_efficiency_rpm']:,.0f} rpm")
    print(f"Disc stress      {s['stress_target_mpa']:.0f} MPa at target, {s['stress_trip_mpa']:.0f} MPa at trip, "
          f"{s['stress_peak_eff_mpa']:.0f} MPa at the efficiency peak; yield near {s['yield_rpm']:,.0f} rpm")
    print(f"Free-run speed   " + ", ".join(f"{n}x: {r:,.0f} rpm" for n, r in zip((1, 2, 3), s["free_run_rpm"])))
    print(f"Rotor            {s['kinetic_j'] / 1e3:.0f} kJ at speed, {s['inertia_seconds']:.0f} s of rated power; "
          f"{s['accel_rpm_s']:.0f} rpm/s on full load rejection")
    print()
    print("Stage  inlet bar  steam g/s  shaft W  net W  electrical W")
    for st in s["stages"]:
        print(f"  {st.nozzles}x   {st.inlet_pa / 1e5:8.2f}  {1000 * st.steam_kgs:9.1f}  {st.shaft_w:7.0f}  "
              f"{st.net_shaft_w:5.0f}  {st.electrical_w:12.0f}")
    print()
    print("Same rim speed on other discs:")
    for d in ([args.disc_mm] if args.disc_mm else [150, 200, 250, 300, 350]):
        print(f"  {d:5.0f} mm  ->  {rpm_for_disc(d, s['rim_speed']):8,.0f} rpm")


if __name__ == "__main__":
    main()
