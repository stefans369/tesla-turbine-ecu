"""Runs every validation case, draws the figures and writes docs/validation.md.

    make report        (or: python -m sim.report)
"""
from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from . import ecu_binding as eb
from .validation import BAND, CASES, TARGET, TRIP, benchmark, efficiency_map

ROOT = Path(__file__).resolve().parent.parent
IMG = ROOT / "docs" / "img"

# Colours: three categorical hues in a fixed order, neutral inks for everything else.
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
INK, MUTED, GRID, BAND_FILL, CRITICAL = "#191919", "#666666", "#e6e6e6", "#eeeeee", "#c0392b"

plt.rcParams.update({
    "font.size": 9, "axes.edgecolor": MUTED, "axes.labelcolor": INK, "text.color": INK,
    "xtick.color": MUTED, "ytick.color": MUTED, "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6, "axes.axisbelow": True,
    "lines.linewidth": 1.6, "legend.frameon": False, "figure.dpi": 150, "savefig.bbox": "tight",
    "axes.titlesize": 10, "axes.titleweight": "bold", "axes.titlelocation": "left",
})


def _band(ax, label=True):
    ax.axhspan(TARGET - BAND, TARGET + BAND, color=BAND_FILL, zorder=0)
    if label:
        ax.text(0.008, TARGET - BAND, "band", transform=ax.get_yaxis_transform(), ha="left", va="bottom",
                color=MUTED, fontsize=8)


def _trip_line(ax):
    ax.axhline(TRIP, color=CRITICAL, linewidth=1.0, linestyle=(0, (4, 3)))
    ax.text(0.008, TRIP, "overspeed trip", transform=ax.get_yaxis_transform(), ha="left", va="bottom",
            color=CRITICAL, fontsize=8)


def plot_scenario(res, path: Path, title: str, show_trip=False, show_supply=False, speed_ylim=None):
    t = res["t"]
    fig, axes = plt.subplots(3, 1, figsize=(7.2, 6.2), sharex=True,
                             gridspec_kw={"height_ratios": [1.3, 1.0, 1.0], "hspace": 0.30})
    ax = axes[0]
    _band(ax)
    ax.plot(t, res["rpm_set"], color=MUTED, linewidth=1.0, linestyle=(0, (4, 3)), label="setpoint")
    ax.plot(t, res["rpm"], color=BLUE, label="shaft speed")
    if show_trip:
        _trip_line(ax)
    if speed_ylim:
        ax.set_ylim(*speed_ylim)
    ax.set_ylabel("speed, rpm")
    ax.set_title(title)
    ax.legend(loc="lower right", bbox_to_anchor=(1.0, 0.98), ncols=3, borderaxespad=0.0, handlelength=1.6, columnspacing=1.2)

    ax = axes[1]
    ax.plot(t, res["plenum_set_pa"] / 1e5, color=MUTED, linewidth=1.0, linestyle=(0, (4, 3)), label="plenum setpoint")
    ax.plot(t, res["plenum_pa"] / 1e5, color=ORANGE, label="plenum pressure")
    if show_supply:
        ax.plot(t, res["supply_pa"] / 1e5, color=INK, linewidth=1.1, label="supply pressure")
    ax.set_ylabel("pressure, bar abs")
    ax.set_ylim(bottom=0.8)
    ax.legend(loc="lower right", bbox_to_anchor=(1.0, 0.98), ncols=3, borderaxespad=0.0, handlelength=1.6, columnspacing=1.2)

    ax = axes[2]
    ax.plot(t, res["demand_w"], color=MUTED, linewidth=1.0, linestyle=(0, (4, 3)), label="load demanded (at 48 V)")
    ax.plot(t, res["load_w"], color=AQUA, label="load delivered")
    if res["dump_w"].max() > 1.0:
        ax.plot(t, res["dump_w"], color=ORANGE, label="dump resistor")
    ax.set_ylabel("power, W")
    ax.set_xlabel("time, s")
    ax.set_ylim(bottom=-20)
    ax.legend(loc="lower right", bbox_to_anchor=(1.0, 0.98), ncols=3, borderaxespad=0.0, handlelength=1.6, columnspacing=1.2)

    fig.align_ylabels(axes)
    fig.savefig(path)
    plt.close(fig)


def plot_efficiency(path: Path):
    rpm, curves = efficiency_map(pressures=(3.0e5, 5.7e5, 7.0e5))
    fig, ax = plt.subplots(figsize=(7.2, 3.6))
    ax.axvspan(TARGET - BAND, TARGET + BAND, color=BAND_FILL, zorder=0)
    ax.text(TARGET, 0.5, "operating band", ha="center", va="bottom", color=MUTED, fontsize=8)
    for (pp, eta), colour in zip(curves.items(), (BLUE, ORANGE, AQUA)):
        ax.plot(rpm / 1000.0 * 1000.0, eta * 100.0, color=colour, label=f"{pp / 1e5:.1f} bar abs plenum")
        k = int(np.argmax(eta))
        ax.plot([rpm[k]], [eta[k] * 100.0], marker="o", markersize=5, color=colour,
                markeredgecolor="white", markeredgewidth=1.5)
    ax.set_xlabel("shaft speed, rpm")
    ax.set_ylabel("net efficiency, % of jet power")
    ax.set_ylim(0, 30)
    ax.set_xlim(4000, 36000)
    ax.set_title("Turbine efficiency against speed (dots mark each curve's peak)")
    ax.legend(loc="lower left")
    fig.savefig(path)
    plt.close(fig)


def plot_benchmark(results, path: Path):
    closed, opened = results["duty_closed_loop"], results["duty_open_loop"]
    t = closed["t"]
    fig, axes = plt.subplots(3, 1, figsize=(7.2, 6.4), sharex=True,
                             gridspec_kw={"height_ratios": [1.4, 1.0, 0.8], "hspace": 0.30})
    ax = axes[0]
    _band(ax)
    _trip_line(ax)
    ax.plot(t, opened["rpm"], color=ORANGE, label="fixed valve, no controller")
    ax.plot(t, closed["rpm"], color=BLUE, label="with the ECU")
    ax.set_ylabel("speed, rpm")
    ax.set_title("The same 90 s of load switching, with and without the ECU")
    ax.legend(loc="lower right", bbox_to_anchor=(1.0, 0.98), ncols=3, borderaxespad=0.0, handlelength=1.6, columnspacing=1.2)

    ax = axes[1]
    ax.plot(t, opened["bus_v"], color=ORANGE, label="fixed valve, no controller")
    ax.plot(t, closed["bus_v"], color=BLUE, label="with the ECU")
    ax.set_ylabel("bus voltage, V")
    ax.legend(loc="lower right", bbox_to_anchor=(1.0, 0.98), ncols=3, borderaxespad=0.0, handlelength=1.6, columnspacing=1.2)

    ax = axes[2]
    ax.plot(t, closed["demand_w"], color=INK, linewidth=1.2, drawstyle="steps-post")
    ax.set_ylabel("load demanded, W")
    ax.set_xlabel("time, s")
    ax.set_ylim(-20, 440)
    fig.align_ylabels(axes)
    fig.savefig(path)
    plt.close(fig)


def plot_robustness(rows, path: Path):
    fig, ax = plt.subplots(figsize=(7.2, 3.4))
    for r in rows:
        ax.plot(r["t"], r["rpm_full"], color=BLUE, linewidth=0.7, alpha=0.35)
    ax.set_xlabel("time, s")
    ax.set_ylabel("speed, rpm")
    ax.set_ylim(TARGET - 600, TARGET + 600)
    ax.set_title(f"85 % load removed at 2 s and reapplied at 7 s: {len(rows)} random plants, one tuning")
    fig.savefig(path)
    plt.close(fig)


FIGURES = {
    # scenario name -> (title, plot options)
    "cold_start": ("Start from standstill into full load", {}),
    "load_steps": ("Load steps of 50 % of rating", dict(speed_ylim=(TARGET - 1700, TARGET + 1700))),
    "full_load_swing": ("Full load removed at 2 s, reapplied at 7 s", dict(speed_ylim=(TARGET - 1700, TARGET + 1700))),
    "overload": ("Demand at 150 % of rating from 3 s to 18 s", dict(speed_ylim=(TARGET - 1700, TARGET + 1700))),
    "supply_sag": ("Supply falls to 4.5 bar abs at full load",
                   dict(show_supply=True, speed_ylim=(TARGET - 1700, TARGET + 1700))),
    "stuck_valve": ("Valve seizes open at 1 s, load removed at 2 s", dict(show_trip=True)),
    "overspeed_trip": ("Same event, overspeed trip acting alone", dict(show_trip=True)),
    "tach_half_rate": ("Tachometer reads half speed from 2 s", dict(show_trip=True)),
}


def main():
    IMG.mkdir(parents=True, exist_ok=True)
    lines = ["# Validation report", "",
             "Generated by `make report`. Do not edit by hand: every number below is measured in a "
             "closed-loop run of the compiled controller (`firmware/`) against the plant model "
             "(`sim/plant.py`). The same checks run in `make test` and in CI.", "",
             "This is software-in-the-loop evidence. It shows the control logic does what the "
             "requirements say against a model of the turbine; it is not a test of hardware.", ""]
    summary = ["| Requirement | Result |", "|---|---|"]
    body = []
    all_ok = True
    robustness_rows = None

    for case in CASES:
        print(f"{case.req} {case.title} ...", flush=True)
        measures, results = case.fn()
        ok = all(m.ok for m in measures)
        all_ok &= ok
        summary.append(f"| {case.req} {case.title} | {'pass' if ok else '**FAIL**'} |")
        body += [f"## {case.req} {case.title}", "", case.requirement, "",
                 "| Measured | Value | Limit | |", "|---|---|---|---|"]
        body += [f"| {m.name} | {m.text()} | {m.limit} | {'pass' if m.ok else '**FAIL**'} |" for m in measures]
        body.append("")
        for name, res in results.items():
            if name == "_robustness":
                robustness_rows = res
            elif name in FIGURES:
                title, opts = FIGURES[name]
                plot_scenario(res, IMG / f"{name}.png", title, **opts)
                body += [f"![{title}](img/{name}.png)", ""]
                if res.scenario.description:
                    body += [f"*{res.scenario.description}.*", ""]
        if robustness_rows is not None and case.req == "REQ-13":
            plot_robustness(robustness_rows, IMG / "robustness.png")
            body += ["![Full-load swing across 50 random plants](img/robustness.png)", ""]
        if case.req == "REQ-15":
            plot_efficiency(IMG / "efficiency_map.png")
            body += ["![Efficiency against speed](img/efficiency_map.png)", ""]

    print("benchmark ...", flush=True)
    stats, results = benchmark()
    plot_benchmark(results, IMG / "benchmark.png")
    c, o = stats["closed"], stats["open"]
    body += ["## Benchmark: what the controller is for", "",
             "Not a requirement, but the reason the project exists. The four load branches are switched "
             "at random for 90 s. In one run the ECU is in control. In the other the valve is fixed at "
             "the opening that gives 20,000 rpm at full load and nothing else is done.", "",
             "![Benchmark](img/benchmark.png)", "",
             "| | With the ECU | Fixed valve |", "|---|---|---|",
             f"| Speed range, rpm | {c['rpm_min']:,.0f} to {c['rpm_max']:,.0f} | {o['rpm_min']:,.0f} to {o['rpm_max']:,.0f} |",
             f"| Time inside the band | {c['in_band']:.1f} % | {o['in_band']:.1f} % |",
             f"| Time above the overspeed threshold | {c['above_trip']:.1f} % | {o['above_trip']:.1f} % |",
             f"| Bus voltage range, V | {c['v_min']:.1f} to {c['v_max']:.1f} | {o['v_min']:.1f} to {o['v_max']:.1f} |",
             f"| Air used, kg | {c['air_kg']:.2f} | {o['air_kg']:.2f} |",
             f"| Energy delivered to the loads, Wh | {c['energy_wh']:.2f} | {o['energy_wh']:.2f} |",
             f"| Energy per kg of air, Wh/kg | {c['wh_per_kg']:.2f} | {o['wh_per_kg']:.2f} |", "",
             "The fixed-valve run delivers more energy only because its bus voltage runs high into "
             "resistive loads, which is itself a fault from the loads' point of view.", ""]

    lines += summary + [""] + body
    (ROOT / "docs" / "validation.md").write_text("\n".join(lines))
    print("all requirements pass" if all_ok else "SOME REQUIREMENTS FAIL")
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
