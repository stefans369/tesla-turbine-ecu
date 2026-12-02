"""Runs every validation case, draws the figures, writes docs/validation.md
and refreshes the generated tables in README.md.

    make report        (or: python -m sim.report)
"""
from __future__ import annotations

import math
import re
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, FancyArrowPatch, RegularPolygon

from . import ecu_binding as eb
from . import sizing
from .plant import PlantParams
from .validation import BAND, CASES, DITHER, TARGET, TRIP, benchmark, policy_sweep

ROOT = Path(__file__).resolve().parent.parent
IMG = ROOT / "docs" / "img"

# Colours follow the thing, not the chart: HOLD is always blue, ECONOMY
# always aqua, the naive governor always orange. Everything else is neutral.
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
INK, MUTED, GRID, BAND_FILL, CRITICAL = "#191919", "#666666", "#e6e6e6", "#eeeeee", "#c0392b"
POLICY_COLOUR = {0: BLUE, 1: AQUA}

plt.rcParams.update({
    "font.size": 9, "axes.edgecolor": MUTED, "axes.labelcolor": INK, "text.color": INK,
    "xtick.color": MUTED, "ytick.color": MUTED, "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6, "axes.axisbelow": True,
    "lines.linewidth": 1.6, "legend.frameon": False, "figure.dpi": 150, "savefig.bbox": "tight",
    "axes.titlesize": 10, "axes.titleweight": "bold", "axes.titlelocation": "left",
})
LEGEND = dict(loc="lower right", bbox_to_anchor=(1.0, 0.98), ncols=4, borderaxespad=0.0,
              handlelength=1.6, columnspacing=1.2)
DASH = (0, (4, 3))


def _band(ax, turn_rounds=False):
    ax.axhspan(TARGET - BAND, TARGET + BAND, color=BAND_FILL, zorder=0)
    ax.text(0.008, TARGET - BAND, "band", transform=ax.get_yaxis_transform(), ha="left", va="bottom",
            color=MUTED, fontsize=8)
    if turn_rounds:
        for y in (TARGET - DITHER, TARGET + DITHER):
            ax.axhline(y, color=MUTED, linewidth=0.7, linestyle=(0, (1, 3)))


def _trip_line(ax):
    ax.axhline(TRIP, color=CRITICAL, linewidth=1.0, linestyle=DASH)
    ax.text(0.008, TRIP, "overspeed trip", transform=ax.get_yaxis_transform(), ha="left", va="bottom",
            color=CRITICAL, fontsize=8)


def _nozzle_panel(ax, t, open_units, colour, label="nozzles open"):
    ax.fill_between(t, open_units, step="post", color=colour, alpha=0.25, linewidth=0)
    ax.plot(t, open_units, color=colour, linewidth=1.2, drawstyle="steps-post")
    ax.set_ylim(-0.15, 4.3)
    ax.set_yticks([0, 1, 2, 3, 4])
    ax.set_ylabel(label)


def plot_scenario(res, path: Path, title: str, show_trip=False, show_pressure=False, show_temp=False,
                  speed_ylim=None):
    t = res["t"]
    policy = int(res.cfg.economy_enable)
    colour = POLICY_COLOUR[policy]
    extra = int(show_pressure) + int(show_temp)
    ratios = [1.3, 0.8, 1.0] + [0.8] * extra
    fig, axes = plt.subplots(3 + extra, 1, figsize=(7.2, 5.6 + 1.5 * extra), sharex=True,
                             gridspec_kw={"height_ratios": ratios, "hspace": 0.32})
    ax = axes[0]
    _band(ax, turn_rounds=bool(policy))
    ax.plot(t, res["rpm"], color=colour)
    if show_trip:
        _trip_line(ax)
    if speed_ylim:
        ax.set_ylim(*speed_ylim)
    ax.set_ylabel("shaft speed, rpm")
    ax.set_title(title)

    _nozzle_panel(axes[1], t, res["open_units"], colour)

    ax = axes[2]
    ax.plot(t, res["demand_w"], color=MUTED, linewidth=1.0, linestyle=DASH, label="load demanded")
    ax.plot(t, res["load_w"], color=INK, linewidth=1.3, label="load delivered")
    if res["ballast_w"].max() > 1.0:
        ax.plot(t, res["ballast_w"], color=ORANGE, linewidth=1.3, label="ballast")
    ax.set_ylabel("power, W")
    ax.set_ylim(bottom=-100)
    ax.legend(**LEGEND)

    k = 3
    if show_pressure:
        axes[k].plot(t, res["inlet_pa"] / 1e5, color=INK, linewidth=1.3)
        axes[k].set_ylabel("steam inlet, bar abs")
        k += 1
    if show_temp:
        axes[k].plot(t, res["steam_k"] - 273.15, color=INK, linewidth=1.3)
        axes[k].set_ylabel("steam, deg C")
    axes[-1].set_xlabel("time, s")
    fig.align_ylabels(axes)
    fig.savefig(path)
    plt.close(fig)


def plot_patterns(path: Path):
    """The four nozzle positions and the three stages, looking along the shaft."""
    positions = {"BOTTOM": 270.0, "TOP": 90.0, "LEFT": 150.0, "RIGHT": 30.0}
    stages = [("1x", {"BOTTOM"}), ("2x", {"BOTTOM", "TOP"}), ("3x", {"BOTTOM", "LEFT", "RIGHT"})]
    fig, axes = plt.subplots(1, 3, figsize=(7.2, 2.9))
    for ax, (label, open_set) in zip(axes, stages):
        ax.set_aspect("equal")
        ax.axis("off")
        ax.add_patch(RegularPolygon((0, 0), 6, radius=1.32, orientation=math.pi / 6, facecolor="none",
                                    edgecolor=MUTED, linewidth=1.2))
        ax.add_patch(Circle((0, 0), 0.92, facecolor=BAND_FILL, edgecolor=MUTED, linewidth=1.0))
        ax.add_patch(Circle((0, 0), 0.10, facecolor="white", edgecolor=MUTED, linewidth=1.0))
        for name, deg in positions.items():
            a = math.radians(deg)
            x, y = 0.92 * math.cos(a), 0.92 * math.sin(a)
            is_open = name in open_set
            ax.add_patch(Circle((x, y), 0.11, facecolor=BLUE if is_open else "white",
                                edgecolor=BLUE if is_open else MUTED, linewidth=1.4, zorder=3))
            if is_open:
                # the jet enters tangentially
                tx, ty = -math.sin(a), math.cos(a)
                ax.add_patch(FancyArrowPatch((x + 0.55 * tx * -1, y + 0.55 * ty * -1), (x - 0.02 * tx, y - 0.02 * ty),
                                             arrowstyle="-|>", mutation_scale=9, color=BLUE, linewidth=1.4, zorder=2))
            lx, ly = 1.62 * math.cos(a), 1.62 * math.sin(a)
            ax.text(lx, ly, name.lower(), ha="center", va="center", fontsize=7.5,
                    color=INK if is_open else MUTED)
        ax.set_xlim(-2.0, 2.0)
        ax.set_ylim(-1.85, 1.85)
        ax.set_title(f"{label}: {', '.join(sorted(n.lower() for n in open_set))}", loc="center", fontsize=9)
    fig.savefig(path)
    plt.close(fig)


def plot_sizing(path: Path):
    p = PlantParams()
    s = sizing.summary(p)
    rpms = np.linspace(8000.0, 42000.0, 341)
    eff = np.array(sizing.net_efficiency_curve(p, rpms)) * 100.0
    stress = np.array([sizing.disc_stress_mpa(r * sizing.RPM * p.disc_radius) for r in rpms])
    fig, axes = plt.subplots(2, 1, figsize=(7.2, 5.2), sharex=True, gridspec_kw={"hspace": 0.22})
    for ax in axes:
        ax.axvspan(TARGET - BAND, TARGET + BAND, color=BAND_FILL, zorder=0)
        ax.axvline(TRIP, color=CRITICAL, linewidth=1.0, linestyle=DASH)
    ax = axes[0]
    ax.plot(rpms, eff, color=BLUE)
    k = int(np.argmax(eff))
    ax.plot([rpms[k]], [eff[k]], marker="o", markersize=6, color=BLUE, markeredgecolor="white", markeredgewidth=1.5)
    ax.annotate(f"model peak, {rpms[k]:,.0f} rpm", (rpms[k], eff[k]), xytext=(8, -14), textcoords="offset points",
                fontsize=8, color=INK)
    ax.plot([TARGET], [s["net_efficiency"] * 100.0], marker="o", markersize=6, color=INK,
            markeredgecolor="white", markeredgewidth=1.5)
    ax.annotate(f"target, {TARGET:,.0f} rpm", (TARGET, s["net_efficiency"] * 100.0), xytext=(-8, 8),
                textcoords="offset points", ha="right", fontsize=8, color=INK)
    ax.text(TRIP, 3.0, " overspeed trip", color=CRITICAL, fontsize=8, va="bottom")
    ax.set_ylabel("net efficiency, % of isentropic")
    ax.set_ylim(0, 28)
    ax.set_title("Why 23,000 rpm: efficiency still rising, disc stress rising faster")
    ax = axes[1]
    ax.plot(rpms, stress, color=BLUE)
    ax.axhline(sizing.DISC_YIELD_MPA, color=MUTED, linewidth=1.0, linestyle=DASH)
    ax.text(8200, sizing.DISC_YIELD_MPA, "disc yield (17-4 PH, nominal)", va="bottom", fontsize=8, color=MUTED)
    ax.text(TARGET, 60, "operating band", ha="center", fontsize=8, color=MUTED)
    ax.set_ylabel("peak disc stress, MPa")
    ax.set_xlabel("shaft speed, rpm (200 mm discs)")
    ax.set_ylim(0, 1250)
    fig.align_ylabels(axes)
    fig.savefig(path)
    plt.close(fig)


def plot_policy_sweep(rows, path: Path):
    load = np.array([r["load_w"] for r in rows])
    fig, axes = plt.subplots(2, 1, figsize=(7.2, 5.4), sharex=True, gridspec_kw={"hspace": 0.36, "height_ratios": [1.3, 1]})
    ax = axes[0]
    ax.plot(load, [1000 * r["hold_steam"] for r in rows], color=BLUE, drawstyle="steps-pre", label="HOLD")
    ax.plot(load, [1000 * r["eco_steam"] for r in rows], color=AQUA, marker="o", markersize=3.5, label="ECONOMY")
    ax.set_ylabel("steam used, g/s")
    ax.set_ylim(bottom=0)
    ax.set_title("Steam against load")
    ax.legend(**LEGEND)
    ax = axes[1]
    ax.bar(load, [r["eco_ops_h"] for r in rows], width=120.0, color=AQUA)
    ax.axhline(240.0, color=MUTED, linewidth=1.0, linestyle=DASH)
    ax.text(30.0, 240.0, "default budget", va="bottom", fontsize=8, color=MUTED)
    ax.set_ylabel("valve operations per hour")
    ax.set_title("ECONOMY: valve operations it would use with no budget", fontsize=8.5, fontweight="normal")
    ax.set_xlabel("electrical load, W")
    fig.align_ylabels(axes)
    fig.savefig(path)
    plt.close(fig)


def plot_benchmark(runs, stats, path: Path):
    t = runs["hold"]["t"]
    fig, axes = plt.subplots(5, 1, figsize=(7.2, 8.4), sharex=True,
                             gridspec_kw={"height_ratios": [1.5, 0.7, 0.7, 0.7, 0.8], "hspace": 0.42})
    ax = axes[0]
    _band(ax)
    ax.plot(t, runs["naive"]["rpm"], color=ORANGE, linewidth=1.0, label="speed-chasing")
    ax.plot(t, runs["economy"]["rpm"], color=AQUA, label="ECONOMY")
    ax.plot(t, runs["hold"]["rpm"], color=BLUE, label="HOLD")
    ax.set_ylabel("shaft speed, rpm")
    ax.set_title("Ten minutes of load switching")
    ax.legend(**LEGEND)
    for ax, key, colour, name in ((axes[1], "naive", ORANGE, "speed-chasing"), (axes[2], "hold", BLUE, "HOLD"),
                                  (axes[3], "economy", AQUA, "ECONOMY")):
        _nozzle_panel(ax, t, runs[key]["open_units"], colour, label="nozzles")
        ax.set_title(f"{name}: {stats[key]['valve_ops']} valve operations, {stats[key]['steam_kg']:.1f} kg of steam",
                     fontsize=8.5, fontweight="normal")
    ax = axes[4]
    ax.plot(t, runs["hold"]["demand_w"], color=INK, linewidth=1.2, drawstyle="steps-post")
    ax.set_ylabel("load, W")
    ax.set_ylim(-150, 3300)
    ax.set_xlabel("time, s")
    fig.align_ylabels(axes)
    fig.savefig(path)
    plt.close(fig)


def plot_hunting(results, path: Path):
    """The same flickering load under the naive governor and under HOLD."""
    naive, hold = results["flicker_naive"], results["flicker_hold"]
    t = hold["t"]
    fig, axes = plt.subplots(4, 1, figsize=(7.2, 6.4), sharex=True,
                             gridspec_kw={"height_ratios": [1.2, 0.8, 0.8, 0.7], "hspace": 0.42})
    ax = axes[0]
    ax.plot(t, naive["rpm"], color=ORANGE, linewidth=1.0, label="speed-chasing")
    ax.plot(t, hold["rpm"], color=BLUE, label="HOLD")
    ax.set_ylabel("shaft speed, rpm")
    ax.set_title("Load crossing a stage boundary every 4 s")
    ax.legend(**LEGEND)
    _nozzle_panel(axes[1], t, naive["open_units"], ORANGE, label="nozzles")
    axes[1].set_title(f"speed-chasing governor: {int(naive['valve_ops'][-1])} valve operations",
                      fontsize=8.5, fontweight="normal")
    _nozzle_panel(axes[2], t, hold["open_units"], BLUE, label="nozzles")
    axes[2].set_title(f"ECU, HOLD: {hold.valve_openings()} valve operations, lockouts of 30, 60, 120 s and longer",
                      fontsize=8.5, fontweight="normal")
    ax = axes[3]
    ax.plot(t, hold["demand_w"], color=INK, linewidth=1.0, drawstyle="steps-post")
    ax.set_ylabel("load, W")
    ax.set_xlabel("time, s")
    fig.align_ylabels(axes)
    fig.savefig(path)
    plt.close(fig)


def plot_robustness(rows, path: Path):
    fig, axes = plt.subplots(2, 1, figsize=(7.2, 5.0), sharex=True, gridspec_kw={"hspace": 0.3})
    for ax, key, colour, name in ((axes[0], "rpm_hold", BLUE, "HOLD"), (axes[1], "rpm_eco", AQUA, "ECONOMY")):
        _band(ax, turn_rounds=(name == "ECONOMY"))
        for r in rows:
            ax.plot(r["t"], r[key], color=colour, linewidth=0.7, alpha=0.35)
        ax.set_ylabel("shaft speed, rpm")
        ax.set_ylim(TARGET - 1250, TARGET + 1250)
        ax.text(0.995, 0.95, name, transform=ax.transAxes, ha="right", va="top", fontsize=9, color=INK)
    axes[0].set_title(f"The load-step sequence on {len(rows)} random plants, one set of constants")
    axes[1].set_xlabel("time, s")
    fig.align_ylabels(axes)
    fig.savefig(path)
    plt.close(fig)


FIGURES = {
    # scenario name -> (title, plot options)
    "cold_start": ("Start from standstill into full load", {}),
    "hold_50": ("HOLD at a steady 1.5 kW: two nozzles, ballast takes the rest", {}),
    "economy_50": ("ECONOMY at a steady 1.5 kW: the second nozzle pulses", {}),
    "load_steps_hold": ("Load steps across every stage boundary, HOLD", {}),
    "load_steps_economy": ("The same load steps, ECONOMY", {}),
    "full_load_swing_hold": ("Full load removed at 5 s and reapplied at 15 s, HOLD", {}),
    "budget_exhausted": ("ECONOMY with the valve budget cut to 30 operations per hour", {}),
    "valve_left_fails_closed": ("LEFT valve stops opening; full load asked for at 5 s", {}),
    "valve_stuck_open": ("RIGHT valve will not close when load falls at 5 s", dict(show_trip=True)),
    "steam_sag_part_load": ("Boiler pressure falls to 6.5 bar at 1.6 kW", dict(show_pressure=True)),
    "steam_sag_full_load": ("Boiler pressure falls to 7 bar at full load", dict(show_pressure=True)),
    "steam_cools": ("Steam cools from 200 to 178 deg C while running", dict(show_temp=True)),
    "overspeed_trip": ("Overspeed trip acting alone", dict(show_trip=True)),
    "speed_signal_half": ("Frequency signal reads half speed from 2 s", dict(show_trip=True)),
}


def _replace_block(text: str, name: str, body: str) -> str:
    pattern = re.compile(rf"(<!-- {name}:begin -->\n).*?(<!-- {name}:end -->)", re.S)
    if not pattern.search(text):
        raise RuntimeError(f"README.md has no '{name}' block")
    return pattern.sub(lambda m: m.group(1) + body + "\n" + m.group(2), text)


def main():
    IMG.mkdir(parents=True, exist_ok=True)
    plot_patterns(IMG / "patterns.png")
    plot_sizing(IMG / "sizing.png")

    lines = ["# Validation report", "",
             "Generated by `make report`. Do not edit by hand: every number below is measured in a "
             "closed-loop run of the compiled controller (`firmware/`) against the plant model "
             "(`sim/plant.py`). The same checks run in `make test` and in CI.", "",
             "This is software-in-the-loop evidence. It shows the control logic does what the "
             "requirements say against a model of the turbine; it is not a test of hardware.", ""]
    summary = ["| Requirement | Result |", "|---|---|"]
    readme_rows = ["| | Requirement | Measured |", "|---|---|---|"]
    body = []
    all_ok = True

    for case in CASES:
        print(f"{case.req} {case.title} ...", flush=True)
        measures, results = case.fn()
        ok = all(m.ok for m in measures)
        all_ok &= ok
        summary.append(f"| {case.req} {case.title} | {'pass' if ok else '**FAIL**'} |")
        headline = case.headline(measures) if case.headline else "pass"
        readme_rows.append(f"| {case.req} | {case.title} | {headline if ok else '**FAIL**'} |")
        body += [f"## {case.req} {case.title}", "", case.requirement, "",
                 "| Measured | Value | Limit | |", "|---|---|---|---|"]
        body += [f"| {m.name} | {m.text()} | {m.limit} | {'pass' if m.ok else '**FAIL**'} |" for m in measures]
        body.append("")
        for name, res in results.items():
            if name in FIGURES:
                title, opts = FIGURES[name]
                plot_scenario(res, IMG / f"{name}.png", title, **opts)
                body += [f"![{title}](img/{name}.png)", ""]
                if res.scenario.description:
                    body += [f"*{res.scenario.description}.*", ""]
        if case.req == "REQ-06":
            body += ["![The three stages](img/patterns.png)", ""]
        if case.req == "REQ-07":
            plot_hunting(results, IMG / "hunting.png")
            body += ["![Hunting](img/hunting.png)", ""]
        if case.req == "REQ-18":
            plot_robustness(results["_robustness"], IMG / "robustness.png")
            body += ["![Robustness](img/robustness.png)", ""]
        if case.req == "REQ-20":
            body += ["![Speed target](img/sizing.png)", ""]

    print("policy sweep ...", flush=True)
    sweep = policy_sweep()
    plot_policy_sweep(sweep, IMG / "policy_sweep.png")
    body += ["## Characterisation: HOLD against ECONOMY", "",
             "Not a requirement. Each policy is run at 17 steady loads from zero to rating. ECONOMY is run "
             "here with the valve budget lifted, to show what the rotor alone would ask for; with the "
             "default budget of 240 operations an hour the two loads above it are throttled and the ballast "
             "takes the remainder.", "",
             "![Policy sweep](img/policy_sweep.png)", "",
             "| Load, W | HOLD steam, g/s | ECONOMY steam, g/s | Saved | ECONOMY valve operations per hour | HOLD ballast, W |",
             "|---|---|---|---|---|---|"]
    body += [f"| {r['load_w']:.0f} | {1000 * r['hold_steam']:.1f} | {1000 * r['eco_steam']:.1f} | "
             f"{100 * (1 - r['eco_steam'] / r['hold_steam']):.0f} % | {r['eco_ops_h']:.0f} | {r['hold_ballast_w']:.0f} |"
             for r in sweep]
    body.append("")

    print("benchmark ...", flush=True)
    stats, runs = benchmark()
    plot_benchmark(runs, stats, IMG / "benchmark.png")
    n, h, e = stats["naive"], stats["hold"], stats["economy"]
    bench_table = [
        "| | Speed-chasing governor | ECU, HOLD | ECU, ECONOMY |", "|---|---|---|---|",
        f"| Valve operations in 10 minutes | {n['valve_ops']} | {h['valve_ops']} | {e['valve_ops']} |",
        f"| Speed range, rpm | {n['rpm_min']:,.0f} to {n['rpm_max']:,.0f} | {h['rpm_min']:,.0f} to {h['rpm_max']:,.0f} "
        f"| {e['rpm_min']:,.0f} to {e['rpm_max']:,.0f} |",
        f"| Time inside the band | {n['in_band']:.0f} % | {h['in_band']:.0f} % | {e['in_band']:.0f} % |",
        f"| Steam used, kg | {n['steam_kg']:.2f} | {h['steam_kg']:.2f} | {e['steam_kg']:.2f} |",
        f"| Energy delivered to the loads, kWh | {n['energy_kwh']:.3f} | {h['energy_kwh']:.3f} | {e['energy_kwh']:.3f} |",
        f"| Steam per kWh delivered, kg | {n['kg_per_kwh']:.0f} | {h['kg_per_kwh']:.0f} | {e['kg_per_kwh']:.0f} |",
        f"| Energy burnt in the ballast, kWh | {n['ballast_kwh']:.3f} | {h['ballast_kwh']:.3f} | {e['ballast_kwh']:.3f} |",
    ]
    body += ["## Benchmark: three ways of choosing nozzles", "",
             "Not a requirement. The four load branches are switched at random for ten minutes. The same "
             "sequence is run under a naive governor that adds or removes a nozzle whenever speed is 100 rpm "
             "off target, and under the ECU with each of its two policies.", "",
             "![Benchmark](img/benchmark.png)", ""] + bench_table + [""]

    lines += summary + [""] + body
    (ROOT / "docs" / "validation.md").write_text("\n".join(lines))

    readme = (ROOT / "README.md").read_text()
    readme = _replace_block(readme, "results", "\n".join(readme_rows))
    readme = _replace_block(readme, "benchmark", "\n".join(bench_table))
    (ROOT / "README.md").write_text(readme)

    print("all requirements pass" if all_ok else "SOME REQUIREMENTS FAIL")
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
