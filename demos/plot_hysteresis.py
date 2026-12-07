#!/usr/bin/env python3
# Plots the hysteresis CSVs written by static_demo4.py into data_demo/plots/:
# force-penetration loops, force over time (dwell relaxation) and a per-cycle summary.
# Usage: python3 demos/plot_hysteresis.py [file.csv ...]   (default: newest CSV in data_demo/)
import argparse
import csv
import sys
from collections import OrderedDict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

DATA_DIR = Path(__file__).resolve().parents[1] / "data_demo"
CYCLE_PHASES = ("load", "dwell", "unload")

# ordinal blue ramp (light -> dark = slow -> fast) plus a line style per speed,
# so speeds stay distinguishable without relying on colour alone
SPEED_COLORS = ["#84b9f3", "#338ced", "#1b64be", "#0e3d7e"]
SPEED_STYLES = ["-", "--", "-.", ":"]
TEXT = "#191919"
TEXT_2 = "#666666"
GRID = "#e6e6e6"

plt.rcParams.update({
    "font.size": 9,
    "axes.edgecolor": GRID,
    "axes.labelcolor": TEXT_2,
    "axes.titlecolor": TEXT,
    "axes.titlesize": 10,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "axes.grid": True,
    "grid.color": GRID,
    "grid.linewidth": 0.8,
    "xtick.color": TEXT_2,
    "ytick.color": TEXT_2,
    "legend.frameon": False,
    "lines.linewidth": 1.6,
    "figure.dpi": 130,
})


# TF and joint_states update slower than the 200 Hz FT stream the CSV is written at,
# so held values are replaced by linear interpolation between their real updates
def dehold(t: np.ndarray, x: np.ndarray) -> np.ndarray:
    idx = np.flatnonzero(np.r_[True, np.diff(x) != 0])
    if len(idx) < 2:
        return x
    return np.interp(t, t[idx], x[idx])


def load_cycles(path: Path):
    """Group CSV rows into cycles keyed by (penetration_mm, speed_mm_s), in test order."""
    cycles = OrderedDict()
    sponge = None
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            sponge = sponge or r["sponge"]
            if r["phase"] not in CYCLE_PHASES or r["penetration_mm"] == "" or r["comp_total_mm"] == "":
                continue
            key = (float(r["target_penetration_mm"]), float(r["speed_mm_s"]))
            c = cycles.setdefault(key, {"t": [], "x": [], "c": [], "f": [], "phase": []})
            c["t"].append(float(r["t_s"]))
            c["x"].append(float(r["penetration_mm"]))
            c["c"].append(float(r["comp_total_mm"]))
            # sensor z is the tool axis; compression reads negative, so flip it
            c["f"].append(-float(r["fz_n"]))
            c["phase"].append(r["phase"])
    for c in cycles.values():
        for k in ("t", "x", "c", "f"):
            c[k] = np.asarray(c[k])
        c["phase"] = np.asarray(c["phase"])
        c["c"] = dehold(c["t"], c["c"])
        c["t"] -= c["t"][0]
    return sponge, cycles


def summarize(cycles):
    rows = []
    for (p, v), c in cycles.items():
        dwell = c["phase"] == "dwell"
        f_end = float(np.mean(c["f"][dwell][-40:])) if dwell.any() else float("nan")
        x_end = float(np.mean(c["x"][dwell][-40:])) if dwell.any() else float("nan")
        f_peak = float(np.max(c["f"]))
        # closed-loop integral of F d(compression) over load + dwell + unload = dissipated energy (N*mm = mJ)
        energy = float(np.sum(0.5 * (c["f"][1:] + c["f"][:-1]) * np.diff(c["c"])))
        rows.append({
            "target_penetration_mm": p, "speed_mm_s": v,
            "penetration_end_mm": x_end, "force_peak_n": f_peak, "force_dwell_end_n": f_end,
            "relaxation_n": f_peak - f_end, "dissipated_mj": energy,
        })
    return rows


def speed_style(speeds):
    ordered = sorted(speeds)
    return {v: (SPEED_COLORS[i % len(SPEED_COLORS)], SPEED_STYLES[i % len(SPEED_STYLES)])
            for i, v in enumerate(ordered)}


def sorted_legend(ax):
    pairs = sorted(zip(*ax.get_legend_handles_labels()), key=lambda hl: float(hl[1].split()[0]))
    return [h for h, _ in pairs], [lab for _, lab in pairs]


def plot_loops(cycles, styles, title, out):
    pens = sorted({p for p, _ in cycles})
    fig, axes = plt.subplots(1, len(pens), figsize=(3.2 * len(pens), 3.4), sharey=True)
    axes = np.atleast_1d(axes)
    for ax, p in zip(axes, pens):
        for (pp, v), c in cycles.items():
            if pp != p:
                continue
            col, ls = styles[v]
            ax.plot(c["c"], c["f"], color=col, linestyle=ls, label=f"{v:g} mm/s")
        ax.set_title(f"{p:g} mm")
        ax.set_xlabel("Sponge compression (mm)")
        ax.set_xlim(-0.1, p * 1.08 + 0.1)
    axes[0].set_ylabel("Axial force (N)")
    handles, labels = sorted_legend(axes[0])
    fig.legend(handles, labels, loc="upper right", ncol=len(labels), title="Speed", title_fontsize=9)
    fig.suptitle(f"{title} - force vs compression", x=0.01, ha="left", color=TEXT, fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.9))
    fig.savefig(out)
    plt.close(fig)


def plot_time(cycles, styles, title, out):
    pens = sorted({p for p, _ in cycles})
    fig, axes = plt.subplots(1, len(pens), figsize=(3.2 * len(pens), 3.4), sharey=True)
    axes = np.atleast_1d(axes)
    for ax, p in zip(axes, pens):
        for (pp, v), c in cycles.items():
            if pp != p:
                continue
            col, ls = styles[v]
            ax.plot(c["t"], c["f"], color=col, linestyle=ls, label=f"{v:g} mm/s")
        ax.set_title(f"{p:g} mm")
        ax.set_xlabel("Time from cycle start (s)")
    axes[0].set_ylabel("Axial force (N)")
    handles, labels = sorted_legend(axes[0])
    fig.legend(handles, labels, loc="upper right", ncol=len(labels), title="Speed", title_fontsize=9)
    fig.suptitle(f"{title} - force over load, dwell and unload", x=0.01, ha="left", color=TEXT, fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.9))
    fig.savefig(out)
    plt.close(fig)


def plot_summary(rows, styles, title, out):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(9.6, 3.6))
    for v, (col, ls) in styles.items():
        sel = [r for r in rows if r["speed_mm_s"] == v]
        x = [r["penetration_end_mm"] for r in sel]
        ax1.plot(x, [r["force_dwell_end_n"] for r in sel], color=col, linestyle=ls,
                 marker="o", markersize=5, label=f"{v:g} mm/s")
        ax2.plot(x, [r["dissipated_mj"] for r in sel], color=col, linestyle=ls,
                 marker="o", markersize=5, label=f"{v:g} mm/s")
    # secant stiffness through the origin over all cycles (least squares)
    x = np.array([r["penetration_end_mm"] for r in rows])
    f = np.array([r["force_dwell_end_n"] for r in rows])
    ok = np.isfinite(x) & np.isfinite(f)
    if ok.any():
        k = float(np.sum(x[ok] * f[ok]) / np.sum(x[ok] ** 2))
        ax1.annotate(f"k = {k * 1000:.0f} N/m (fit through 0)", xy=(0.03, 0.92),
                     xycoords="axes fraction", color=TEXT_2)
    ax1.set_title("Force at end of dwell")
    ax1.set_xlabel("Penetration (mm)")
    ax1.set_ylabel("Axial force (N)")
    ax1.set_xlim(left=0)
    ax1.set_ylim(bottom=0)
    ax2.set_title("Dissipated energy per cycle (loop area)")
    ax2.set_xlabel("Penetration (mm)")
    ax2.set_ylabel("Energy (mJ)")
    ax2.set_xlim(left=0)
    ax2.legend(title="Speed", title_fontsize=9)
    fig.suptitle(f"{title} - cycle summary", x=0.01, ha="left", color=TEXT, fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.92))
    fig.savefig(out)
    plt.close(fig)


def process(path: Path, out_dir: Path) -> bool:
    sponge, cycles = load_cycles(path)
    if not cycles:
        print(f"{path.name}: no load/dwell/unload rows, skipped.", file=sys.stderr)
        return False
    out_dir.mkdir(parents=True, exist_ok=True)
    styles = speed_style({v for _, v in cycles})
    rows = summarize(cycles)
    title = f"Sponge {sponge} ({path.stem})"

    plot_loops(cycles, styles, title, out_dir / f"{path.stem}_loops.png")
    plot_time(cycles, styles, title, out_dir / f"{path.stem}_time.png")
    plot_summary(rows, styles, title, out_dir / f"{path.stem}_summary.png")
    with open(out_dir / f"{path.stem}_summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows({k: (f"{v:.4f}" if isinstance(v, float) else v) for k, v in r.items()} for r in rows)

    print(f"\n{title}")
    print(f"{'p_mm':>5} {'v_mm/s':>7} {'pen_mm':>7} {'F_peak':>7} {'F_end':>7} {'relax':>6} {'E_mJ':>6}")
    for r in rows:
        print(f"{r['target_penetration_mm']:5.1f} {r['speed_mm_s']:7.1f} {r['penetration_end_mm']:7.3f} "
              f"{r['force_peak_n']:7.3f} {r['force_dwell_end_n']:7.3f} {r['relaxation_n']:6.3f} "
              f"{r['dissipated_mj']:6.3f}")
    print(f"Plots written to {out_dir}")
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", nargs="*", type=Path, help="CSV files (default: newest in data_demo/)")
    parser.add_argument("--out", type=Path, default=DATA_DIR / "plots", help="output folder")
    args = parser.parse_args()

    files = args.csv
    if not files:
        found = sorted(DATA_DIR.glob("*.csv"), key=lambda p: p.stat().st_mtime)
        if not found:
            sys.exit(f"No CSV files in {DATA_DIR}")
        files = [found[-1]]
    ok = [process(p, args.out) for p in files]
    sys.exit(0 if any(ok) else 1)


if __name__ == "__main__":
    main()
