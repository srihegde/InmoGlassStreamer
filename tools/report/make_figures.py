"""Figures for the evaluation report (docs/report/figures/fig-*.pdf).

Usage (from the repository root; needs matplotlib, e.g. `pip install matplotlib` in any venv):
    python tools/report/make_figures.py [--captures ~/captures] [--out docs/report/figures] [--png]

Part A figures and the tracking, scale and send figures are computed from the run and send folders (the same code as
part_a_kpis.py). The dataset-scored Part B figures (depth check, reconstruction, EuRoC, camera-only replays, keyframe
pipeline) plot the values recorded in the results notes; each block below names its note.
"""
import argparse
import csv
import json
import math
import statistics as st
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Patch  # noqa: E402
from matplotlib.ticker import FuncFormatter, NullFormatter  # noqa: E402

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(REPO / "tools" / "replay"))
import part_a_kpis as K  # noqa: E402
from streamwire import read_messages, Frame  # noqa: E402

# ---- Style: the dataviz reference palette (light mode), print sizes for acmart sigconf ------------------------
S1, S2, S3, S4, S5 = "#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4"
INK, INK2, MUTED, GRID, AXIS = "#0b0b0b", "#52514e", "#898781", "#e1e0d9", "#c3c2b7"
NEUTRAL = "#c3c2b7"
COL, TXT = 3.33, 7.0  # column and text width, inches

plt.rcParams.update({
    "font.family": "sans-serif", "font.sans-serif": ["Arial", "DejaVu Sans"], "font.size": 7,
    "axes.titlesize": 7, "axes.titleweight": "bold", "axes.titlelocation": "left", "axes.titlecolor": INK,
    "axes.labelsize": 6.5, "axes.labelcolor": INK2, "axes.edgecolor": AXIS, "axes.linewidth": 0.6,
    "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.color": GRID,
    "grid.linewidth": 0.5, "grid.linestyle": "-", "axes.axisbelow": True,
    "xtick.color": AXIS, "ytick.color": AXIS, "xtick.labelcolor": INK2, "ytick.labelcolor": INK2,
    "xtick.labelsize": 6, "ytick.labelsize": 6, "xtick.major.size": 2, "ytick.major.size": 0,
    "legend.fontsize": 6, "legend.frameon": False, "text.color": INK, "lines.linewidth": 1.4,
    "pdf.fonttype": 42, "savefig.bbox": "tight", "savefig.pad_inches": 0.02,
})


PNG = False  # --png: also write a PNG preview of each figure


def save(fig, out: Path, name: str):
    fig.savefig(out / f"{name}.pdf")
    if PNG:
        fig.savefig(out / f"{name}.png", dpi=200)
    plt.close(fig)
    print("wrote", out / f"{name}.pdf")


def hgrid(ax):
    """Horizontal-bar panels: vertical gridlines only, no left spine."""
    ax.grid(axis="y", visible=False)
    ax.spines["left"].set_visible(False)


def dot(ax, x, y, c, s=16, **kw):
    ax.scatter(x, y, s=s, color=c, edgecolors="white", linewidths=0.8, zorder=3, **kw)


def pct(v, p):
    return K.pct(v, p)


# ---- Run folders -------------------------------------------------------------------------------------------------
def run_dirs(cap: Path):
    p3 = REPO / ".superpowers/sdd/2026-11-15-ar-model-display/session-logs/pulled"
    po = cap / "phone-only-2026-11-21"
    an = cap / "analysis-2026-11"
    worn = {  # label -> (folder, group)
        "ba6c": (cap / "20261102-001432-ba6c", "vio"), "7223": (cap / "20261102-073822-7223", "vio"),
        "2e27": (cap / "20261102-081718-2e27", "vio"), "7d9a": (cap / "20261102-114142-7d9a", "vio"),
        "ba4a": (cap / "20261114-203618-ba4a", "cam"), "b23c": (p3 / "runs/20261116-072527-b23c", "cam"),
        "8ff0": (p3 / "runs/20261116-074822-8ff0", "cam"), "3379": (p3 / "runs/20261116-075750-3379", "cam"),
        "af4f": (po / "runs/20261115-105810-af4f", "desk"), "c352": (po / "runs/20261116-082559-c352", "desk"),
        "47db": (po / "runs/20261116-083310-47db", "desk"),
    }
    link = {
        "c2c3": an / "task10-record-only-runs-2026-10-31/20261031-101529-c2c3",
        "3dee": an / "task10-record-only-runs-2026-10-31/20261031-101729-3dee",
        "2cb5": an / "task10-record-only-runs-2026-10-31/20261031-101914-2cb5",
        "2434": an / "fr4-record-only-runs-2026-10-31/20261031-102906-2434",
        "87bb": an / "fr4-record-only-runs-2026-10-31/20261031-103107-87bb",
        "f923": an / "fr4-record-only-runs-2026-10-31/20261031-103253-f923",
    }
    replays = {"Live": cap / "20261114-203618-ba4a",
               "Replay 1": cap / "20261114-203618-ba4a/mac-replays/replay1/20261114-204445-5ba9",
               "Replay 2": cap / "20261114-203618-ba4a/mac-replays/replay2/20261114-204842-c893"}
    views = sorted((p3 / "views").iterdir()) + sorted((po / "views").iterdir())
    return worn, link, replays, views


GROUP = {"cam": ("Worn, camera-only (current)", S1), "vio": ("Worn, VIO (2026-11-02)", S2),
         "desk": ("Desk, not worn (phone-only)", S3)}
ORDER = ["vio", "cam", "desk"]


def samples(d: Path) -> dict:
    """Per-frame latency split for one run folder."""
    j = json.loads((d / "run.json").read_text())
    with open(d / "stream.bin", "rb") as f:
        msgs = list(read_messages(f))
    frames = [m for m in msgs if isinstance(m, Frame)]
    fr = K.frame_rows(d)
    fin = (j.get("clock") or {}).get("finalOffsetNs")
    return {"lat": K.latency_samples(msgs, frames, fr, fin)}


def row_layout(worn):
    """y positions top-to-bottom, with a gap between groups."""
    ys, labels, y = {}, [], 0.0
    for g in ORDER:
        for name, (_, grp) in worn.items():
            if grp == g:
                ys[name] = y
                labels.append(name)
                y -= 1
        y -= 0.6
    return ys, labels


def group_legend(fig, y=1.02):
    h = [Line2D([], [], marker="o", ls="", color=GROUP[g][1], markeredgecolor="white", markersize=5,
                label=GROUP[g][0]) for g in ORDER]
    fig.legend(handles=h, loc="lower center", ncol=3, bbox_to_anchor=(0.5, y), handletextpad=0.2, columnspacing=1.2)


def yrows(ax, ys, show):
    """Row labels; on shared-y panels only the first one sets them (the others share its formatter)."""
    if show:
        ax.set_yticks(list(ys.values()))
        ax.set_yticklabels(list(ys.keys()))
        ax.set_ylim(min(ys.values()) - 0.7, max(ys.values()) + 0.7)


def plain_log(axis):
    """Log axis with plain tick numbers (0.1, 1, 10) and no minor labels."""
    axis.set_major_formatter(FuncFormatter(lambda v, _: f"{v:g}"))
    axis.set_minor_formatter(NullFormatter())


# ---- Part A ------------------------------------------------------------------------------------------------------
def fig_link_capacity(link, out):
    k = {n: K.analyse(d) for n, d in link.items()}
    series = [("Before coalescing, 640×480", S2, ["c2c3", "3dee"], "o"),
              ("Before, 320×240", S2, ["2cb5"], "D"),
              ("After coalescing, 640×480", S1, ["2434", "87bb", "f923"], "o")]
    target = {n: float(k[n]["stream"].split("/")[2].rstrip("Mbps")) for n in k}
    fig, axs = plt.subplots(1, 4, figsize=(TXT, 1.55))
    panels = [("Frames delivered (fps)", lambda r: r["fps_mean"], None),
              ("Uplink (kbit/s): median, p5–p95", lambda r: r["uplink_kbps"]["median"],
               lambda r: (r["uplink_kbps"]["p5"], r["uplink_kbps"]["p95"])),
              ("Delay (ms): median to p95", lambda r: r["latency_ms"]["total"]["median"],
               lambda r: (r["latency_ms"]["total"]["median"], r["latency_ms"]["total"]["p95"])),
              ("Glasses send-queue drops", lambda r: r["glasses"]["queueDrops"], None)]
    for ax, (title, f, rng) in zip(axs, panels):
        for i, (lab, c, names, m) in enumerate(series):
            off = {0: -0.04, 1: 0.06, 2: 0.0}[i] if rng else 0
            xs = [target[n] + off for n in names]
            vals = [f(k[n]) for n in names]
            if rng:
                for x, n in zip(xs, names):
                    lo, hi = rng(k[n])
                    ax.plot([x, x], [lo, hi], color=c, lw=1, solid_capstyle="round", zorder=2)
            if len(names) > 1:
                ax.plot(xs, vals, color=c, lw=1.4, zorder=2)
            ax.scatter(xs, vals, s=18, marker=m, color=c if m == "o" else "white", edgecolors=c if m == "D" else "white",
                       linewidths=0.9 if m == "D" else 0.8, zorder=3, label=lab)
        ax.set_title(title, fontsize=6.5)
        ax.set_xticks([0.5, 1.0, 1.5])
        ax.set_xticklabels(["0.5", "1", "1.5"])
        ax.set_xlim(0.3, 1.7)
        ax.set_xlabel("Target bitrate (Mbps)")
        ax.grid(axis="x", visible=False)
    axs[0].axhline(30, color=MUTED, lw=0.7, zorder=1)
    axs[0].text(0.32, 30.6, "30 fps captured", fontsize=5.5, color=INK2)
    axs[0].set_ylim(0, 34)
    axs[1].axhline(1502, color=MUTED, lw=0.7, zorder=1)
    axs[1].text(0.32, 1540, "link ceiling ≈188 kB/s", fontsize=5.5, color=INK2)
    axs[1].set_ylim(0, 1950)
    axs[2].set_ylim(0, 420)
    axs[3].set_ylim(0, 1200)
    h, lab = axs[0].get_legend_handles_labels()
    fig.legend(h, lab, loc="lower center", ncol=3, bbox_to_anchor=(0.5, 1.0), handletextpad=0.2, columnspacing=1.2)
    fig.tight_layout(w_pad=1.2)
    save(fig, out, "fig-link-capacity")


def fig_part_a_runs(worn, kp, sm, out):
    ys, _ = row_layout(worn)
    fig, axs = plt.subplots(1, 4, figsize=(TXT, 2.15), sharey=True)
    for name, y in ys.items():
        g = worn[name][1]
        c = GROUP[g][1]
        r = kp[name]
        dot(axs[0], r["delivered_pct"], y, c)
        u = r["uplink_kbps"]
        axs[1].plot([u["p5"], u["p95"]], [y, y], color=c, lw=1, solid_capstyle="round")
        dot(axs[1], u["median"], y, c)
        lat = sm[name]["lat"]["total"]
        p5, p25, p50, p75, p95 = (pct(lat, q) for q in (.05, .25, .5, .75, .95))
        axs[2].plot([p5, p95], [y, y], color=c, lw=1, solid_capstyle="round")
        axs[2].plot([p25, p75], [y, y], color=c, lw=4.5, solid_capstyle="butt")
        dot(axs[2], p50, y, "white", s=10)
        axs[2].scatter(p50, y, s=10, color="white", edgecolors=c, linewidths=0.8, zorder=4)
        axs[3].barh(y, r["inter_arrival_ms"]["gaps_over_200_per_min"], height=0.55, color=c, edgecolor="white",
                    linewidth=0.6)
    axs[0].set_title("Frames delivered (%)")
    axs[0].set_xlim(55, 102)
    axs[1].set_title("Uplink (kbit/s)")
    axs[1].axvline(1502, color=MUTED, lw=0.7)
    axs[1].text(1490, max(ys.values()) + 0.45, "ceiling", fontsize=5.5, color=INK2, ha="right")
    axs[1].set_xlim(0, 1700)
    axs[2].set_title("Sensor→phone delay (ms)")
    axs[2].set_xlim(0, 900)
    axs[3].set_title("Gaps >200 ms per minute")
    for i, ax in enumerate(axs):
        hgrid(ax)
        yrows(ax, ys, i == 0)
    axs[1].set_xlabel("median; line p5–p95")
    axs[2].set_xlabel("box p25–p75, ○ median, line p5–p95")
    group_legend(fig, 0.99)
    fig.tight_layout(w_pad=0.8)
    save(fig, out, "fig-part-a-runs")


def fig_latency_stages(worn, sm, out):
    ys, _ = row_layout(worn)
    stages = [("camera", "Camera", S1), ("encoder", "Encoder", S2), ("send_queue", "Send queue", S3),
              ("batch_write", "Batch write", S4), ("link", "Link", S5)]
    fig, ax = plt.subplots(figsize=(COL, 2.35))
    for name, y in ys.items():
        lat = sm[name]["lat"]
        left = 0
        for key, _, c in stages:
            w = st.median(lat[key])
            ax.barh(y, w, left=left, height=0.6, color=c, edgecolor="white", linewidth=0.8)
            left += w
        ax.scatter(st.median(lat["total"]), y, s=14, marker="|", color=INK, linewidths=1.2, zorder=4)
    hgrid(ax)
    yrows(ax, ys, True)
    ax.set_xlim(0, 520)
    ax.set_xlabel("Median per stage (ms)")
    for g in ORDER:  # group names at the right of each block
        names = [n for n in ys if worn[n][1] == g]
        ax.text(515, ys[names[0]], GROUP[g][0].split(" (")[0], fontsize=5.5, color=INK2, ha="right", va="center")
    h = [Patch(color=c, label=lab) for _, lab, c in stages]
    h.append(Line2D([], [], marker="|", ls="", color=INK, markersize=6, label="Median total"))
    ax.legend(handles=h, loc="lower center", bbox_to_anchor=(0.45, 1.0), ncol=3, handlelength=1, columnspacing=1)
    fig.tight_layout()
    save(fig, out, "fig-latency-stages")




def fig_load(worn, kp, out):
    ys, _ = row_layout(worn)
    fig, axs = plt.subplots(1, 3, figsize=(TXT, 1.95), sharey=True)
    for name, y in ys.items():
        c = GROUP[worn[name][1]][1]
        r = kp[name]
        axs[0].barh(y, r["glasses"]["cpuApp_mean_pct"], height=0.55, color=c, edgecolor="white", linewidth=0.6)
        p = r["phone"]
        axs[1].barh(y, p["cpu_cores_mean"], height=0.55, color=c, edgecolor="white", linewidth=0.6)
        axs[1].scatter(p["cpu_cores_max"], y, marker="|", s=18, color=INK, linewidths=1.1, zorder=3)
        s0, pk, _ = p["pss_MB_start_peak_end"]
        axs[2].plot([s0, pk], [y, y], color=c, lw=1, solid_capstyle="round")
        axs[2].scatter(s0, y, s=12, color="white", edgecolors=c, linewidths=0.9, zorder=3)
        dot(axs[2], pk, y, c)
    axs[0].set_title("Glasses app CPU (% of 4 cores)")
    axs[0].set_xlim(0, 20)
    axs[1].set_title("Phone app CPU (cores)")
    axs[1].set_xlabel("bar mean, | max")
    axs[1].set_xlim(0, 4)
    axs[2].set_title("Phone app memory, PSS (MB)")
    axs[2].set_xlabel("○ at start → ● peak")
    axs[2].set_xlim(0, 2100)
    for i, ax in enumerate(axs):
        hgrid(ax)
        yrows(ax, ys, i == 0)
    group_legend(fig, 0.99)
    fig.tight_layout(w_pad=1.0)
    save(fig, out, "fig-load")


# ---- Part B: dataset-scored results (values from the results notes) ------------------------------------------------
def fig_depth(out):
    # docs/superpowers/notes/2026-10-23-depth-spike.md (5 TUM frames against Kinect)
    rows = [("CPU, PAD, old scale formula", 0.319, 0.034, None),
            ("CPU, CROP", 0.100, 0.961, (5000, 6100)),
            ("CPU, PAD (default)", 0.090, 0.957, (5000, 11200)),
            ("GPU fp16, PAD", 0.105, 0.910, (290, 299)),
            ("GPU FP32, PAD (shipped)", 0.089, 0.957, (531, 531))]
    fig, axs = plt.subplots(1, 3, figsize=(TXT, 1.35), sharey=True)
    ys = list(range(len(rows)))[::-1]
    for (lab, ar, d1, t), y in zip(rows, ys):
        c = S1 if "shipped" in lab else (NEUTRAL if "old" in lab else "#86b6ef")
        axs[0].barh(y, ar, height=0.55, color=c)
        axs[1].barh(y, d1, height=0.55, color=c)
        if t:
            axs[2].plot(t, [y, y], color=c, lw=1.2, solid_capstyle="round")
            dot(axs[2], t[0], y, c)
            if t[1] != t[0]:
                dot(axs[2], t[1], y, c)
        else:
            axs[2].text(120, y, "not timed", fontsize=5.5, color=INK2, va="center")
    axs[0].set_title("AbsRel (lower is better)")
    axs[0].set_xlim(0, 0.34)
    axs[0].text(0.322, ys[0], "0.319", fontsize=5.5, color=INK2, va="center")
    axs[1].set_title("δ<1.25 (higher is better)")
    axs[1].set_xlim(0, 1)
    axs[2].set_title("Time per frame (ms, log)")
    axs[2].set_xscale("log")
    plain_log(axs[2].xaxis)
    axs[2].set_xlim(100, 20000)
    for i, ax in enumerate(axs):
        hgrid(ax)
        if i == 0:
            ax.set_yticks(ys)
            ax.set_yticklabels([r[0] for r in rows])
    fig.tight_layout(w_pad=1.0)
    save(fig, out, "fig-depth")


def fig_recon(out):
    # docs/superpowers/notes/2026-10-23-reconstruction-results.md; c707 from room-2026-11-16-0828.eval.json
    rows = [("(a) Baseline", 2.2, 18.1, 45.5, 0.116, 0.094),
            ("(b) Alignment off", 2.5, 18.9, 40.5, 0.115, 0.115),
            ("(c) Glasses-like video", 3.9, 20.6, 38.2, 0.176, 0.114),
            ("(d) Drift + dropouts", 4.3, 21.3, 36.7, 0.112, 0.098),
            ("(a) on the Pixel 8a", 2.6, 22.0, 44.5, 0.118, 0.093),
            ("c707, phone-only, 60.6 s", 1.9, 16.4, 39.5, None, None)]
    fig, axs = plt.subplots(1, 3, figsize=(TXT, 1.45), sharey=True)
    ys = list(range(len(rows)))[::-1]
    for (lab, med, p90, comp, raw, ali), y in zip(rows, ys):
        axs[0].plot([med, p90], [y, y], color=S1, lw=1, solid_capstyle="round")
        dot(axs[0], med, y, S1)
        axs[0].scatter(p90, y, marker="|", s=18, color=S1, linewidths=1.1, zorder=3)
        axs[1].barh(y, comp, height=0.55, color=S1)
        axs[1].text(comp + 1, y, f"{comp:.1f}", fontsize=5.5, color=INK2, va="center")
        if raw is None:
            axs[2].text(0.081, y, "no depth dump", fontsize=5.5, color=INK2, va="center")
        else:
            axs[2].plot([raw, ali], [y, y], color=NEUTRAL, lw=1)
            axs[2].scatter(raw, y, s=14, color="white", edgecolors=S2, linewidths=0.9, zorder=3)
            dot(axs[2], ali, y, S1, s=14)
    axs[0].axvline(5, color=MUTED, lw=0.7)
    axs[0].set_title("Accuracy (cm): ● median, | p90")
    axs[0].set_xlim(0, 24)
    axs[1].axvline(70, color=MUTED, lw=0.7)
    axs[1].text(69, ys[0] + 0.45, "target 70%", fontsize=5.5, color=INK2, ha="right")
    axs[1].set_title("Completeness within 5 cm (%)")
    axs[1].set_xlim(0, 100)
    axs[2].set_title("Keyframe depth AbsRel: ○ raw → ● aligned")
    axs[2].set_xlim(0.08, 0.19)
    axs[0].text(5.3, ys[0] + 0.45, "bar 5 cm", fontsize=5.5, color=INK2)
    for i, ax in enumerate(axs):
        hgrid(ax)
        if i == 0:
            ax.set_yticks(ys)
            ax.set_yticklabels([r[0] for r in rows])
        ax.set_ylim(-0.6, len(rows) - 0.2)
    fig.tight_layout(w_pad=1.0)
    save(fig, out, "fig-recon")


def fig_euroc(out):
    # docs/superpowers/notes/2026-10-30-orbslam3-spike.md, 2026-10-30-glasses-capture-results.md
    rows = [("Mac, VIO, final trajectory (15 runs)", (0.035, 0.056), (0.982, 0.994), S2),
            ("Mac, VIO, live, whole run", (0.08, 47), None, S2),
            ("Mac, VIO, live, after last jump", (0.037, 0.065), (0.977, 0.992), S2),
            ("Pixel, VIO, tracker alone (40 s)", (0.020, 0.030), (0.976, 0.989), S1),
            ("Pixel, VIO, whole app at 1×", (0.0393, 0.0393), (0.9891, 0.9891), S1),
            ("Pixel, camera + motion sensors", (0.0592, 0.0592), (0.988, 0.988), S1),
            ("Pixel, camera only + depth scale (3)", (0.518, 0.577), (0.844, 0.895), S1)]
    fig, axs = plt.subplots(1, 2, figsize=(TXT, 1.55), sharey=True, gridspec_kw={"width_ratios": [1.3, 1]})
    ys = list(range(len(rows)))[::-1]
    for (lab, ate, sc, c), y in zip(rows, ys):
        for ax, r in ((axs[0], ate), (axs[1], sc)):
            if r is None:
                ax.text(0.81, y, "not scored", fontsize=5.5, color=INK2, va="center")
                continue
            if r[0] != r[1]:
                ax.plot(r, [y, y], color=c, lw=1.2, solid_capstyle="round")
                dot(ax, r[0], y, c, s=12)
                dot(ax, r[1], y, c, s=12)
            else:
                dot(ax, r[0], y, c)
    axs[0].axvline(0.10, color=MUTED, lw=0.7)
    axs[0].text(0.105, ys[0] + 0.4, "gate 0.10 m", fontsize=5.5, color=INK2)
    axs[0].set_xscale("log")
    plain_log(axs[0].xaxis)
    axs[0].set_xlim(0.015, 80)
    axs[0].set_title("ATE (m, log); dots = single run or range ends")
    axs[1].axvspan(0.95, 1.05, color=GRID, lw=0)
    axs[1].text(1.0, ys[0] + 0.4, "gate", fontsize=5.5, color=INK2, ha="center")
    axs[1].set_xlim(0.8, 1.06)
    axs[1].set_title("Recovered scale (true = 1)")
    for i, ax in enumerate(axs):
        hgrid(ax)
        if i == 0:
            ax.set_yticks(ys)
            ax.set_yticklabels([r[0] for r in rows])
        ax.set_ylim(-0.6, len(rows) - 0.1)
    fig.legend(handles=[Line2D([], [], marker="o", ls="", color=S2, markeredgecolor="white", label="Mac M4 Pro"),
                        Line2D([], [], marker="o", ls="", color=S1, markeredgecolor="white", label="Pixel 8a")],
               loc="lower center", ncol=2, bbox_to_anchor=(0.6, 0.98))
    fig.tight_layout(w_pad=1.0)
    save(fig, out, "fig-euroc")




def fig_keyframe_pipeline(out):
    # docs/superpowers/notes/2026-10-23-reconstruction-results.md; c707 means from its model sidecar
    rows = [("Pixel, TUM (a), 1×", (587, 32, 37, 21)), ("Same, throttled (thermal 2)", (757, 0, 68, 47)),
            ("c707, phone-only", (585, 29, 32, 13))]
    stages = [("Depth", S1), ("Align", S2), ("Fuse", S3), ("Extract", S4)]
    fig, ax = plt.subplots(figsize=(COL, 1.05))
    ys = [2, 1, 0]
    for (lab, v), y in zip(rows, ys):
        left = 0
        for w, (_, c) in zip(v, stages):
            if w:
                ax.barh(y, w, left=left, height=0.55, color=c, edgecolor="white", linewidth=0.8)
            left += w
        ax.text(left + 8, y, f"{left} ms", fontsize=5.5, color=INK2, va="center")
    hgrid(ax)
    ax.set_yticks(ys)
    ax.set_yticklabels([r[0] for r in rows])
    ax.set_xlim(0, 1000)
    ax.set_xlabel("Time per keyframe (ms)")
    ax.legend(handles=[Patch(color=c, label=l) for l, c in stages], loc="lower center", bbox_to_anchor=(0.4, 1.0),
              ncol=4, handlelength=1)
    fig.tight_layout()
    save(fig, out, "fig-keyframe-pipeline")


# ---- Part B: from the run and send folders -------------------------------------------------------------------------
STATE = [("TRACKING", "Tracking", S1), ("LOST", "Lost", S2), ("INITIALISING", "Initialising", S4),
         ("NOT_INITIALISED", "Not initialised", NEUTRAL)]


def poses(d: Path):
    with open(d / "poses.csv") as f:
        return [r for r in csv.DictReader(f)]


def fig_tracking_states(worn, out):
    names = ["ba6c", "7223", "2e27", "7d9a", "ba4a", "b23c", "8ff0", "3379", "c352"]
    col = {k: c for k, _, c in STATE}
    fig, ax = plt.subplots(figsize=(TXT, 2.0))
    ys = {}
    y = 0.0
    prev = None
    for n in names:
        if prev and worn[n][1] != prev:
            y -= 0.5
        ys[n] = y
        y -= 1
        prev = worn[n][1]
    for n in names:
        rows = [r for r in poses(worn[n][0]) if r["state"] != "NEW_MAP"]
        t0 = int(rows[0]["ptsUs"])
        t = [(int(r["ptsUs"]) - t0) / 1e6 for r in rows]
        segs = {}
        i = 0
        while i < len(rows):
            j = i
            while j + 1 < len(rows) and rows[j + 1]["state"] == rows[i]["state"]:
                j += 1
            end = t[j + 1] if j + 1 < len(t) else t[j] + 0.07
            segs.setdefault(rows[i]["state"], []).append((t[i], end - t[i]))
            i = j + 1
        for s, bars in segs.items():
            ax.broken_barh(bars, (ys[n] - 0.3, 0.6), color=col[s], linewidth=0)
        trk = sum(1 for r in rows if r["state"] == "TRACKING") / len(rows)
        ax.text(t[-1] + 2, ys[n], f"{100 * trk:.0f}%", fontsize=5.5, color=INK2, va="center")
    hgrid(ax)
    ax.set_yticks(list(ys.values()))
    short = {"vio": "worn, VIO", "cam": "worn, camera", "desk": "desk"}
    ax.set_yticklabels([f"{n} ({short[worn[n][1]]})" for n in names])
    ax.set_xlim(0, 245)
    ax.set_xlabel("Time from the first tracked frame (s); % = share of tracked frames in TRACKING")
    ax.legend(handles=[Patch(color=c, label=l) for _, l, c in STATE], loc="lower center", bbox_to_anchor=(0.5, 1.0),
              ncol=4, handlelength=1)
    fig.tight_layout()
    save(fig, out, "fig-tracking-states")


def fig_scale(replays, out):
    fig, axs = plt.subplots(2, 1, figsize=(COL, 2.6), sharex=True)
    for (lab, d), c in zip(replays.items(), (S1, S2, S3)):
        rows = poses(d)
        t0 = int(rows[0]["ptsUs"])
        pts = [((int(r["ptsUs"]) - t0) / 1e6, float(r["scale"])) for r in rows if r["scale"] not in ("", None)]
        axs[0].plot([p[0] for p in pts], [p[1] for p in pts], color=c, lw=1.2, label=lab)
        with open(d / "model-updates.csv") as f:
            mu = list(csv.DictReader(f))
        axs[1].step([(int(r["ptsUs"]) - t0) / 1e6 for r in mu], [int(r["pointsTotal"]) / 1e3 for r in mu],
                    where="post", color=c, lw=1.2, label=lab)
        last = mu[-1]
        axs[1].text((int(last["ptsUs"]) - t0) / 1e6 + 3, int(last["pointsTotal"]) / 1e3,
                    f"{int(last['pointsTotal']) / 1e3:.0f}k", fontsize=5.5, color=INK2, va="center")
    axs[0].set_yscale("log")
    axs[0].set_yticks([1, 2, 4, 8])
    plain_log(axs[0].yaxis)
    axs[0].set_ylabel("Running scale (log)")
    axs[0].legend(loc="upper left", ncol=3, handlelength=1.2)
    axs[1].set_ylabel("Model points (k)")
    axs[1].set_xlabel("Time from the first frame (s)")
    axs[1].set_xlim(0, 235)
    fig.tight_layout(h_pad=0.6)
    save(fig, out, "fig-scale")


def fig_sends(views, out):
    rows = []
    for d in views:
        v = json.loads((d / "view.json").read_text())
        fps = []
        if (d / "render_fps.csv").exists():
            with open(d / "render_fps.csv") as f:
                fps = [float(r["renderFps"]) for r in csv.DictReader(f)]
        po = "phone-only" if "phone-only" in str(d) else ""
        rows.append((d.name[-4:], v, fps, po))
    fig, axs = plt.subplots(1, 2, figsize=(TXT, 1.9), sharey=True, gridspec_kw={"width_ratios": [1.4, 1]})
    ys, y = [], 0.0
    for i, r in enumerate(rows):
        if i and r[3] != rows[i - 1][3]:
            y -= 0.6
        ys.append(y)
        y -= 1
    labels = []
    for (name, v, fps, po), y in zip(rows, ys):
        labels.append(f"{name} · {v['pointsSent'] / 1e3:.0f}k pts")
        prep = v["prepareMs"] / 1e3
        axs[0].barh(y, prep, height=0.55, color=S2, edgecolor="white", linewidth=0.8)
        if v.get("transferMs"):
            axs[0].barh(y, v["transferMs"] / 1e3 - prep, left=prep, height=0.55, color=S1, edgecolor="white",
                        linewidth=0.8)
            end = v["transferMs"] / 1e3
        else:
            end = prep
        axs[0].text(end + 0.1, y, (v.get("outcome") or "") + ("" if v.get("transferMs") else ", before receipt"),
                    fontsize=5.5, color=INK2, va="center")
        if fps:
            p5, p25, p50, p75, p95 = (pct(fps, q) for q in (.05, .25, .5, .75, .95))
            axs[1].plot([min(fps), max(fps)], [y, y], color=NEUTRAL, lw=0.8)
            axs[1].plot([p25, p75], [y, y], color=S1, lw=4.5, solid_capstyle="butt")
            axs[1].scatter(p50, y, s=10, color="white", edgecolors=S1, linewidths=0.8, zorder=4)
        else:
            axs[1].text(54.2, y, "no render", fontsize=5.5, color=INK2, va="center")
    axs[0].set_title("Transfer time (s), from the tap to receipt on the glasses")
    axs[0].set_xlim(0, 9.5)
    axs[1].set_title("Glasses render rate (fps)")
    axs[1].set_xlabel("box p25–p75, ○ median, line min–max; display cap 60")
    axs[1].axvline(60, color=MUTED, lw=0.7)
    axs[1].set_xlim(54, 61)
    for i, ax in enumerate(axs):
        hgrid(ax)
        if i == 0:
            ax.set_yticks(ys)
            ax.set_yticklabels(labels)
    axs[0].text(9.4, (ys[-3] + ys[-2]) / 2, "phone-only reconnect checks (glasses not worn) ↓", fontsize=5.5,
                color=INK2, ha="right", va="center")
    fig.legend(handles=[Patch(color=S2, label="Prepare (thinning)"), Patch(color=S1, label="Link window")],
               loc="lower center", ncol=2, bbox_to_anchor=(0.35, 0.98), handlelength=1)
    fig.tight_layout(w_pad=1.0)
    save(fig, out, "fig-sends")


# ---- Part D: the camera-only depth scale (2026-11-22) -----------------------------------------------------------
# The rules are re-run on logged scale samples (scale-samples.csv), which don't depend on the rules: the "before" rule
# is the one up to 2026-11-22, "Part D" the one in tracking/DepthScale.kt.
EUROC_TRUE_SCALE = (2.09, 2.24)  # EuRoC V1_01's map scale over the run, m per map unit (camonly-report.md)
EUROC_SAMPLES = REPO / "phone-reconstruction/src/test/resources/scale-samples-euroc-v101-2026-11-22.csv"
RULES = {"before": dict(n=5, travel=0.0, reliable=False, cumulative=False, band=None),
         "partd": dict(n=10, travel=0.5, reliable=True, cumulative=True, band=1.5)}


def simulate(samples, rule, window=20):
    """samples: dicts with sample, points, spread, travel, map. Returns (index settled, settled scale, scale per sample)."""
    r = RULES[rule]
    cur, recent, agreeing, scale, settled_at = None, [], [], None, None
    out = []
    for i, x in enumerate(samples):
        if scale is None and x["map"] != cur:
            cur, recent = x["map"], []
        ok = x["sample"] is not None and (not r["reliable"] or (x["points"] >= 100 and x["spread"] <= 0.25))
        if scale is None:
            if ok and x["travel"] >= r["travel"]:
                recent = (recent + [x["sample"]])[-window:]
                m = st.median(recent)
                if len(recent) >= r["n"] and st.median([abs(v - m) for v in recent]) / m < 0.10:
                    scale, settled_at, agreeing = m, i, list(recent)
        elif ok and x["map"] == cur:
            if r["band"] is None:
                recent = (recent + [x["sample"]])[-window:]
                scale = st.median(recent)
            elif 1 / r["band"] <= x["sample"] / scale <= r["band"]:
                agreeing.append(x["sample"])
                scale = st.median(agreeing)
        out.append(scale)
    return settled_at, (out[settled_at] if settled_at is not None else None), out


def logged_samples(run: Path):
    """A run's scale samples, with the camera's distance from its map's origin (map units) from poses.csv."""
    dist = {}
    for r in poses(run):
        if r["tx"]:
            k = float(r["scale"]) if r["scale"] else 1.0
            dist[int(r["ptsUs"])] = math.dist([float(r[c]) / k for c in ("tx", "ty", "tz")], (0, 0, 0))
    with open(run / "scale-samples.csv") as f:
        rows = [r for r in csv.DictReader(f) if r["mapId"] and r["sample"]]
    return [dict(sample=float(r["sample"]), points=int(r["points"]), spread=float(r["spread"]),
                 travel=dist.get(int(r["ptsUs"]), 0.0), map=r["mapId"]) for r in rows]


def fig_partd_euroc(out):
    with open(EUROC_SAMPLES) as f:
        rows = [r for r in csv.DictReader(line for line in f if not line.startswith("#"))]
    samples = [dict(sample=float(r["sample"]), points=int(r["points"]), spread=float(r["spread"]), travel=float(r["travel"]), map="0")
               for r in rows]
    fig, ax = plt.subplots(figsize=(COL, 1.9))
    ax.axhspan(*EUROC_TRUE_SCALE, color=GRID, lw=0)
    ax.text(len(samples) - 2, EUROC_TRUE_SCALE[1] + 0.03, "true scale", fontsize=5.5, color=INK2, ha="right")
    xs = range(len(samples))
    ax.scatter(xs, [x["sample"] for x in samples], s=4, color=NEUTRAL, lw=0, zorder=2, label="keyframe sample")
    first = next(i for i, x in enumerate(samples) if x["travel"] >= 0.5)
    ax.axvline(first, color=MUTED, lw=0.7)
    ax.text(first + 3, 0.62, "0.5 map units\nfrom the origin", fontsize=5.5, color=INK2, va="bottom")
    for rule, c, lab in (("before", S2, "Before"), ("partd", S1, "Part D")):
        at, s0, scale = simulate(samples, rule)
        ax.plot([i for i in xs if scale[i] is not None], [v for v in scale if v is not None], color=c, lw=1.4, zorder=3, label=lab)
        dot(ax, at, s0, c, s=18)
    ax.set_xlim(0, len(samples))
    ax.set_ylim(0.6, 2.8)
    ax.set_xlabel("Keyframe")
    ax.set_ylabel("Scale (m per map unit)")
    ax.grid(axis="x", visible=False)
    ax.legend(loc="lower right", ncol=3, handlelength=1.2, columnspacing=1)
    fig.tight_layout()
    save(fig, out, "fig-partd-euroc")


def fig_partd_settle(cap: Path, out):
    g = cap / "analysis-2026-11/scale-guard-2026-11-22"
    runs = [("EuRoC", g / "20261122-140610-bece", 2.15), ("EuRoC", g / "band-1.5/20261122-142123-7265", 2.15),
            ("ba4a", g / "20261122-141011-6c52", None), ("ba4a", g / "band-1.5/20261122-142708-ae79", None),
            ("2e27", g / "20261122-141352-b4e1", None), ("7223", g / "20261122-141754-e39b", None)]
    fig, ax = plt.subplots(figsize=(COL, 1.75))
    ys = list(range(len(runs)))[::-1]
    for (name, run, truth), y in zip(runs, ys):
        samples = logged_samples(run)
        errs = {}
        for rule in RULES:
            at, s0, _ = simulate(samples, rule)
            if at is None:
                continue
            m = samples[at]["map"]
            if truth is None:  # no ground truth: the map's own later, far-enough samples
                later = [x["sample"] for x in samples if x["map"] == m and x["travel"] >= 0.5]
                truth_ = st.median(later)
            else:
                truth_ = truth
            errs[rule] = 100 * abs(s0 / truth_ - 1)
        if len(errs) == 2:
            ax.plot([errs["before"], errs["partd"]], [y, y], color=NEUTRAL, lw=1)
        if "before" in errs:
            ax.scatter(errs["before"], y, s=16, color="white", edgecolors=S2, linewidths=1, zorder=3)
        if "partd" in errs:
            dot(ax, errs["partd"], y, S1)
        else:
            ax.text(errs["before"] + 2, y, "Part D: never settled", fontsize=5.5, color=INK2, va="center")
    hgrid(ax)
    ax.set_yticks(ys)
    ax.set_yticklabels([f"{n} ({r.name[-4:]})" for n, r, _ in runs])
    ax.set_xlim(0, 75)
    ax.set_xlabel("Error of the settled scale (%)")
    ax.legend(handles=[Line2D([], [], marker="o", ls="", markerfacecolor="white", markeredgecolor=S2, label="Before"),
                       Line2D([], [], marker="o", ls="", color=S1, markeredgecolor="white", label="Part D")],
              loc="lower right", handlelength=1)
    fig.tight_layout()
    save(fig, out, "fig-partd-settle")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--captures", type=Path, default=Path.home() / "captures")
    ap.add_argument("--out", type=Path, default=REPO / "docs/report/figures")
    ap.add_argument("--png", action="store_true", help="also write PNG previews")
    a = ap.parse_args(argv)
    global PNG
    PNG = a.png
    a.out.mkdir(parents=True, exist_ok=True)
    worn, link, replays, views = run_dirs(a.captures)
    kp = {n: K.analyse(d) for n, (d, _) in worn.items()}
    sm = {n: samples(d) for n, (d, _) in worn.items()}
    fig_link_capacity(link, a.out)
    fig_part_a_runs(worn, kp, sm, a.out)
    fig_latency_stages(worn, sm, a.out)
    fig_load(worn, kp, a.out)
    fig_depth(a.out)
    fig_recon(a.out)
    fig_euroc(a.out)
    fig_keyframe_pipeline(a.out)
    fig_tracking_states(worn, a.out)
    fig_scale(replays, a.out)
    fig_sends(views, a.out)
    fig_partd_euroc(a.out)
    fig_partd_settle(a.captures, a.out)


if __name__ == "__main__":
    main()
