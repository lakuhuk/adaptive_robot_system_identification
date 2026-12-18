"""Torque demand split by commanded motion phase."""

import numpy as np

from adaptive_control import metrics
from arm import DT, LIMIT
from benchmark import OUT
from calibration import CASES, save
from motion_planner import transport


def phases(speed):
    change = np.diff(abs(speed))
    steady = abs(change) <= 1e-9
    stopped = abs(speed[:-1]) <= 1e-9
    return {
        "accelerate": change > 1e-9,
        "cruise": steady & ~stopped,
        "brake": change < -1e-9,
        "hold": steady & stopped,
    }


METHODS = ("fixed", "adaptive", "aware", "acceleration", "smooth", "oracle")


def measure(trace):
    row = metrics(trace)
    n = round(row["duration_s"] / DT)
    torque = abs(trace["torque"][:n])
    speed = trace["ref_speed"][: n + 1]
    if len(speed) == n:
        speed = np.append(speed, speed[-1])
    accel = np.diff(speed) / DT
    row.update(
        rms_nm=np.sqrt(np.mean(torque**2)),
        effort=np.sum(torque**2) * DT,
        peak_jerk=max(abs(np.diff(accel, prepend=0) / DT)),
        min_headroom_nm=LIMIT - max(torque),
    )
    masks = phases(speed)
    # Overlapping diagnostic, independent of the four mutually exclusive phases.
    if "states" in trace:
        states = np.array(trace["states"])
        transitions = np.flatnonzero(states[1:] != states[:-1]) + 1
        masks["transition"] = np.isin(np.arange(n) // 50, transitions)
    for phase, mask in masks.items():
        row[phase + "_steps"] = int(mask.sum())
        row[phase + "_saturated"] = int((torque[mask] >= LIMIT).sum())
        row[phase + "_effort"] = np.sum(torque[mask] ** 2) * DT
    return row


def benchmark():
    OUT.mkdir(exist_ok=True)
    rows = []
    for name in METHODS:
        for seed in range(3000, 3050):
            for case in CASES:
                trace = transport(name, case, seed)
                rows.append(
                    {"method": name, "seed": seed, "case": case, **measure(trace)}
                )
        print(name, flush=True)
    save("motion_trials", rows)


def report():
    import csv

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from control_visual import frame

    with (OUT / "motion_trials.csv").open() as f:
        rows = list(csv.DictReader(f))
    summary = []
    breakdown = []
    for name in METHODS:
        group = [r for r in rows if r["method"] == name]
        summary.append(
            {
                "method": name,
                **{
                    k: np.mean([float(r[k]) for r in group])
                    for k in list(rows[0])[3:]
                    if k != "accelerate_steps"
                    and not k.startswith(
                        ("accelerate_", "brake_", "hold_", "cruise_", "transition_")
                    )
                },
            }
        )
        for phase in ("accelerate", "cruise", "brake", "hold", "transition"):
            if not group[0][phase + "_steps"]:
                continue
            count = sum(int(r[phase + "_steps"]) for r in group)
            saturated = sum(int(r[phase + "_saturated"]) for r in group)
            effort = sum(float(r[phase + "_effort"]) for r in group)
            breakdown.append(
                {
                    "method": name,
                    "phase": phase,
                    "samples": count,
                    "saturated": saturated,
                    "saturation_pct": 100 * saturated / count,
                    "rms_nm": np.sqrt(effort / (count * DT)),
                }
            )
    save("motion_summary", summary)
    save("torque_breakdown", breakdown)
    names = ["Fixed", "Adaptive", "Aware", "Accel.", "Smooth", "Oracle"]
    fig, axes = plt.subplots(2, 2, figsize=(10, 6), layout="constrained")
    for ax, key, title in zip(
        axes.flat,
        ["peak_deg", "duration_s", "peak_jerk", "saturation_pct"],
        [
            "Mean peak error (degrees)",
            "Duration (s)",
            "Peak reference jerk (rad/s³)",
            "Time at torque limit (%)",
        ],
    ):
        vals = [r[key] for r in summary]
        bars = ax.barh(
            names,
            vals,
            color=["#818896", "#b64f28", "#345482", "#4385ac", "#00756b", "#73688e"],
        )
        ax.set_xlim(0, max(vals) * 1.3)
        ax.bar_label(bars, fmt="%.3g", padding=4)
        ax.set_title(title)
        ax.invert_yaxis()
    fig.savefig(OUT / "motion_comparison.png", dpi=150)
    plt.close(fig)
    fig, axes = plt.subplots(1, 2, figsize=(10, 4), layout="constrained")
    for ax, key, title in zip(
        axes, ["saturated", "rms_nm"], ["Samples at torque limit", "RMS torque (N m)"]
    ):
        for i, name in enumerate(METHODS[1:5]):
            vals = [
                r[key]
                for r in breakdown
                if r["method"] == name and r["phase"] != "transition"
            ]
            ax.bar(np.arange(4) + (i - 1.5) * 0.2, vals, width=0.19, label=names[i + 1])
        ax.set_xticks(range(4), ["Accelerate", "Cruise", "Brake", "Hold"])
        ax.set_title(title)
    axes[0].legend()
    fig.savefig(OUT / "torque_breakdown.png", dpi=150)
    plt.close(fig)
    traces = [transport(name, "repeated", 3000) for name in ("aware", "smooth")]
    frames = [
        frame(traces, i, ("Speed only", "Jerk limited")) for i in range(0, 6000, 40)
    ]
    frames[0].save(
        OUT / "motion_comparison.gif",
        save_all=True,
        append_images=frames[1:],
        duration=80,
        loop=0,
    )


if __name__ == "__main__":
    benchmark()
    report()
