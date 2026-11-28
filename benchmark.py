"""Run 100 matched controller comparisons and summarize tracking and recovery."""

import csv
from statistics import NormalDist
from pathlib import Path

import numpy as np

from arm import DT, run

OUT = Path(__file__).with_name("results")
LEVELS = {"None": 0.0, "Low": 0.005, "Medium": 0.025, "High": 0.1}


def recovery(errors):
    """Start of first half-second continuously within 50 g, or None."""
    count = 0
    samples = round(0.5 / DT)
    for i, error in enumerate(errors):
        count = count + 1 if abs(error) <= 0.05 else 0
        if count == samples:
            return (i + 1 - samples) * DT
    return None


METHODS = {
    "Fixed": False,
    "Adaptive": True,
    "Filtered": "Filtered",
    "Bayesian": "Bayesian",
}
CHECKS = ("before", "transition", "after")


def trials():
    rng = np.random.default_rng(42)
    for seed, label in enumerate(rng.permutation(np.repeat(list(LEVELS), 25))):
        loads = rng.uniform(0.2, 1.0, 2)
        change = int(rng.integers(2000, 4001)) * DT
        for name, adaptive in METHODS.items():
            a = run(adaptive, loads, change=change, noise=LEVELS[label], seed=seed)
            errors = a["estimate"] - a["mass"]
            angle = np.degrees(a["error"])
            checks = {}
            for key, time in zip(CHECKS, (3.0, change + 0.05, change + 2)):
                i = round(time / DT)
                checks[key + "_error_kg"] = errors[i]
                checks[key + "_sd_kg"] = a["sigma"][i] if name == "Bayesian" else None
            yield dict(
                seed=seed,
                noise=label,
                initial_kg=loads[0],
                final_kg=loads[1],
                change_s=change,
                controller=name,
                rmse_deg=np.sqrt(np.mean(angle**2)),
                peak_deg=abs(angle).max(),
                mass_mae_g=1000 * abs(errors).mean(),
                recovery_s=recovery(errors[round(change / DT) :]),
                **checks,
            )


def main():
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    rows = list(trials())
    OUT.mkdir(exist_ok=True)
    save("estimator_trials", rows)
    plot_comparison(plt, rows)
    plot_uncertainty(plt, rows)


def save(name, rows):
    with (OUT / f"{name}.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def plot_comparison(plt, rows):
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.5), layout="constrained")
    summary = []
    for i, (name, color) in enumerate(
        zip(METHODS, ["#b65727", "#525381", "#16869b", "#14804c"])
    ):
        for j, label in enumerate(LEVELS):
            group = [r for r in rows if r["noise"] == label and r["controller"] == name]
            times = [r["recovery_s"] for r in group if r["recovery_s"] is not None]
            summary.append(
                dict(
                    controller=name,
                    noise=label,
                    rmse_deg=np.mean([r["rmse_deg"] for r in group]),
                    mass_mae_g=np.mean([r["mass_mae_g"] for r in group]),
                    recovered=len(times),
                    median_recovery_s=np.median(times) if times else None,
                    worst_peak_deg=max(r["peak_deg"] for r in group),
                )
            )
        for ax, key in zip(axes, ("rmse_deg", "mass_mae_g")):
            ax.bar(
                np.arange(4) + 0.2 * (i - 1.5),
                [s[key] for s in summary[-4:]],
                width=0.19,
                color=color,
                label=name,
            )
    save("estimator_summary", summary)
    for ax, title in zip(
        axes, ["Mean tracking RMSE (degrees)", "Mean absolute mass error (g)"]
    ):
        ax.set_xticks(range(4), LEVELS)
        ax.set(title=title, xlabel="Sensor noise")
    axes[0].legend()
    fig.savefig(OUT / "estimator_comparison.png", dpi=150)
    plt.close(fig)


def plot_uncertainty(plt, rows):
    fig, (trace, coverage) = plt.subplots(1, 2, figsize=(10, 4.5), layout="constrained")
    sample = next(
        r for r in rows if r["controller"] == "Bayesian" and r["noise"] == "High"
    )
    a = run(
        "Bayesian",
        (sample["initial_kg"], sample["final_kg"]),
        change=sample["change_s"],
        noise=LEVELS["High"],
        seed=sample["seed"],
    )
    t, m, s = a["time"], a["estimate"], a["sigma"]
    trace.fill_between(t, m - 1.96 * s, m + 1.96 * s, alpha=0.3, label="95% interval")
    trace.plot(t, m, label="Estimate", color="#087879")
    trace.plot(t, a["mass"], "k--", label="True mass")
    trace.set(
        title=f"High noise, seed {sample['seed']}",
        xlabel="Time (s)",
        ylabel="Mass (kg)",
    )
    trace.legend()
    coverage.plot([0, 100], [0, 100], "k--", lw=1)
    data = []
    for key, label in zip(CHECKS, ["At 3 s", "50 ms after change", "2 s after change"]):
        for level in (50, 70, 80, 90, 95):
            z = NormalDist().inv_cdf(0.5 + level / 200)
            for noise in ["All", *LEVELS]:
                subset = [
                    r
                    for r in rows
                    if r["controller"] == "Bayesian" and noise in ("All", r["noise"])
                ]
                hits = sum(
                    abs(r[key + "_error_kg"]) <= z * r[key + "_sd_kg"] for r in subset
                )
                data.append(
                    dict(
                        checkpoint=key,
                        noise=noise,
                        nominal_pct=level,
                        n=len(subset),
                        covered=hits,
                        coverage_pct=100 * hits / len(subset),
                    )
                )
        pts = [r for r in data if r["checkpoint"] == key and r["noise"] == "All"]
        coverage.plot(
            [r["nominal_pct"] for r in pts],
            [r["coverage_pct"] for r in pts],
            "o-",
            label=label,
        )
    save("coverage", data)
    coverage.set(
        xlim=(45, 101),
        ylim=(-3, 104),
        title="Coverage across 100 trials",
        xlabel="Nominal interval (%)",
        ylabel="True mass inside interval (%)",
    )
    coverage.legend()
    fig.savefig(OUT / "uncertainty.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    main()
