"""Run 100 matched controller comparisons and summarize tracking and recovery."""

import csv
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


def trials():
    rng = np.random.default_rng(42)
    for seed, label in enumerate(rng.permutation(np.repeat(list(LEVELS), 25))):
        loads = rng.uniform(0.2, 1.0, 2)
        change = int(rng.integers(2000, 4001)) * DT
        for adaptive in (False, True):
            a = run(adaptive, loads, change=change, noise=LEVELS[label], seed=seed)
            errors = a["estimate"] - a["mass"]
            angle = np.degrees(a["error"])
            yield dict(
                seed=seed,
                noise=label,
                initial_kg=loads[0],
                final_kg=loads[1],
                change_s=change,
                controller="Adaptive" if adaptive else "Fixed",
                rmse_deg=np.sqrt(np.mean(angle**2)),
                peak_deg=abs(angle).max(),
                mass_mae_g=1000 * abs(errors).mean(),
                recovery_s=recovery(errors[round(change / DT) :]),
            )


def main():
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    rows = list(trials())
    OUT.mkdir(exist_ok=True)
    with (OUT / "trials.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    fig, axes = plt.subplots(1, 2, figsize=(9, 4), layout="constrained")
    for ax, key, title in zip(
        axes,
        ["rmse_deg", "mass_mae_g"],
        ["Tracking RMSE (degrees)", "Mean absolute mass error (g)"],
    ):
        for controller, offset, color in [
            ("Fixed", -0.13, "#bb502a"),
            ("Adaptive", 0.13, "#057971"),
        ]:
            for i, label in enumerate(LEVELS):
                subset = [
                    r
                    for r in rows
                    if r["controller"] == controller and r["noise"] == label
                ]
                values = [r[key] for r in subset]
                ax.scatter(
                    np.full(len(values), i + offset),
                    values,
                    s=14,
                    color=color,
                    alpha=0.35,
                )
                ax.plot(
                    i + offset,
                    np.mean(values),
                    "_",
                    ms=17,
                    mew=3,
                    color=color,
                    label=controller if i == 0 else None,
                )
                recovered = [
                    r["recovery_s"] for r in subset if r["recovery_s"] is not None
                ]
                print(
                    title,
                    controller,
                    label,
                    round(np.mean(values), 3),
                    "recovered",
                    len(recovered),
                )
        ax.set_xticks(range(4), LEVELS)
        ax.set(title=title, xlabel="Sensor noise", ylim=(0, None))
        ax.grid(axis="y", alpha=0.2)
    axes[0].legend(loc="upper center", ncol=2)
    axes[0].set_ylim(top=6.8)
    fig.suptitle("25 matched trials per level   •   Bars show means")
    fig.savefig(OUT / "noise.png", dpi=140)
    plt.close(fig)


if __name__ == "__main__":
    main()
