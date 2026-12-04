"""Reproducible detection trials. Times and masses are visible to scoring only."""

import csv
from statistics import NormalDist

import numpy as np

from arm import DT
from benchmark import OUT, recovery
from change_detection import simulate

METHODS = ("threshold", "robust", "cusum")
CASES = ("unchanged", "small", "large", "ramp", "noise", "repeated")
LEVELS = (50, 70, 80, 90, 95)


def match(events, alarms):
    remaining = list(alarms)
    delays = []
    for event in events:
        hit = next((a for a in remaining if event < a <= event + 1), None)
        delays.append(None if hit is None else hit - event)
        if hit is not None:
            remaining.remove(hit)
    return delays, len(remaining)


def scenario(case, seed):
    rng = np.random.default_rng(seed)
    start = rng.uniform(0.25, 0.45)
    end = rng.uniform(0.75, 0.95)
    if rng.random() < 0.5:
        start, end = end, start
    t = int(rng.integers(2200, 3301)) * DT
    changes = {
        "unchanged": [],
        "noise": [],
        "small": [(t, start + np.sign(end - start) * 0.06)],
        "large": [(t, end)],
        "repeated": [(3.03, end), (6.07, start), (9.01, end)],
        "ramp": [
            (t + 0.1 * i, start + (end - start) * (i + 1) / 20) for i in range(20)
        ],
    }[case]
    events = [s for s, _ in changes]
    if case == "ramp":
        events = events[:1]
    return {
        "initial": start,
        "schedule": changes,
        "noise": 0.005 if case == "noise" else 0.1,
        "seed": seed,
        "change": t,
        "noise_after": 0.1 if case == "noise" else None,
    }, events


def evaluate(method, case, seed):
    args, events = scenario(case, seed)
    trace, log = simulate(method, **args)
    alarms = [r.time for r in log if r.alarm]
    delays, extra = match(events, alarms)
    error = trace["estimate"] - trace["mass"]
    row = {
        "case": case,
        "method": method,
        "seed": seed,
        "events": len(events),
        "misses": delays.count(None),
        "extra_alarms": extra,
        "rmse_deg": np.sqrt(np.mean(np.degrees(trace["error"]) ** 2)),
    }
    for j, (event, delay) in enumerate(zip(events, delays)):
        row[f"delay_{j}"] = delay
        if delay is not None and case != "ramp":
            stop = events[j + 1] if j + 1 < len(events) else 12
            row[f"recovery_{j}"] = recovery(
                error[round((event + delay) / DT) : round(stop / DT)]
            )
    if case == "large":
        for key, time in [
            ("before", 3.0),
            ("transition", events[0] + 0.05),
            ("after", events[0] + 2),
        ]:
            i = round(time / DT)
            row[key + "_error"] = error[i]
            row[key + "_sd"] = trace["sigma"][i]
    return row


def save(name, rows):
    keys = list(dict.fromkeys(k for row in rows for k in row))
    with (OUT / f"{name}.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, keys, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def summarize(rows):
    summaries = []
    for case in CASES:
        for method in METHODS:
            group = [r for r in rows if r["case"] == case and r["method"] == method]

            def times(prefix, group=group):
                return [
                    v
                    for r in group
                    for k, v in r.items()
                    if k.startswith(prefix) and v is not None
                ]

            delays = times("delay_")
            rec = times("recovery_")
            summaries.append(
                {
                    "case": case,
                    "method": method,
                    "trials": len(group),
                    "events": sum(r["events"] for r in group),
                    "detected": len(delays),
                    "median_delay_ms": round(1000 * np.median(delays), 2)
                    if delays
                    else None,
                    "recovered": len(rec),
                    "median_recovery_ms": round(1000 * np.median(rec), 2)
                    if rec
                    else None,
                    "trials_with_extra": sum(r["extra_alarms"] > 0 for r in group),
                    "mean_rmse_deg": round(np.mean([r["rmse_deg"] for r in group]), 4),
                }
            )
    return summaries


def coverage(rows):
    for method in METHODS:
        group = [r for r in rows if r["case"] == "large" and r["method"] == method]
        for key in ("before", "transition", "after"):
            for pct in LEVELS:
                z = NormalDist().inv_cdf(0.5 + pct / 200)
                widths = [z * r[key + "_sd"] for r in group]
                hits = sum(abs(r[key + "_error"]) <= w for r, w in zip(group, widths))
                yield {
                    "method": method,
                    "checkpoint": key,
                    "nominal": pct,
                    "n": len(group),
                    "covered": hits,
                    "empirical": 100 * hits / len(group),
                    "mean_width_g": 2000 * np.mean(widths),
                }


def study(start, n, prefix):
    OUT.mkdir(exist_ok=True)
    rows = [
        evaluate(m, c, s)
        for s in range(start, start + n)
        for c in CASES
        for m in METHODS
    ]
    save(prefix + "_trials", rows)
    save(prefix + "_summary", summarize(rows))
    save(prefix + "_coverage", list(coverage(rows)))


def figures():
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    args, events = scenario("large", 2000)
    a, log = simulate("cusum", **args)
    fig, axes = plt.subplots(4, 1, figsize=(9, 7), sharex=True, layout="constrained")
    t = a["time"]
    windows = [r.time for r in log]
    axes[0].plot(t, a["mass"], "k--", label="True")
    axes[0].plot(t, a["estimate"], color="#007573", label="Estimate")
    axes[0].legend(ncol=2)
    axes[0].set_ylabel("Mass (kg)")
    axes[1].plot(t, a["sigma"] * 1000, color="#3657a1")
    axes[1].set(yscale="log", ylabel="SD (g)")
    axes[2].plot(windows, [r.z for r in log], color="#53547d")
    axes[2].set_ylabel("Innovation (z)")
    states = ["learning", "confident", "uncertain", "relearning"]
    axes[3].step(
        [0] + windows,
        [0] + [states.index(r.state) for r in log],
        where="post",
        color="#007573",
    )
    axes[3].set_yticks(range(4), states)
    axes[3].set(xlabel="Time (s)", ylim=(-0.3, 3.3))
    for ax in axes:
        ax.set_xlim(0, 12)
        ax.axvline(events[0], ls=":", color="black")
        for r in log:
            if r.alarm:
                ax.axvline(r.time, color="#b44e16", ls="--")
        ax.grid(alpha=0.14)
    fig.suptitle(
        "CUSUM, seed 2000   |   Black dotted = payload change   |   Orange dashed = alarm"
    )
    fig.savefig(OUT / "change_detection.png", dpi=150)
    plt.close(fig)
    with (OUT / "detection_coverage.csv").open() as f:
        data = list(csv.DictReader(f))
    fig, axes = plt.subplots(1, 3, figsize=(11, 4), sharey=True, layout="constrained")
    for ax, key, title in zip(
        axes,
        ("before", "transition", "after"),
        ("At 3 s", "50 ms after change", "2 s after change"),
    ):
        ax.plot([50, 95], [50, 95], "k--", alpha=0.5)
        for method, style in zip(METHODS, ("o-", "s--", "x:")):
            values = [
                float(r["empirical"])
                for r in data
                if r["method"] == method and r["checkpoint"] == key
            ]
            ax.plot(LEVELS, values, style, label=method)
        ax.set(title=title, xlabel="Nominal coverage (%)", ylim=(-3, 105))
        ax.grid(alpha=0.2)
    axes[0].set_ylabel("Observed coverage (%)")
    axes[0].legend()
    fig.suptitle("Mass intervals across 50 held-out large changes")
    fig.savefig(OUT / "calibration_comparison.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    study(1000, 5, "development")
    study(2000, 50, "detection")
    figures()
