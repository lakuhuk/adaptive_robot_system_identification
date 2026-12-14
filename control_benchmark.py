"""Matched transport trials, including failures and timed-out plans."""

import numpy as np

from adaptive_control import CONTROLLERS, metrics, simulate
from benchmark import OUT
from calibration import CASES, save


def benchmark():
    rows = []
    for seed in range(3000, 3050):
        for case in CASES:
            for name in CONTROLLERS:
                a = simulate(name, case, seed)
                rows.append({"case": case, "seed": seed, "method": name, **metrics(a)})
    save("control_trials", rows)
    summary = []
    for case in ("all", *CASES):
        for name in CONTROLLERS:
            group = [r for r in rows if case == "all" or r["case"] == case]
            group = [r for r in group if r["method"] == name]
            means = {k: np.mean([r[k] for r in group]) for k in list(rows[0])[3:]}
            summary.append({"case": case, "method": name, "n": len(group), **means})
    save("control_summary", summary)


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    benchmark()
    from control_visual import animate, chart

    chart()
    animate()
