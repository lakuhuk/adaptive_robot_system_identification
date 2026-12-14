"""Draw the measured motion and compare paired trial averages."""

import csv
from math import cos, sin

from PIL import Image, ImageDraw

from adaptive_control import TARGETS, simulate
from animate import BIG, COLORS, FONT, INK
from arm import DT
from benchmark import OUT


def frame(traces, i):
    image = Image.new("RGB", (800, 540), "#edf3f7")
    draw = ImageDraw.Draw(image)
    draw.rectangle((0, 0, 800, 48), fill=INK)
    t = traces[0]["time"][i]
    draw.text(
        (20, 12),
        f"Repeated payload changes      {t:05.2f} s      Load {traces[0]['mass'][i] * 1000:.0f} g",
        font=BIG,
        fill="white",
    )
    draw.text((22, 382), "Applied torque (N m)    /    12 seconds", font=FONT, fill=INK)
    for value in (-4, 0, 4):
        y = 466 - value * 13
        draw.line((60, y, 770, y), fill="#b4c7d3")
        draw.text((24, y - 10), str(value), font=FONT, fill=INK)
    for j, a in enumerate(traces):
        left = 14 + 398 * j
        color = COLORS[j]
        draw.rounded_rectangle((left, 60, left + 374, 369), 12, fill="white")
        draw.text(
            (left + 16, 72), ["Adaptive", "Uncertainty-aware"][j], font=BIG, fill=color
        )
        draw.text(
            (left + 16, 104),
            f"Cap {a['rate'][i]:.0%}    {a['states'][round(t / DT) // 50]}    {a['estimate'][i] * 1000:.0f} g",
            font=FONT,
            fill=INK,
        )
        pivot = (left + 285, 150)

        def tip(angle, origin=pivot):
            return origin[0] - 155 * sin(angle), origin[1] + 155 * cos(angle)

        for target in TARGETS:
            draw.circle(tip(target), 4, fill="#b5c6ce")
        goal = a["target"][i]
        end = tip(goal - a["error"][i])
        draw.line((pivot, end), fill=color, width=9)
        draw.circle(pivot, 8, fill=INK)
        draw.circle(end, 11, fill=color)
        draw.circle(tip(goal), 15, outline=INK, width=2)
        draw.text(
            (left + 17, 332),
            f"Holds finished  {int(a['progress'][i])}/4     Torque {a['torque'][i]:.2f} N m",
            font=FONT,
            fill=INK,
        )
        if i:
            draw.line(
                [
                    (60 + 710 * k / 6000, 466 - 13 * a["torque"][k])
                    for k in range(0, i + 1, 5)
                ],
                fill=color,
                width=2,
            )
    return image


def animate():
    traces = [simulate(m, "repeated", 3000) for m in ("adaptive", "aware")]
    frames = [frame(traces, i) for i in range(0, 6000, 40)]
    frames[0].save(
        OUT / "adaptive_control.gif",
        save_all=True,
        append_images=frames[1:],
        duration=80,
        loop=0,
    )


def chart():
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    with (OUT / "control_summary.csv").open() as f:
        rows = [row for row in csv.DictReader(f) if row["case"] == "all"]
    fig, axes = plt.subplots(2, 2, figsize=(10, 5.6), layout="constrained")
    for ax, key, title in zip(
        axes.flat,
        ["success", "duration_s", "peak_deg", "saturation_pct"],
        [
            "Task success (%)",
            "Mean run duration (s)",
            "Mean peak error (degrees)",
            "Time at torque limit (%)",
        ],
    ):
        vals = [float(r[key]) * (100 if key == "success" else 1) for r in rows]
        bars = ax.barh(
            ["Fixed", "Adaptive", "Aware", "Oracle"],
            vals,
            color=["#7c8998", *COLORS, "#525486"],
        )
        ax.bar_label(bars, fmt="%.3g", padding=4)
        ax.set_xlim(0, max(vals) * 1.25 or 1)
        ax.invert_yaxis()
        ax.set_title(title)
    fig.suptitle("Four-target transport   /   300 trials per controller")
    fig.savefig(OUT / "control_comparison.png", dpi=150)
    plt.close(fig)
