"""Render the noise-free 12-second comparison using actual simulated angles."""

from math import cos, sin, degrees
from PIL import Image, ImageDraw, ImageFont

from arm import DT, run
from benchmark import OUT

INK = "#193048"
COLORS = ("#bc502c", "#08796e")
FONT = ImageFont.load_default(size=16)
BIG = ImageFont.load_default(size=21)


def render(traces, i):
    image = Image.new("RGB", (780, 425), "#f1f5f8")
    draw = ImageDraw.Draw(image)
    t = traces[0]["time"][i]
    mass = traces[0]["mass"][i]
    draw.rectangle((0, 0, 780, 49), fill=INK)
    draw.text((20, 13), "Payload change   /   noise-free", font=BIG, fill="white")
    draw.text(
        (510, 14), f"{t:04.1f} s     Load  {mass * 1000:.0f} g", font=BIG, fill="white"
    )
    for j, trace in enumerate(traces):
        left = 14 + j * 384
        color = COLORS[j]
        draw.rounded_rectangle((left, 62, left + 368, 352), 14, fill="white")
        draw.text((left + 16, 74), ("Fixed", "Adaptive")[j], font=BIG, fill=color)
        pivot = (left + 258, 120)
        target = trace["target"][i]
        angle = target - trace["error"][i]

        def point(a):
            return pivot[0] - 182 * sin(a), pivot[1] + 182 * cos(a)

        draw.line([point(0.45 + 0.01 * k) for k in range(71)], fill="#c9d6df", width=2)
        draw.line([pivot, point(angle)], fill=color, width=10)
        draw.circle(pivot, 9, fill=INK)
        draw.circle(point(angle), 8 + mass * 6, fill=color)
        draw.circle(point(target), 17, outline=INK, width=2)
        draw.text(
            (left + 16, 320),
            f"Estimate  {trace['estimate'][i] * 1000:.0f} g",
            font=FONT,
            fill=INK,
        )
        draw.text(
            (left + 200, 320),
            f"Error  {abs(degrees(target - angle)):.2f}°",
            font=FONT,
            fill=INK,
        )
    draw.text(
        (25, 363),
        "Ring = target     |     Filled circle = payload",
        font=FONT,
        fill=INK,
    )
    draw.text((565, 363), "Load changes at 6 s", font=FONT, fill=INK)
    draw.line((25, 400, 755, 400), fill="#cedae0", width=6)
    draw.line((25, 400, 25 + 730 * t / 12, 400), fill=INK, width=6)
    draw.line((390, 392, 390, 408), fill=COLORS[0], width=3)
    return image


def main():
    traces = run(False), run(True)
    frames = [
        render(traces, i) for i in range(0, len(traces[0]["time"]), round(0.08 / DT))
    ]
    OUT.mkdir(exist_ok=True)
    frames[0].save(
        OUT / "comparison.gif",
        save_all=True,
        append_images=frames[1:],
        duration=80,
        loop=0,
    )


if __name__ == "__main__":
    main()
