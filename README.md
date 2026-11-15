# Adaptive robot system identification

Can a robot estimate its payload while moving? In this MuJoCo experiment, a 30 cm arm follows a repeating motion for 12 seconds. At 6 seconds the payload changes from 400 g to 900 g.

![Payload estimate and tracking error over time](results/tracking.png)

Both controllers start with a 300 g estimate and share the same feedback gains and 4 N·m torque limit. The fixed controller keeps that estimate. The adaptive controller estimates acceleration from successive velocity readings and uses the difference between measured and predicted torque to update the mass estimate every 2 ms.

The adaptive controller settled within 10 g of the new payload after **0.408 s**. Across the full run, root mean square tracking error was **0.225°** with adaptation and **3.330°** with the fixed controller.

## Run with uv

```sh
uv run --locked python arm.py
uv run --locked pytest -q
```

The first command prints the results and regenerates the plot. The experiment assumes noise-free measurements, known friction and an instantaneous payload change that preserves joint position and velocity. The estimator receives no notification of the change.

[Design overview](docs/design/adaptive_robot_overview.md)
