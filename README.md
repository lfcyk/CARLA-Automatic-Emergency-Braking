# CARLA Automatic Emergency Braking

A time-to-collision (TTC) based Automatic Emergency Braking (AEB) system for the
[CARLA](https://carla.org) simulator (0.9.16), tested on three Euro NCAP-inspired
scenarios with AEB **off vs on**. Obstacles are sensed from simulator ground truth.

<!-- Add demo.mp4 / GIF and results/*.png here after running -->

## How it works

Every 50 ms (synchronous mode, 20 Hz) the system:

1. **Senses** the closest vehicle or pedestrian in the ego's path from CARLA ground truth
   (`aeb/sim.py`). Lateral motion is predicted, so a pedestrian walking into the lane is
   picked up before they are in front of the car.
2. **Computes** time to collision `TTC = gap / closing speed` and the deceleration needed to
   avoid contact, including where a braking lead car will stop (`aeb/controller.py`).
3. **Acts** in stages:

| Stage   | Trigger                                              | Brake |
|---------|------------------------------------------------------|-------|
| WARNING | TTC < 2.6 s                                          | 0     |
| PARTIAL | TTC < 1.6 s                                          | 0.4   |
| FULL    | TTC < 1.0 s, or required decel > 4.8 m/s², or gap < 1.5 m | 1.0 (latched until stop) |
| HOLD    | car stopped by AEB                                   | 1.0   |

## Scenarios

| Name           | Description                                            |
|----------------|--------------------------------------------------------|
| `lead_stopped` | Ego at 50 km/h approaches a stationary car (CCRs-like) |
| `lead_braking` | Lead car 15 m ahead at 50 km/h brakes hard (CCRb-like) |
| `pedestrian`   | Ego at 40 km/h, adult steps out from the right (CPNA-like) |

## Run it

Requires CARLA 0.9.16 running locally and Python 3.10 to 3.12 (the `carla` wheel version must
match the simulator).

```bash
pip install -r requirements.txt
# start the simulator, e.g. ./CarlaUE4.sh  (or CarlaUE4.exe on Windows)
python run.py --all          # 3 scenarios x AEB off/on, ~2 min; writes results/
python analyze.py            # metrics table, plots, and results/demo.mp4
```

Single run: `python run.py --scenario pedestrian --aeb on`. Use `--no-video` for speed and
`--town` to pick a map (default Town04, which has long straight roads).

Outputs in `results/`:
- `metrics.md` / `metrics.csv`: collision, impact speed, min gap, min TTC, peak decel per run
- `<scenario>.png`: speed, gap and TTC over time, AEB off vs on
- `<scenario>_<on|off>.mp4` and `demo.mp4`: chase-cam video with HUD overlay

## Tests

```bash
pytest
```

The controller is pure Python and is checked with a 1-D braking model (stationary targets at
20 to 50 km/h and a lead car braking at up to 8 m/s²) without needing CARLA.

## Results

<!-- paste results/metrics.md here -->
