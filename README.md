# CARLA Automatic Emergency Braking

A time-to-collision (TTC) based Automatic Emergency Braking (AEB) system for the
[CARLA](https://carla.org) simulator (0.9.16), tested on three Euro NCAP-inspired
scenarios with AEB **off vs on**. Obstacles are sensed from simulator ground truth.

![AEB off vs on in CARLA](media/demo.gif)

*AEB off vs on in each scenario: stationary car, hard-braking lead car, pedestrian stepping out.
[Watch the higher-quality MP4](media/demo.mp4).*

**Result:** without AEB, the car hits the obstacle at almost full speed in all three scenarios
(49 km/h into a stopped car, 49 km/h into a hard-braking car, 40 km/h into a pedestrian). With
AEB on, it brakes in stages (warning, partial, full) as time to collision drops and stops
3.9 to 5.1 m short every time, with no collisions. Full numbers and plots are in [Results](#results).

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

The trimmed highlight in `media/` (`demo.gif`, `demo.mp4`) was cut from these with ffmpeg.

## Tests

```bash
pytest
```

The controller is pure Python and is checked with a 1-D braking model (stationary targets at
20 to 50 km/h and a lead car braking at up to 8 m/s²) without needing CARLA.

## Results

Measured in CARLA 0.9.16, Town04, 20 Hz synchronous mode:

| scenario | aeb | start_speed_kmh | collision | impact_speed_kmh | min_gap_m | final_gap_m | min_ttc_s | first_warning_s | first_brake_s | mean_brake_decel_ms2 |
|---|---|---|---|---|---|---|---|---|---|---|
| lead_stopped | off | 50.0 | yes | 49.2 | -0.16 | -0.13 | 0.0 | 1.55 | 2.55 | - |
| lead_stopped | on | 50.0 | no | - | 5.07 | 5.07 | 0.94 | 1.55 | 2.55 | 7.6 |
| lead_braking | off | 50.0 | yes | 49.2 | -0.1 | -0.06 | 0.0 | 3.95 | 3.95 | - |
| lead_braking | on | 50.0 | no | - | 3.9 | 3.9 | 0.76 | 3.95 | 3.95 | 8.0 |
| pedestrian | off | 40.0 | yes | 39.5 | -1.91 | -1.91 | 0.0 | 3.65 | 4.65 | - |
| pedestrian | on | 40.0 | no | - | 4.3 | 4.33 | 0.83 | 3.65 | 4.65 | 6.6 |

- **Collision**: all three AEB-off runs hit at close to full speed; all three AEB-on runs stop
  3.9 to 5.1 m short.
- `min_gap_m` is bumper to bumper (negative = contact). `first_warning_s` / `first_brake_s` on
  AEB-off runs show when the AEB *would* have acted; the brake is not applied.
- `mean_brake_decel_ms2`: average deceleration from the first AEB brake command until the car stops.

### Car-to-car, stationary target (50 km/h)
![lead_stopped](results/lead_stopped.png)

### Car-to-car, lead brakes hard (50 km/h, 15 m gap)
![lead_braking](results/lead_braking.png)

### Pedestrian steps out (40 km/h)
![pedestrian](results/pedestrian.png)

### Notes on the simulation setup

- Cars are launched at test speed with `set_target_velocity`. They are then in neutral, and
  CARLA's automatic gearbox drops into 1st and engine-brakes about 4 m/s, so the lane
  follower holds a fixed 4th gear to keep the cruise speed steady.
- In `lead_braking` the lead's speed is held exactly until it brakes (like a test-track target
  robot); with its own throttle, gear shifts made it slow abruptly and falsely trigger the AEB.
- The start pose is picked from all map waypoints (Town04 spawn points have at most ~145 m of
  straight road ahead).
