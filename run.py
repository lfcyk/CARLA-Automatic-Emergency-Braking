"""Run AEB scenarios in CARLA 0.9.16, log per-frame data and record video.

Usage:
    python run.py --all                      # every scenario, AEB on and off
    python run.py --scenario lead_stopped --aeb on
"""
import argparse
import csv
import json
import math
import queue
from pathlib import Path

import carla
import cv2
import numpy as np

from aeb.controller import AEBController
from aeb.overlay import draw_hud
from aeb.scenarios import SCENARIOS
from aeb.sim import GroundTruthSensor, LaneFollower, find_straight_spawn, set_forward_speed, speed

DT = 0.05  # 20 Hz fixed step
W, H = 1280, 720


def run_one(client, world, scenario_cls, aeb_on, out_dir, record=True):
    sc = scenario_cls()
    tag = f"{sc.name}_{'on' if aeb_on else 'off'}"
    bp_lib = world.get_blueprint_library()
    ego_tf = find_straight_spawn(world)
    actors = []
    try:
        ego = world.spawn_actor(bp_lib.find("vehicle.lincoln.mkz_2020"), ego_tf)
        actors.append(ego)
        actors += sc.setup(world, bp_lib, ego_tf)

        collisions = []
        col_bp = bp_lib.find("sensor.other.collision")
        col = world.spawn_actor(col_bp, carla.Transform(), attach_to=ego)
        actors.append(col)
        col.listen(lambda e: collisions.append(e.other_actor.type_id)
                   if e.other_actor.type_id.startswith(("vehicle", "walker")) else None)

        frames = queue.Queue()
        cam = None
        if record:
            cam_bp = bp_lib.find("sensor.camera.rgb")
            cam_bp.set_attribute("image_size_x", str(W))
            cam_bp.set_attribute("image_size_y", str(H))
            cam_bp.set_attribute("fov", "90")
            cam = world.spawn_actor(cam_bp, carla.Transform(carla.Location(x=-7.0, z=3.0),
                                                            carla.Rotation(pitch=-12.0)),
                                    attach_to=ego)
            actors.append(cam)
            cam.listen(frames.put)

        world.tick()
        set_forward_speed(ego, ego_tf, sc.ego_speed)
        sc.start(ego_tf)

        driver = LaneFollower(world, ego, sc.ego_speed)
        sensor = GroundTruthSensor(world, ego)
        aeb = AEBController()
        spectator = world.get_spectator()

        writer = None
        if record:
            writer = cv2.VideoWriter(str(out_dir / f"{tag}.mp4"),
                                     cv2.VideoWriter_fourcc(*"mp4v"), int(1 / DT), (W, H))

        rows, t, stopped_for, after_col = [], 0.0, 0.0, 0.0
        impact_speed = None
        while t < sc.duration:
            sc.tick(t, ego)
            v = speed(ego)
            obs = sensor.measure()
            gap = obs["gap"] if obs else None
            closing = obs["closing"] if obs else None
            out = aeb.step(v, gap, closing)

            ctrl = driver.control()
            if aeb_on and out.brake > 0:
                ctrl.throttle, ctrl.brake = 0.0, out.brake
            ego.apply_control(ctrl)

            world.tick()
            t += DT
            collided = len(collisions) > 0
            if collided and impact_speed is None:
                impact_speed = v

            rows.append({"t": round(t, 3), "speed": v, "gap": gap, "closing": closing,
                         "ttc": out.ttc if math.isfinite(out.ttc) else None,
                         "stage": out.stage.name, "aeb_brake": out.brake,
                         "applied_brake": ctrl.brake, "throttle": ctrl.throttle,
                         "collided": int(collided),
                         "obstacle": obs["type"] if obs else None})

            ego_now = ego.get_transform()
            spectator.set_transform(carla.Transform(
                ego_now.transform(carla.Location(x=-8.0, z=3.5)),
                carla.Rotation(pitch=-12.0, yaw=ego_now.rotation.yaw)))

            if record:
                img = frames.get(timeout=5.0)
                arr = np.frombuffer(img.raw_data, dtype=np.uint8).reshape(H, W, 4)[:, :, :3].copy()
                draw_hud(arr, sc.title, aeb_on, v * 3.6, gap, out.ttc, out.stage.name,
                         ctrl.brake, t, collided)
                writer.write(arr)

            stopped_for = stopped_for + DT if v < 0.2 else 0.0
            after_col = after_col + DT if collided else 0.0
            if stopped_for > 2.0 or after_col > 2.0:
                break

        if writer:
            writer.release()
        with open(out_dir / f"{tag}.csv", "w", newline="") as f:
            wr = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            wr.writeheader()
            wr.writerows(rows)
        meta = {"scenario": sc.name, "title": sc.title, "aeb": aeb_on,
                "ego_speed_kmh": sc.ego_speed * 3.6, "collided": bool(collisions),
                "collision_with": collisions[0] if collisions else None,
                "impact_speed_kmh": impact_speed * 3.6 if impact_speed is not None else None}
        (out_dir / f"{tag}.json").write_text(json.dumps(meta, indent=2))
        print(f"[{tag}] collided={meta['collided']} impact={meta['impact_speed_kmh']}")
    finally:
        for a in actors:
            if isinstance(a, carla.Sensor):
                a.stop()
        client.apply_batch_sync([carla.command.DestroyActor(a) for a in actors])
        world.tick()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--host", default="localhost")
    p.add_argument("--port", type=int, default=2000)
    p.add_argument("--town", default="Town04")
    p.add_argument("--scenario", choices=list(SCENARIOS), default="lead_stopped")
    p.add_argument("--aeb", choices=["on", "off", "both"], default="both")
    p.add_argument("--all", action="store_true", help="run every scenario")
    p.add_argument("--no-video", action="store_true")
    p.add_argument("--out", default="results")
    args = p.parse_args()

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    world = client.get_world()
    if not world.get_map().name.endswith(args.town):
        world = client.load_world(args.town)

    original = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = DT
    world.apply_settings(settings)
    try:
        names = list(SCENARIOS) if args.all else [args.scenario]
        modes = {"on": [True], "off": [False], "both": [False, True]}[args.aeb]
        for n in names:
            for m in modes:
                run_one(client, world, SCENARIOS[n], m, out_dir, record=not args.no_video)
    finally:
        world.apply_settings(original)

    print(f"Done. Now run: python analyze.py --dir {out_dir}")


if __name__ == "__main__":
    main()
