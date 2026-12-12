"""CARLA helpers: ground-truth obstacle sensing, lane following, spawn selection."""
import math

import carla

from .geometry import in_path, pure_pursuit_steer


def dot(a, b):
    return a.x * b.x + a.y * b.y + a.z * b.z


def speed(actor):
    v = actor.get_velocity()
    return math.sqrt(v.x ** 2 + v.y ** 2 + v.z ** 2)


def to_ego_frame(ego_tf, loc):
    d = loc - ego_tf.location
    return dot(d, ego_tf.get_forward_vector()), dot(d, ego_tf.get_right_vector())


class GroundTruthSensor:
    """Finds the closest vehicle or pedestrian in the ego's path using simulator state."""

    def __init__(self, world, ego, max_range=80.0):
        self.world = world
        self.ego = ego
        self.max_range = max_range

    def measure(self):
        ego_tf = self.ego.get_transform()
        fwd, right = ego_tf.get_forward_vector(), ego_tf.get_right_vector()
        ego_v = self.ego.get_velocity()
        ego_bb = self.ego.bounding_box
        ego_front = ego_bb.location.x + ego_bb.extent.x

        best = None
        actors = list(self.world.get_actors().filter("vehicle.*")) + \
            list(self.world.get_actors().filter("walker.pedestrian.*"))
        for a in actors:
            if a.id == self.ego.id:
                continue
            rel_x, rel_y = to_ego_frame(ego_tf, a.get_location())
            if rel_x <= 0 or rel_x > self.max_range:
                continue
            v = a.get_velocity()
            rel_v = carla.Vector3D(v.x - ego_v.x, v.y - ego_v.y, v.z - ego_v.z)
            closing = -dot(rel_v, fwd)
            rel_vy = dot(rel_v, right)
            ext = a.bounding_box.extent
            if not in_path(rel_x, rel_y, rel_vy, closing, ego_bb.extent.y, ext.y):
                continue
            gap = rel_x - ego_front - ext.x
            if best is None or gap < best["gap"]:
                best = {"gap": gap, "closing": closing, "actor": a,
                        "type": "pedestrian" if a.type_id.startswith("walker") else "vehicle"}
        return best


class LaneFollower:
    """Pure-pursuit steering on map waypoints plus a P speed controller."""

    def __init__(self, world, vehicle, target_speed):
        self.map = world.get_map()
        self.vehicle = vehicle
        self.target_speed = target_speed

    def control(self):
        tf = self.vehicle.get_transform()
        v = speed(self.vehicle)
        wp = self.map.get_waypoint(tf.location)
        look = max(6.0, 0.8 * v)
        nxt = wp.next(look)
        target = nxt[0].transform.location if nxt else wp.transform.location
        rel_x, rel_y = to_ego_frame(tf, target)
        steer = pure_pursuit_steer(rel_x, rel_y)
        err = self.target_speed - v
        throttle = max(0.0, min(0.75, 0.4 * err + 0.25)) if err > -0.5 else 0.0
        brake = max(0.0, min(0.5, -0.3 * err)) if err < -1.0 else 0.0
        return carla.VehicleControl(throttle=throttle, steer=steer, brake=brake)


def find_straight_spawn(world, length=170.0, max_heading_change=2.0):
    """Pick a spawn point with a long straight, single-direction road ahead."""
    m = world.get_map()
    best = None
    for sp in m.get_spawn_points():
        wp = m.get_waypoint(sp.location)
        if wp.is_junction:
            continue
        yaw0 = wp.transform.rotation.yaw
        ok, d = True, 0.0
        cur = wp
        while d < length:
            nxt = cur.next(5.0)
            if not nxt:
                ok = False
                break
            cur = nxt[0]
            d += 5.0
            dyaw = (cur.transform.rotation.yaw - yaw0 + 180) % 360 - 180
            if abs(dyaw) > max_heading_change or cur.is_junction:
                ok = False
                break
        if ok:
            best = wp.transform
            break
    if best is None:
        raise RuntimeError("No straight road found on this map; try --town Town04")
    best.location.z += 0.5
    return best


def offset_transform(tf, forward=0.0, right=0.0, z=0.0):
    f, r = tf.get_forward_vector(), tf.get_right_vector()
    loc = carla.Location(tf.location.x + f.x * forward + r.x * right,
                         tf.location.y + f.y * forward + r.y * right,
                         tf.location.z + z)
    return carla.Transform(loc, carla.Rotation(tf.rotation.pitch, tf.rotation.yaw,
                                               tf.rotation.roll))


def set_forward_speed(actor, tf, v):
    f = tf.get_forward_vector()
    actor.set_target_velocity(carla.Vector3D(f.x * v, f.y * v, 0.0))
