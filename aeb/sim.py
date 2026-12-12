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

    def __init__(self, world, vehicle, target_speed, gear=4):
        self.map = world.get_map()
        self.vehicle = vehicle
        self.target_speed = target_speed
        # Cars are launched at test speed with set_target_velocity while in neutral; the
        # automatic gearbox then drops into 1st and engine-brakes ~4 m/s. A fixed gear
        # keeps the cruise speed steady (None = automatic).
        self.gear = gear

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
        ctrl = carla.VehicleControl(throttle=throttle, steer=steer, brake=brake)
        if self.gear is not None:
            ctrl.manual_gear_shift, ctrl.gear = True, self.gear
        return ctrl


def _straight_length(wp, limit, max_heading_change, step=5.0):
    yaw0 = wp.transform.rotation.yaw
    d, cur = 0.0, wp
    while d < limit:
        nxt = cur.next(step)
        if not nxt:
            break
        cur = nxt[0]
        dyaw = (cur.transform.rotation.yaw - yaw0 + 180) % 360 - 180
        if abs(dyaw) > max_heading_change or cur.is_junction:
            break
        d += step
    return d


def find_straight_spawn(world, length=170.0, max_heading_change=2.0):
    """Pick a start pose with a long straight road ahead.

    Map spawn points rarely sit at the start of a long straight (Town04's best gives
    ~145 m), so scan all driving-lane waypoints and take the one with the longest
    straight, preferring a lane that has another driving lane on its right (room for
    the pedestrian to step out from).
    """
    m = world.get_map()
    best, best_key = None, None
    for wp in m.generate_waypoints(10.0):
        if wp.is_junction or wp.lane_type != carla.LaneType.Driving:
            continue
        d = _straight_length(wp, length + 60.0, max_heading_change)
        if d < length:
            continue
        right = wp.get_right_lane()
        has_right = right is not None and right.lane_type == carla.LaneType.Driving
        key = (has_right, d, -abs(wp.lane_id), wp.road_id)
        if best_key is None or key > best_key:
            best, best_key = wp, key
    if best is None:
        raise RuntimeError("No straight road found on this map; try --town Town04")
    tf = best.transform
    tf.location.z += 0.5
    return tf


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
