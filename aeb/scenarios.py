"""Euro NCAP-inspired test scenarios. Speeds in m/s, distances in m."""
import carla

from .sim import LaneFollower, offset_transform, set_forward_speed, to_ego_frame


class Scenario:
    name = "base"
    title = "Base"
    ego_speed = 50 / 3.6
    duration = 14.0

    def setup(self, world, bp_lib, ego_tf):
        """Spawn other actors. Return list of actors to destroy afterwards."""
        raise NotImplementedError

    def start(self, ego_tf):
        """Called on the first tick after spawn (velocities can be set)."""

    def tick(self, t, ego):
        """Drive the other actors each frame."""


class LeadStopped(Scenario):
    name = "lead_stopped"
    title = "Car-to-car, stationary target (50 km/h)"
    ego_speed = 50 / 3.6
    gap = 60.0

    def setup(self, world, bp_lib, ego_tf):
        bp = bp_lib.find("vehicle.tesla.model3")
        self.lead = world.spawn_actor(bp, offset_transform(ego_tf, forward=self.gap))
        self.lead.apply_control(carla.VehicleControl(hand_brake=True))
        return [self.lead]


class LeadBraking(Scenario):
    name = "lead_braking"
    title = "Car-to-car, lead brakes hard (50 km/h, 15 m gap)"
    ego_speed = 50 / 3.6
    gap = 15.0
    brake_at = 3.0

    def setup(self, world, bp_lib, ego_tf):
        self.world = world
        bp = bp_lib.find("vehicle.audi.a2")
        self.lead_tf = offset_transform(ego_tf, forward=self.gap + 4.5)
        self.lead = world.spawn_actor(bp, self.lead_tf)
        self.driver = LaneFollower(world, self.lead, self.ego_speed)
        return [self.lead]

    def start(self, ego_tf):
        set_forward_speed(self.lead, self.lead_tf, self.ego_speed)

    def tick(self, t, ego):
        if t < self.brake_at:
            # Hold the lead's speed exactly (like a test-track target robot): with its
            # own throttle, gear shifts make it slow down abruptly before brake_at.
            ctrl = self.driver.control()
            self.lead.apply_control(carla.VehicleControl(throttle=0.0, steer=ctrl.steer))
            set_forward_speed(self.lead, self.lead.get_transform(), self.ego_speed)
        else:
            ctrl = self.driver.control()
            self.lead.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0,
                                                         steer=ctrl.steer))


class PedestrianCrossing(Scenario):
    name = "pedestrian"
    title = "Pedestrian steps out from the right (40 km/h)"
    ego_speed = 40 / 3.6
    distance = 70.0
    lateral = 4.5
    walk_speed = 1.4

    def setup(self, world, bp_lib, ego_tf):
        bps = bp_lib.filter("walker.pedestrian.*")
        bp = bps[0]
        if bp.has_attribute("is_invincible"):
            bp.set_attribute("is_invincible", "false")
        self.walker_tf = offset_transform(ego_tf, forward=self.distance,
                                          right=self.lateral, z=0.5)
        self.walker = world.spawn_actor(bp, self.walker_tf)
        self.walking = False
        # walk toward the lane (negative right vector)
        r = ego_tf.get_right_vector()
        self.direction = carla.Vector3D(-r.x, -r.y, 0.0)
        return [self.walker]

    def tick(self, t, ego):
        if not self.walking:
            rel_x, _ = to_ego_frame(ego.get_transform(), self.walker.get_location())
            # start so that, without braking, the car arrives as the pedestrian is mid-lane
            t_cross = self.lateral / self.walk_speed
            if rel_x <= self.ego_speed * t_cross + 2.0:
                self.walking = True
        if self.walking:
            self.walker.apply_control(carla.WalkerControl(direction=self.direction,
                                                          speed=self.walk_speed))


SCENARIOS = {s.name: s for s in (LeadStopped, LeadBraking, PedestrianCrossing)}
