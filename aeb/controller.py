"""AEB decision logic. Pure Python (no CARLA import) so it can be unit tested."""
from dataclasses import dataclass
from enum import IntEnum
import math


class Stage(IntEnum):
    NONE = 0
    WARNING = 1
    PARTIAL = 2
    FULL = 3
    HOLD = 4  # vehicle stopped by AEB, keep the brake applied


@dataclass
class AEBConfig:
    ttc_warning: float = 2.6      # s, driver warning
    ttc_partial: float = 1.6      # s, partial braking
    ttc_full: float = 1.0         # s, full braking
    partial_brake: float = 0.4    # brake pedal 0..1 during partial stage
    max_decel: float = 8.0        # m/s^2, rough full-brake capability of the car
    decel_full_ratio: float = 0.6 # full brake if required decel > ratio * max_decel
    min_gap: float = 1.5          # m, always full brake below this gap while closing
    min_closing: float = 0.3      # m/s, below this the gap is not shrinking
    stop_speed: float = 0.3       # m/s, considered stopped
    dt: float = 0.05              # s, control period (for lead deceleration estimate)


@dataclass
class AEBOutput:
    stage: Stage
    brake: float
    ttc: float
    required_decel: float


def compute_ttc(gap: float, closing_speed: float, min_closing: float = 0.3) -> float:
    """Time to collision in seconds. inf if the gap is not shrinking."""
    if gap is None or closing_speed is None or closing_speed <= min_closing:
        return math.inf
    return max(gap, 0.0) / closing_speed


def required_decel(gap: float, closing_speed: float, ego_speed: float = None,
                   lead_decel: float = 0.0) -> float:
    """Constant ego deceleration needed to avoid contact.

    Without lead braking this cancels the closing speed within the gap. If the lead
    is braking (lead_decel > 0, m/s^2) it also checks stopping behind the lead's
    stopping point, which plain TTC misses when a lead car brakes hard.
    """
    if gap is None or closing_speed is None:
        return 0.0
    a = closing_speed ** 2 / (2.0 * max(gap, 0.1)) if closing_speed > 0 else 0.0
    if ego_speed is not None and lead_decel > 0.5:
        lead_speed = max(ego_speed - closing_speed, 0.0)
        lead_stop = lead_speed ** 2 / (2.0 * lead_decel)
        a = max(a, ego_speed ** 2 / (2.0 * max(gap + lead_stop, 0.1)))
    return a


class AEBController:
    def __init__(self, config: AEBConfig = None):
        self.cfg = config or AEBConfig()
        self._braking = False
        self._full = False   # full braking latches until the car stops
        self._hold = False
        self._prev = None        # (gap, lead_speed) from the last step
        self._lead_decel = 0.0

    def reset(self):
        self.__init__(self.cfg)

    def _update_lead_decel(self, ego_speed, gap, closing_speed):
        if gap is None or closing_speed is None:
            self._prev, self._lead_decel = None, 0.0
            return
        lead_speed = ego_speed - closing_speed
        if self._prev is not None and abs(gap - self._prev[0]) < 3.0:
            a = (self._prev[1] - lead_speed) / self.cfg.dt
            self._lead_decel = 0.5 * self._lead_decel + 0.5 * a
        else:
            self._lead_decel = 0.0
        self._prev = (gap, lead_speed)

    def step(self, ego_speed: float, gap: float, closing_speed: float) -> AEBOutput:
        """ego_speed m/s, gap m (bumper to bumper, None if no obstacle), closing_speed m/s."""
        c = self.cfg
        ttc = compute_ttc(gap, closing_speed, c.min_closing)
        self._update_lead_decel(ego_speed, gap, closing_speed)
        a_req = required_decel(gap, closing_speed, ego_speed, self._lead_decel)

        if self._hold or (self._braking and ego_speed < c.stop_speed):
            self._hold = True
            return AEBOutput(Stage.HOLD, 1.0, ttc, a_req)

        closing = closing_speed is not None and closing_speed > c.min_closing
        if gap is not None and ego_speed > c.stop_speed and a_req > c.decel_full_ratio * c.max_decel:
            closing = True  # lead is braking hard enough that we must brake now
        if self._full or (closing and (ttc < c.ttc_full or a_req > c.decel_full_ratio * c.max_decel
                        or gap < c.min_gap)):
            stage, brake = Stage.FULL, 1.0
            self._full = True
        elif closing and ttc < c.ttc_partial or (self._braking and ttc < c.ttc_warning):
            stage, brake = Stage.PARTIAL, c.partial_brake
        elif closing and ttc < c.ttc_warning:
            stage, brake = Stage.WARNING, 0.0
        else:
            stage, brake = Stage.NONE, 0.0

        self._braking = brake > 0.0
        return AEBOutput(stage, brake, ttc, a_req)
