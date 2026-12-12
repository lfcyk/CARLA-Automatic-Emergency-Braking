"""Ego-frame geometry helpers (pure Python)."""
import math


def in_path(rel_x, rel_y, rel_vy, closing_speed, ego_half_width, obj_half_width,
            margin=0.3, horizon=4.0):
    """Is an object ahead (rel_x>0) inside, or about to enter, the ego corridor?

    rel_y / rel_vy are lateral position / velocity relative to the ego. The object's
    lateral position is predicted to the moment the ego reaches it (capped at horizon),
    so a pedestrian walking into the lane is caught before it is in front of the car.
    """
    if rel_x <= 0:
        return False
    half = ego_half_width + obj_half_width + margin
    t_reach = rel_x / closing_speed if closing_speed > 0.1 else horizon
    t_reach = min(t_reach, horizon)
    y_pred = rel_y + rel_vy * t_reach
    lo, hi = min(rel_y, y_pred), max(rel_y, y_pred)
    return lo <= half and hi >= -half


def pure_pursuit_steer(rel_x, rel_y, wheelbase=2.9, max_steer_rad=math.radians(70)):
    """Steering command (-1..1) to reach a target point given in the ego frame."""
    ld = math.hypot(rel_x, rel_y)
    if ld < 1e-3:
        return 0.0
    alpha = math.atan2(rel_y, rel_x)
    delta = math.atan2(2.0 * wheelbase * math.sin(alpha), ld)
    return max(-1.0, min(1.0, delta / max_steer_rad))
