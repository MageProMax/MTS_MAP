"""Independent of ROS: consistency of fixed world->map alignment and live pose."""
import math
import statistics


class StationaryCalibration:
    """Freeze only after a continuous stable window, never fit through a drift."""

    def __init__(self, min_samples=10, duration_s=15., max_spread_m=.08,
                 max_yaw_rad=math.radians(2), max_gap_s=1.5):
        if (not 3 <= min_samples <= 1000 or
            not all(math.isfinite(v) and v > 0 for v in
                    (duration_s, max_spread_m, max_yaw_rad, max_gap_s))):
            raise ValueError('invalid stationary calibration bounds')
        self.min_samples = min_samples
        self.duration_s = duration_s
        self.max_spread_m = max_spread_m
        self.max_yaw_rad = max_yaw_rad
        self.max_gap_s = max_gap_s
        self.samples = []

    def clear(self):
        self.samples.clear()

    def observe(self, stamp, transform):
        if not all(math.isfinite(v) for v in (stamp, *transform)):
            self.clear()
            raise ValueError('non-finite calibration sample')
        if self.samples and (stamp <= self.samples[-1][0] or
                             stamp - self.samples[-1][0] > self.max_gap_s):
            self.clear()
        self.samples.append((stamp, *transform))
        # Keep one sample at/before the window boundary to prove its duration.
        while len(self.samples) > 1 and self.samples[1][0] <= stamp-self.duration_s:
            self.samples.pop(0)
        self.samples = self.samples[-1000:]
        span = stamp-self.samples[0][0]
        tx = statistics.median(p[1] for p in self.samples)
        ty = statistics.median(p[2] for p in self.samples)
        yaw = math.atan2(sum(math.sin(p[3]) for p in self.samples),
                         sum(math.cos(p[3]) for p in self.samples))
        spread = max(math.hypot(p[1]-tx, p[2]-ty) for p in self.samples)
        angular_spread = max(abs(math.atan2(math.sin(p[3]-yaw), math.cos(p[3]-yaw)))
                             for p in self.samples)
        quality = dict(sample_count=len(self.samples), stationary_duration_s=span,
                       max_translation_deviation_m=spread,
                       max_yaw_deviation_rad=angular_spread)
        if len(self.samples) < self.min_samples or span+1e-9 < self.duration_s:
            reason = 'collecting continuous stationary localization window'
        elif spread > self.max_spread_m or angular_spread > self.max_yaw_rad:
            reason = 'localization still settling; calibration window unstable'
        else:
            return (tx, ty, yaw), dict(valid=True, **quality)
        return None, dict(valid=False, reason=reason, **quality,
                          required_duration_s=self.duration_s,
                          allowed_translation_deviation_m=self.max_spread_m,
                          allowed_yaw_deviation_rad=self.max_yaw_rad)


def consistency(transform, world_pose, map_pose, max_position=.5, max_yaw=math.radians(10)):
    tx,ty,angle=transform;wx,wy,wa=world_pose;mx,my,ma=map_pose
    if not all(math.isfinite(v) for v in (*transform,*world_pose,*map_pose)):
        raise ValueError('non-finite alignment pose')
    ex=tx+math.cos(angle)*wx-math.sin(angle)*wy
    ey=ty+math.sin(angle)*wx+math.cos(angle)*wy
    distance=math.hypot(ex-mx,ey-my)
    angle_error=abs(math.atan2(math.sin(wa+angle-ma),math.cos(wa+angle-ma)))
    return dict(valid=distance<=max_position and angle_error<=max_yaw,
                position_residual_m=distance,yaw_residual_rad=angle_error,
                method='live robot pose consistency; not independent landmark accuracy')
