"""
Leader trajectories.

Random waypoints: queued once in maneuver, which flies them at its limits.
Parametric (figure-8, hover, straight line, circle, vertical step, slalom, shuttle): the whole
trajectory is sampled once, then update_trajectory() sends one velocity + acceleration
setpoint per tick to maneuver. Every move uses a smooth ramp (velocity profile 3u² − 2u³)
whose peak acceleration is `acc`.
"""

import random

import numpy as np


def random_trajectory(maneuver, n_points, start, v_max, a_max, z_range, xy_range, seed):
    """
    Queues in maneuver n_points random waypoints plus a final point, all with altitude
    in z_range. Every waypoint has duration 0 and zero velocity: the leader flies each
    segment as fast as its maneuver limits allow (v_max, a_max) and stops on every waypoint.
    The same seed gives the same waypoints.
    Returns (estimated duration [s], final point).
    """
    rng = random.Random(seed)
    z_min, z_max = z_range
    pts = [np.asarray(start, dtype=float)]
    for _ in range(n_points):
        pts.append(np.array([rng.uniform(-xy_range, xy_range),
                             rng.uniform(-xy_range, xy_range),
                             rng.uniform(z_min, z_max)]))
    pts.append(np.array([rng.uniform(-xy_range, xy_range),
                         rng.uniform(-xy_range, xy_range), z_min]))

    total = 0.0
    for i in range(1, len(pts)):
        maneuver.waypoint({
            'x': pts[i][0], 'y': pts[i][1], 'z': pts[i][2], 'yaw': 0,
            'duration': 0,
            'vx': 0, 'vy': 0, 'vz': 0, 'wz': 0,
            'ax': 0, 'ay': 0, 'az': 0
        })
        # estimate with a trapezoidal profile (maneuver is smoother, so a bit slower)
        d = np.linalg.norm(pts[i] - pts[i - 1])
        total += d / v_max + v_max / a_max if d > v_max**2 / a_max else 2 * np.sqrt(d / a_max)
    return total, pts[-1]


def _time_law(length, speed, acc, period):
    """Arc length s(t), ṡ, s̈ to travel `length` m: smooth ramp up, cruise at `speed`,
    smooth ramp down. Peak acceleration of the ramps = acc. Shorter paths use a lower speed."""
    # the ramp lasts T_r = 1.5·v/a and covers v·T_r/2 metres
    speed = min(speed, np.sqrt(length * acc / 1.5))
    t_ramp = 1.5 * speed / acc
    t_cruise = (length - speed * t_ramp) / speed
    T = 2 * t_ramp + t_cruise
    t = np.arange(int(np.ceil(T / period)) + 1) * period

    s, sd, sdd = np.empty_like(t), np.empty_like(t), np.empty_like(t)
    for i, ti in enumerate(t):
        if ti < t_ramp:                                   # ramp up
            u = ti / t_ramp
            s[i] = speed * t_ramp * (u**3 - 0.5 * u**4)
            sd[i] = speed * (3 * u**2 - 2 * u**3)
            sdd[i] = speed * (6 * u - 6 * u**2) / t_ramp
        elif ti < t_ramp + t_cruise:                      # cruise
            s[i] = 0.5 * speed * t_ramp + speed * (ti - t_ramp)
            sd[i], sdd[i] = speed, 0.0
        else:                                             # ramp down (mirror of the ramp up)
            u = min((T - ti) / t_ramp, 1.0) if ti < T else 0.0
            s[i] = length - speed * t_ramp * (u**3 - 0.5 * u**4)
            sd[i] = speed * (3 * u**2 - 2 * u**3)
            sdd[i] = -speed * (6 * u - 6 * u**2) / t_ramp
    return s, sd, sdd


def _segment(p_a, p_b, speed, acc, period):
    """Straight move from p_a to p_b, starting and ending at rest."""
    p_a, p_b = np.asarray(p_a, float), np.asarray(p_b, float)
    d = p_b - p_a
    u = d / np.linalg.norm(d)
    s, sd, sdd = _time_law(np.linalg.norm(d), speed, acc, period)
    return p_a + np.outer(s, u), np.outer(sd, u), np.outer(sdd, u)


def _hold(p, duration, period):
    """Hover on p for `duration` s."""
    n = int(round(duration / period))
    return np.tile(np.asarray(p, float), (n, 1)), np.zeros((n, 3)), np.zeros((n, 3))


def _circle(p0, radius, laps, speed, acc, period):
    """Circle in the horizontal plane through p0, tangent to +x at p0 (center at p0 + R·ŷ),
    travelled counter-clockwise."""
    s, sd, sdd = _time_law(2 * np.pi * radius * laps, speed, acc, period)
    th = s / radius - np.pi / 2                   # angle of the point seen from the center
    c, sn = np.cos(th), np.sin(th)
    center = np.asarray(p0, float) + np.array([0.0, radius, 0.0])
    pos = center + radius * np.column_stack([c, sn, np.zeros_like(th)])
    tangent = np.column_stack([-sn, c, np.zeros_like(th)])
    normal = -np.column_stack([c, sn, np.zeros_like(th)])     # towards the center
    vel = tangent * sd[:, None]
    acc_v = tangent * sdd[:, None] + normal * (sd**2 / radius)[:, None]
    return pos, vel, acc_v


def _slalom(p0, length, speed, acc, amplitude, lat_acc, period):
    """Forward along +x (smooth ramps, cruise at speed), sine along y of the given amplitude:
    y = A·sin(k·s) with k chosen so that the peak lateral acceleration at cruise is lat_acc."""
    s, sd, sdd = _time_law(length, speed, acc, period)
    k = np.sqrt(lat_acc / amplitude) / speed          # A·(k·v)² = lat_acc
    sin, cos = np.sin(k * s), np.cos(k * s)
    zero = np.zeros_like(s)
    pos = np.asarray(p0, float) + np.column_stack([s, amplitude * sin, zero])
    vel = np.column_stack([sd, amplitude * k * cos * sd, zero])
    acc_v = np.column_stack([sdd, -amplitude * k**2 * sin * sd**2 + amplitude * k * cos * sdd, zero])
    return pos, vel, acc_v


def _otto_path(u, A, B, H):
    """Figure-8 point and its first two derivatives w.r.t. the parameter u in [0, 1] (3 x N)."""
    c1, c2 = 2 * np.pi, 4 * np.pi
    f = np.array([(B / 2) * np.sin(c2 * u),
                  -A * np.cos(c1 * u),
                  16 * H * u**2 * (1 - u)**2])
    df = np.array([(B / 2) * c2 * np.cos(c2 * u),
                   A * c1 * np.sin(c1 * u),
                   32 * H * u * (1 - u) * (1 - 2 * u)])
    ddf = np.array([-(B / 2) * c2**2 * np.sin(c2 * u),
                    A * c1**2 * np.cos(c1 * u),
                    32 * H * (1 - 6 * u + 6 * u**2)])
    return f, df, ddf


def _otto(p0, A, B, H, speed, acc, period):
    """Figure-8 starting at p0: A amplitude along y, B along x (semi-axis B/2), H max altitude
    above p0. Travelled along the arc length with the same ramp/cruise/ramp law as the others."""
    # arc-length table: the speed along the path is the one of _time_law, also on the curves
    u_grid = np.linspace(0.0, 1.0, 20_001)
    _, df_grid, _ = _otto_path(u_grid, A, B, H)
    seg = np.linalg.norm(df_grid, axis=0)
    arc = np.concatenate(([0.0], np.cumsum(0.5 * (seg[1:] + seg[:-1]) * np.diff(u_grid))))

    s, sd, sdd = _time_law(arc[-1], speed, acc, period)
    u = np.interp(s, arc, u_grid)
    f, df, ddf = _otto_path(u, A, B, H)

    # chain rule from arc length to u: u' = s'/|f'|, u'' = s''/|f'| − s'²·(f'·f'')/|f'|⁴
    n = np.linalg.norm(df, axis=0)
    ud = sd / n
    udd = sdd / n - sd**2 * np.sum(df * ddf, axis=0) / n**4

    f0, _, _ = _otto_path(0.0, A, B, H)
    pos = f + (np.asarray(p0, float) - f0)[:, None]
    vel = df * ud
    acc_v = ddf * ud**2 + df * udd
    return pos.T, vel.T, acc_v.T


class SampledTrajectory:
    """Sampled trajectory sent to maneuver one tick at a time."""

    def __init__(self, parts, period):
        self.period = period
        self._pos = np.vstack([p[0] for p in parts]).T     # 3 x N
        self._vel = np.vstack([p[1] for p in parts]).T
        self._acc = np.vstack([p[2] for p in parts]).T
        self.n_steps = self._pos.shape[1] - 1
        self.duration = self.n_steps * period
        self._step = 0
        self._stop_sent = False

    @property
    def is_complete(self):
        return self._step > self.n_steps

    @property
    def peak_speed(self):
        return float(np.linalg.norm(self._vel, axis=0).max())

    @property
    def peak_acc(self):
        return float(np.linalg.norm(self._acc, axis=0).max())

    def update_trajectory(self, target_maneuver):
        """Sends ONE setpoint (velocity + acceleration) and advances by one tick."""
        if self.is_complete:
            if not self._stop_sent:
                target_maneuver.velocity(0, 0, 0, 0, 0, 0, 0, 0)
                self._stop_sent = True
            return False
        v, a = self._vel[:, self._step], self._acc[:, self._step]
        target_maneuver.velocity(v[0], v[1], v[2], 0, a[0], a[1], a[2], 0)
        self._step += 1
        return True


def build_leader_trajectory(kind, p0, period, cfg):
    """SampledTrajectory for kind in ('otto', 'hover', 'line', 'circle', 'vstep', 'slalom',
    'shuttle'), starting at rest on p0."""
    p0 = np.asarray(p0, float)
    v, a = cfg['leader_speed'], cfg['leader_traj_acc']
    if kind == 'otto':
        parts = [_otto(p0, cfg['traj_A'], cfg['traj_B'], cfg['traj_H'], v, a, period)]
    elif kind == 'hover':
        parts = [_hold(p0, cfg['hover_time'], period)]
    elif kind == 'line':
        parts = [_segment(p0, p0 + [cfg['line_length'], 0.0, 0.0], v, a, period)]
    elif kind == 'circle':
        parts = [_circle(p0, cfg['circle_radius'], cfg['circle_laps'], v, a, period)]
    elif kind == 'vstep':
        top = p0 + [0.0, 0.0, cfg['vstep_dz']]
        hold = cfg['vstep_hold']
        parts = [_hold(p0, hold, period), _segment(p0, top, v, a, period),
                 _hold(top, hold, period), _segment(top, p0, v, a, period),
                 _hold(p0, hold, period)]
    elif kind == 'slalom':
        parts = [_slalom(p0, cfg['slalom_length'], v, a, cfg['slalom_amplitude'],
                         cfg['slalom_lat_acc'], period)]
    elif kind == 'shuttle':
        # back and forth along x, stopping at each end: accelerations along the line of sight
        end = p0 + [cfg['shuttle_length'], 0.0, 0.0]
        parts = [_segment(p0, end, v, a, period), _segment(end, p0, v, a, period)] * cfg['shuttle_laps']
    else:
        raise ValueError(f"unknown leader trajectory {kind!r}")
    return SampledTrajectory(parts, period)
