"""
Central project configuration, read by main_statemachine.py, the plotters and the benchmark.

Paths: relative names are taken inside 'output_dir', absolute ones are used as they are
('~' is expanded, missing folders are created).
"""

import json
import os

PROJECT_ROOT = os.path.dirname(os.path.abspath(__file__))

CONFIG = {
    # ------------------------------------------------------------------
    # Camera (pinhole, copied into the Gazebo model by sync_camera_fov.py)
    # ------------------------------------------------------------------
    'fov_half_angle_h_deg': 43.5,   # horizontal half-angle (axis to side face)
    'fov_half_angle_v_deg': 29.0,   # vertical half-angle (axis to top/bottom face)
    'fov_max_range': 10.0,          # m, far plane
    'camera_yaw_deg': 45.0,         # mounting yaw w.r.t. the drone x axis (between arm 1 and arm 2)
    'camera_gimbal': False,         # False = rigid on the body (as in Gazebo), True = yaw only

    # ------------------------------------------------------------------
    # Tracking controller: v = v_leader + kp·(target − p)
    # ------------------------------------------------------------------
    'tracking_kp_xy': 0.3,
    'tracking_kp_z': 0.6,
    'tracking_kp_angle': 1.5,       # 1/s, yaw gain (steady lag ≈ bearing rate / kp_angle)
    # m, horizontal distance behind the leader. Closer = less margin when the leader brakes
    # and larger elevation angle for the same height difference (dz <= d·tan(fov_half_angle_v_deg))
    'tracking_follow_distance': 3.0,
    # rigid camera: 1° of tilt moves the leader by 1° in the image. Tracking acceleration
    # a = g·tan(tilt) (20° ≈ 3.6 m/s²), used by the rate limiter and as the maneuver limit
    # per axis in TRACKING. Keep tilt + leader elevation below tracking_vprio_start_deg
    'tracking_max_tilt_deg': 20.0,
    # beyond this |yaw error| the xy correction fades out, zero at the FOV edge
    'tracking_yaw_priority_start_deg': 25.0,
    # beyond this vertical angle the approach fades out, zero at the FOV edge
    'tracking_vprio_start_deg': 23.0,
    # s, chase on the extrapolated position before SEARCHING (error ½·a·t² stays in the FOV)
    'out_of_fov_timeout': 1.5,

    # ------------------------------------------------------------------
    # IDLE and EXPLORING
    # ------------------------------------------------------------------
    'idle_timeout': 5.0,            # s in IDLE without the leader -> EXPLORING
    'explore_bounds': ((-10.0, 10.0), (-10.0, 10.0), (5.0, 15.0)),   # (x, y, z) volume, m
    'explore_ring_clearance': 1.0,  # m, ring radius beyond the volume corners
    'explore_top_clearance': 1.0,   # m, below the volume ceiling
    # m/s on the ring (r ≈ 15 m): v²/r must stay well below follower_max_acc
    # (10 m/s -> 6.6 m/s² makes the maneuver planner fail)
    'exploring_velocity': 7.0,
    'exploring_yaw_rate': 2.0,      # rad/s, max yaw rate to look at the ring center
    'exploring_acc_max': 1.5,       # m/s², connector segment to the ring

    # ------------------------------------------------------------------
    # SEARCHING: recovery on the predicted leader position, then global scan
    # ------------------------------------------------------------------
    'search_T_rec': 0.2,            # s, minimum recovery duration and prediction horizon
    'search_approach_dist': 5.0,    # m, horizontal distance from the predicted leader
    'search_z_min': 5.5,            # m, altitude limits during recovery
    'search_z_max': 15.0,
    'search_home': (0.0, 0.0, 5.0), # scan: go home, climb while spinning, descend while spinning
    'search_delta_z_global': 3.0,   # m, scan climb
    'search_v_scan': 5.0,           # m/s, peak vertical velocity of the scan
    'search_omega_scan': 2.0,       # rad/s, spin during the scan
    'search_t_hold': 1.0,           # s, each hover
    'search_a_max': 1.5,            # m/s², peak acceleration of the search segments
    'search_yaw_acc_max': 2.0,      # rad/s², peak yaw acceleration during recovery

    # ------------------------------------------------------------------
    # Drone limits and low-level control (nhfc, same gains for both drones)
    # ------------------------------------------------------------------
    # Kp position, Kv velocity, Kq attitude (z = yaw), Kw angular velocity, Ki integral.
    # Yaw gains are low on purpose: 1.0/1.4 took motor margin away from translation
    'nhfc_gains': {
        'Kpxy': 5, 'Kpz': 5, 'Kqxy': 4, 'Kqz': 0.1,
        'Kvxy': 6, 'Kvz': 6, 'Kwxy': 1, 'Kwz': 0.1,
        'Kixy': 0, 'Kiz': 0,
    },
    # follower: fixed in every test, tracking uses only part of it (tracking_max_tilt_deg)
    'follower_max_velocity': 15.0,  # m/s, should be ≳ 1.3·leader peak velocity
    'follower_max_acc': 6.0,        # m/s² (≈ 31° of tilt)
    # leader: its aggressiveness on the random waypoints (benchmark variables).
    # 5 m/s, 1.5 m/s² = benchmark level 1: leader always in the FOV (3 seeds out of 3)
    'leader_max_velocity': 5.0,     # m/s
    'leader_max_acc': 1.5,          # m/s²
    # both drones, about half of the yaw torque at hover (ArduPilot 'medium' ≈ 3 rad/s)
    'max_yaw_rate': 3.0,            # rad/s
    'max_yaw_acc': 4.0,             # rad/s²
    # maneuver planning volume (room for the straight line at 10 m/s)
    'maneuver_bounds': {
        'xmin': -200, 'xmax': 200,
        'ymin': -200, 'ymax': 200,
        'zmin': 0,   'zmax': 50,
        'yawmin': -3.14, 'yawmax': 3.14,
    },

    # ------------------------------------------------------------------
    # Drones in OptiTrack and follower spawn in Gazebo
    # ------------------------------------------------------------------
    'leader_body': 'QR4_leading',
    'follower_body': 'QR4_following',
    # applied by sync_camera_fov.py when quad_simulation.sh starts (restart the simulation to change it):
    #   'near' = leader in the FOV at spawn (tests tracking), 'far' = out of view (tests exploring)
    'follower_spawn_mode': 'near',
    'follower_spawn_near_xy': (-4.0, 0.0),   # tracking_follow_distance behind the leader
    'follower_spawn_far_xy': (20.0, 5.0),

    # ------------------------------------------------------------------
    # Takeoff
    # ------------------------------------------------------------------
    'leader_start_pos': (-1.0, 0.0, 5.0),   # m
    'leader_start_yaw': 0.0,                # rad
    'follower_takeoff_z': 5.0,              # m, vertical takeoff above the spawn
    'leader_takeoff_tol': 0.15,             # m, "arrived" for takeoff and last random waypoint
    'leader_takeoff_timeout': 5.0,          # s, then the run starts anyway
    'leader_takeoff_hold': 1.0,             # s, hover before the trajectory

    # ------------------------------------------------------------------
    # Leader trajectory
    # ------------------------------------------------------------------
    #   'random'  random waypoints, stop at each one     'otto'    figure-8 (traj_A/B/H)
    #   'line'    straight line along +x                 'circle'  circle tangent to +x
    #   'vstep'   climb by vstep_dz and back down        'hover'   still for hover_time
    #   'slalom'  forward along +x, sine along y         'shuttle' back and forth along x
    'leader_trajectory': 'random',
    'leader_speed': 5.0,            # m/s, cruise speed (not used by 'random')
    'leader_traj_acc': 2.0,         # m/s², start/stop ramps of the parametric trajectories

    'random_traj_points': 20,       # waypoints (+ a final one at rest)
    'random_traj_z_range': (5.0, 10.0),
    'random_traj_xy_range': 30.0,   # m, x and y in [-range, +range]
    'random_seed': 1,               # same seed = same waypoints
    'leader_stall_time': 15.0,      # s, leader still before the last waypoint -> end of the run

    'traj_A': 5.0,                  # m, figure-8 amplitude along y
    'traj_B': 5.0,                  # m, figure-8 amplitude along x (semi-axis B/2)
    'traj_H': 5.0,                  # m, figure-8 max altitude above the start
    'line_length': 150.0,           # m, ramps included
    'circle_radius': 10.0,          # m
    'circle_laps': 2.0,
    'vstep_dz': 2.0,                # m
    'vstep_hold': 4.0,              # s, hover before, between and after the moves
    'hover_time': 15.0,             # s
    'slalom_length': 120.0,         # m
    'slalom_amplitude': 4.0,        # m
    'slalom_lat_acc': 3.0,          # m/s², peak lateral acceleration
    'shuttle_length': 30.0,         # m, each leg
    'shuttle_laps': 2,              # out-and-back legs

    # ------------------------------------------------------------------
    # Main loop
    # ------------------------------------------------------------------
    'control_loop_period': 0.05,    # s (20 Hz)
    'traj_tail_time': 5.0,          # s, the loop keeps running after the trajectory ends
    'log_level': 'INFO',            # DEBUG, INFO, WARNING, ERROR

    # ------------------------------------------------------------------
    # Output files (relative to output_dir)
    # ------------------------------------------------------------------
    'output_dir': os.path.join(PROJECT_ROOT, 'graphics'),
    'pom_leader_log': 'log/pom.log',
    'pom_follower_log': 'log/pom_f.log',    # GenoM accepts paths of at most 64 characters
    'velocity_log': 'log/velocity_log.txt',
    'plot_real_trajectory': 'plot/real_pos.png',
    'plot_velocity': 'plot/velocity_comparison.png',
    'plot_tracking': 'plot/tracking_analysis.png',
    'genom_log_dir': '/tmp',        # internal logs of the GenoM3 components
}


# Benchmark: the JSON file named by DRONE_CHASE_OVERRIDES replaces some values
# (written by benchmark/run_benchmark.py; JSON lists replace tuples)
if os.environ.get('DRONE_CHASE_OVERRIDES'):
    with open(os.environ['DRONE_CHASE_OVERRIDES']) as _f:
        CONFIG.update(json.load(_f))


def resolve_output(path):
    """Absolute path of `path` (relative = inside output_dir); creates the folder."""
    p = os.path.expanduser(str(path))
    if not os.path.isabs(p):
        p = os.path.join(os.path.expanduser(CONFIG['output_dir']), p)
    os.makedirs(os.path.dirname(p), exist_ok=True)
    return p


def config_path(key):
    """Absolute path of the file given by CONFIG[key]."""
    return resolve_output(CONFIG[key])


def genom_log_path(filename):
    """Path of an internal GenoM3 log inside 'genom_log_dir'."""
    d = os.path.expanduser(CONFIG['genom_log_dir'])
    os.makedirs(d, exist_ok=True)
    return os.path.join(d, filename)
