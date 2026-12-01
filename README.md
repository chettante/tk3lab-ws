# Drone Chase — vision-only interception of a quadrotor

A chaser quadrotor (the **follower**) has to find, catch up with and keep in view a second quadrotor
(the **leader**) that flies a trajectory the follower does not know. The only information the follower
gets about the leader comes from a **simulated on-board camera**: if the leader is not inside the
camera field of view, the follower is blind.

Everything runs in a Gazebo simulation on top of the [telekyb3](https://git.openrobots.org/projects/telekyb3)
/ GenoM3 framework, driven by a single Python process through `python-genomix`.

The code lives in [`src/final_project/`](src/final_project). The other folders of the repository
(`src/01-intro`, `src/02c-model`, …) are earlier lab exercises of the course.

---

## How it works

### Architecture

![Component architecture](docs/architecture.png)

Each drone has its own `rotorcraft → pom → nhfc → maneuver` chain; `optitrack` is shared.
Python only **sends commands to `maneuver`** and **reads poses from `optitrack`**; all the other data
flows directly between the GenoM3 components.

### The leader

The leader flies one of these trajectories, chosen with `leader_trajectory` in `config.py`:

- **random waypoints** — a sequence of random points (fixed by `random_seed`), queued once in the
  leader's planner at the start of the run; the leader flies each segment at its maneuver limits
  and stops on every waypoint;
- **figure-8** — a 3D lemniscate, pre-computed with an arc-length time law (smooth start, then
  constant cruise speed) and streamed to the planner sample by sample;
- **hover, straight line, circle, vertical step, slalom, shuttle** — simple trajectories used by the benchmark,
  streamed the same way.

### The simulated camera

![Simulated camera](docs/camera_fov.png)

The camera is a pinhole **FOV pyramid** rigidly mounted on the follower (with a yaw offset w.r.t. the
drone x axis). At every cycle the leader's ground-truth position is transformed into the camera
frame; it counts as *seen* only if it lies inside the pyramid (depth range + horizontal and vertical
half-angles). Because the camera is rigid, roll and pitch of the follower move the leader in the
image just like on a real drone. The same parameters are copied into the Gazebo model, so the
rendered camera matches the one used by the controller.

The leader's velocity is estimated by numerical differentiation of the camera measurements
(transformed back to world frame). When the leader re-enters the FOV the differentiation restarts
from the new position, but the last estimate is kept as feedforward until the next sample.

### The state machine

![Follower state machine](docs/state_machine.png)

| State | What the follower does |
|---|---|
| **IDLE** | Hovers and watches. Leader in view → TRACKING; nothing for a while → EXPLORING. |
| **EXPLORING** | Flies to a ring around the expected flight volume and circles it while climbing and descending, camera pointed at the centre. |
| **TRACKING** | Keeps the leader centred in the image (details below). If the leader leaves the FOV it keeps chasing the *predicted* position for a short grace period, then switches to SEARCHING. |
| **SEARCHING** | Plans a manoeuvre from the last estimate: a fast **recovery** towards where the leader should be now (turning to put it in the centre of the image), then a **global scan** (go home, climb and descend while spinning). |

All search and exploration segments use a 5th-order smoothstep time law whose duration is computed
from the velocity and acceleration limits, so every reference sent to the planner is feasible by
construction.

![SEARCHING manoeuvre](docs/searching.png)

![EXPLORING ring](docs/exploring.png)

### The tracking controller

At every control cycle the follower receives a world-frame velocity and a yaw rate:

![Tracking command](docs/tracking_command.png)

- **Position:** P control towards a point at a fixed horizontal distance *behind* the leader along
  the line of sight, at the leader's altitude, **plus full feedforward** of the estimated leader
  velocity.
- **Yaw:** P on the bearing error plus feedforward of the bearing rate, so the optical axis follows
  the leader instead of lagging behind.
- **Priorities:** when the leader drifts towards the side of the image, the horizontal correction
  is faded out and the drone turns first; when it drifts towards the top/bottom edge, the approach
  is faded out and only the altitude correction remains.
- **Tilt budget:** with a rigid camera every degree of tilt shifts the leader by one degree in the
  image, so the tracking acceleration is limited to `a = g·tan θ` (θ = 20°, about 3.6 m/s²). The
  command is rate-limited to `a`, and while in TRACKING the same value is also set as the
  acceleration limit of the follower's `maneuver` (per axis): otherwise `maneuver` would reach the
  commanded velocity with its full limit (6 m/s²) and the drone would tilt well beyond the budget.
  When the leader is lost the limit goes back to 6 m/s², so searching and exploring stay fast.
- **Bumpless transfer:** when entering TRACKING the rate limiter starts from the follower's
  *measured* velocity, so switching from exploring/searching causes no braking.

![Yaw and vertical priorities](docs/priorities.png)

### Code map

| Path | Role |
|---|---|
| `main_statemachine.py` | Entry point: setup, takeoff, leader trajectory, 20 Hz loop, shutdown |
| `config.py` | **All** parameters and output paths — nothing is hard-coded elsewhere |
| `components/functions.py` | GenoM3 connection, component setup / start / stop, random waypoints |
| `components/camera.py` | `FOVPyramid` (camera model) and `TrackingController` |
| `components/velocity_estimator.py` | Leader velocity by numerical differentiation |
| `components/Research.py` | Smoothstep primitives and the search manoeuvre planner |
| `components/trajectory_handler.py` | Figure-8 trajectory of the leader |
| `components/leader_trajectories.py` | Hover, line, circle and vertical-step trajectories of the leader |
| `components/optitrack_helper.py` | Reading poses from `optitrack` |
| `state_machine/` | State machine core and the four states |
| `simulation/quad_simulation.sh` | Starts all GenoM3 components and Gazebo |
| `simulation/sync_camera_fov.py` | Copies camera FOV and follower spawn from `config.py` into the Gazebo files |
| `graphics/` | Plot scripts (trajectory, tracking analysis, velocity estimate) |
| `benchmark/` | Benchmark scenarios, batch runner and analysis (see `benchmark/README.md`) |

---link

## Results

<!-- TODO: replace the placeholders with the final figures/videos -->

### Full chase (random leader, follower spawned far away)

> 📹 *Video / GIF of a full run in Gazebo: IDLE → EXPLORING → TRACKING → SEARCHING → TRACKING.*
>
> `![Full chase](docs/chase.gif)`

### Tracking quality

> 📈 *Output of `graphics/tracking_plotter.py`: leader–follower distance, yaw error, vertical angle
> in the camera, top view with the out-of-FOV intervals highlighted.*
>
> `![Tracking analysis](docs/tracking_analysis.png)`

### Velocity estimation

The leader velocity estimated by differentiating the camera measurements (dots) against the `pom` state estimate (line):

![Velocity estimate vs ground truth](docs/velocity_estimate.png)

### Search and recovery

> 🔍 *Top view of a run where the leader is lost and re-acquired, with the recovery point and the
> state timeline.*
>
> `![Search and recovery](docs/search_recovery.png)`

---

## Installation

### 1. telekyb3 lab environment

The project runs inside the **tk3lab Docker image** (Ubuntu 24.04) provided with the course, which
already contains telekyb3, the GenoM3 components (`rotorcraft`, `pom`, `nhfc`, `maneuver`,
`optitrack`, PocoLibs middleware), `python-genomix` and Gazebo Sim.

1. Install Docker (Docker Engine on Linux; Docker Desktop or Colima on Apple-silicon macOS).
2. Download the image `dimg-X.Y` and the release `r-Z.W` from the course share and place them in
   `~/tk3lab/docker-images/` and `~/tk3lab/releases/`.
3. Load the image:
   ```sh
   cd ~/tk3lab/releases/r-Z.W
   sh scripts/tk3lab-load ~/tk3lab/docker-images/dimg-X.Y/tk3lab-ionic-X.Y.tar.gz
   ```
4. Start the container, with or without the GPU (see below).
5. Open <http://127.0.0.1:6080> in a browser and click **Connect** to get the virtual desktop.

### 2. Running with or without the GPU

An NVIDIA GPU is **practically required** if you want to watch the follower camera in Gazebo's
**Image Display**. Without the GPU every camera frame is rendered on the CPU: the real time factor
(RTF) drops a lot and the simulation slows down to the point where the chase no longer works.
Without the Image Display the CPU version is enough to run the chase.

`quad_simulation.sh` detects by itself what the container offers and prints the choice at startup;
the same script works in both cases.

**Without GPU (CPU only)** — the course script, unchanged:
```sh
cd ~/tk3lab/releases/r-Z.W
sh scripts/tk3lab-run -g ionic -v X.Y
```
`quad_simulation.sh` prints `No usable Intel/NVIDIA GPU: starting Gazebo with the default renderer (CPU)`.

**With NVIDIA GPU** — same image and options as `tk3lab-run`, plus `--gpus all`. The host needs
the NVIDIA driver and the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
(check with `docker run --rm --gpus all ubuntu nvidia-smi`):
```sh
docker run --rm -it --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
    --shm-size=1024m -p 6080:80 --security-opt seccomp=unconfined -h telekyb3 \
    -e USER=$(id -un) -e HOST_UID=$(id -u) -e HOST_GID=$(id -g) -e ASK_PASSWORD=no \
    --mount type=bind,src=$HOME/tk3lab-ws,dst=/shared-workspace \
    --name tk3lab art/tk3lab:ionic-X.Y
```
`quad_simulation.sh` prints `NVIDIA GPU available without VirtualGL: headless server on the GPU, GUI on the CPU`:
the Gazebo server and the follower camera are rendered on the GPU (check with `nvidia-smi` on the
host: a `example.world` process appears among the GPU processes), while the Gazebo window is still
drawn on the CPU of the VNC desktop.

In both cases keep the terminal of the container open: the container is removed when it stops.

### 3. This repository

Inside the container, clone the repository as the persistent workspace `~/tk3lab-ws`
(the simulation script expects the Gazebo world at that path):

```sh
git clone https://github.com/chettante/tk3lab-ws.git ~/tk3lab-ws
```

Python dependencies besides `genomix`: `numpy` and `matplotlib`
(`pip install numpy matplotlib` if they are not already available).

---

## Usage

1. **Configure** the run in `src/final_project/config.py` (leader trajectory type and speed,
   follower spawn `near`/`far`, camera FOV, controller gains, …). Settings that affect Gazebo
   (camera, follower spawn) require restarting the simulation.

2. **Start the simulation** (terminal 1):
   ```sh
   cd ~/tk3lab-ws/src/final_project/simulation
   sh quad_simulation.sh
   ```
   This starts the GenoM3 components (two instances per drone), syncs the camera and spawn into the
   Gazebo files and opens Gazebo. If the simulation starts paused, press **Play**.

3. **Run the chase** (terminal 2):
   ```sh
   cd ~/tk3lab-ws/src/final_project
   python3 main_statemachine.py
   ```
   The drones take off, the leader starts its trajectory and the follower's state transitions are
   printed in the terminal. The run ends automatically (or with `Ctrl+C`); in both cases the motors
   are stopped and the follower path is saved under `graphics/plot/`.

4. **Analyse the run** (optional):
   ```sh
   cd ~/tk3lab-ws/src/final_project/graphics
   python3 tracking_plotter.py     # distance, yaw error, vertical angle, top view
   python3 velocity_plotter.py     # estimated vs true leader velocity
   ```
   Both scripts read their default input/output paths from `config.py`; the options are described
   at the top of each file (`tracking_plotter.py -h` lists them).

5. Stop the simulation with `Ctrl+C` in terminal 1 (this also kills the Gazebo server, freeing the
   OptiTrack port for the next run).

### Benchmark

`benchmark/run_benchmark.py` runs a whole campaign of scenarios unattended, as you would by hand:
Restart + Play in Gazebo, then the main with the scenario config (Gazebo is started by the runner
and restarted only when the follower spawn changes), and `benchmark/analyze_benchmark.py` turns
the logs into a metrics table and comparison plots. See `src/final_project/benchmark/README.md`.

---

## Authors

Enrico Castelli ([@chettante](https://github.com/chettante)), Giuliano Livi ([@Giuliano-Livi](https://github.com/Giuliano-Livi)) — Aerial Robotics course project.
