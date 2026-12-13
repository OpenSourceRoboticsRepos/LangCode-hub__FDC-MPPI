# CLAUDE.md

This file gives guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

Code release and project page for **FDC-MPPI: Fast Disturbance-Compensated MPPI for Onboard
Quadruped Navigation in Cluttered and Disturbed Environments** (IROS 2026). The repository root
is a static project page (`index.html`, `static/`); the code is the ROS 1 catkin workspace in
`FDC-MPPI/`: a Unitree GO2 in Gazebo 11 that trots to a goal through a box obstacle field
using sampling-based MPPI, with velocity-tracking disturbances compensated by coefficients
estimated online by FR-MHE.

## Build (ROS Noetic, Ubuntu 20.04)

```bash
cd FDC-MPPI
source /opt/ros/noetic/setup.bash
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

- `src/CMakeLists.txt` is tracked as a plain text file containing the path of catkin's
  `toplevel.cmake`, not as a symlink; replace it with the symlink before `catkin_make`.
- `robot_state_collector` needs libxlsxwriter, which Ubuntu 20.04 does not package (build it
  from source).
- `unitree_guide/CMakeLists.txt` hard-codes `ROBOT_TYPE Go1`, `SIMULATION ON`, `MOVE_BASE ON`.

## Run (upstream, four terminals)

1. `roslaunch unitree_guide gazeboSim.launch` (Gazebo GUI + RViz with an author-specific
   `-d /home/cai/Desktop/...rviz` path)
2. `rosrun go2_costmap_demo laser_to_costmap`
3. `rosrun fr_mhe_estimation fr_mhe_node.py` (the script is not executable in git; use
   `python3 src/fr_mhe_estimation/src/fr_mhe_node.py`)
4. `./devel/lib/unitree_guide/junior_ctrl`, then keys `2` (FixedStand) and `4` (Trotting +
   MPPI). Key `3` applies a 30 N body push for 2.5 s via `/gazebo/apply_body_wrench`.

The goal (5.1, 2.0) is hard-coded in `State_Trotting::enter()`; goal tolerance 0.42 m; on
arrival the controller logs `already reach it!!!!...`.

## Architecture

- `unitree_guide/unitree_guide/` — Unitree's FSM quadruped controller (`junior_ctrl`, 500 Hz,
  QP balance control, wave gait). `src/control/MPPI.cpp`: MPPI over (vx, wz) for a unicycle model
  in the body frame, N=250 samples, T=195 steps, dt=0.05, 15 sparse control knots with spline
  interpolation and Butterworth-filtered noise; cost uses the EDT image for obstacle distance;
  rollouts are scaled by k1, k2 computed from FR-MHE's mu1..mu3. Costs are evaluated with
  `std::async` (CPU only, no CUDA). `src/FSM/State_Trotting.cpp` runs MPPI in a worker thread
  and turns the command into body velocity for the gait; it reads the base pose from
  `/gazebo/model_states` (model `go2_gazebo`).
- `go2_costmap_demo/src/laser_to_costmap.cpp` — `/go2/laser/scan` -> local OccupancyGrid +
  Float32 EDT image (`/laser_to_costmap/{costmap,edt_map}`).
- `fr_mhe_estimation/src/` — FR-MHE (gradient-based moving-horizon estimator, NumPy) that
  fits mu1..mu3 from commanded `/unitree_gazebo_servo/mppi_global_control` vs. measured motion;
  publishes `/robot/mu_estimation`.
- `robot_state_collector` — logs states and commands to `robot_state_data.xlsx`.
- `unitree_ros/` — GO2 description (with a laser), Gazebo worlds (`earth.world` = 4 boxes,
  ramps, goal marker), `unitree_legged_control` joint-controller plugin.

## Docker (replication)

Files added for the replication (not upstream): `Dockerfile`, `docker/run_demo.sh`,
`docker/run_demo.py`, `docker/fdc_mppi_headless.launch`, `docker/patches/timeMarker.h`.

- The released MPPI is CPU-only and expensive (about 0.4 CPU-seconds per cycle at N=250,
  T=195); with `--cpus=3` it holds Gazebo at a real-time factor of about 0.15-0.25. The upstream
  controller times its 500 Hz loop and gait phase with `gettimeofday`, so at that factor the
  robot falls as soon as it trots. `docker/patches/timeMarker.h` is copied over the image's copy
  of `include/common/timeMarker.h` (build arg `SIM_CLOCK_PATCH=0` disables this) so the clock
  follows `/clock` when `use_sim_time` is set; the headless launch publishes `/clock` at 1 kHz.
- `run_demo.py` uses a copy of `earth.world` with a 1 ms physics step by default
  (`DEMO_PHYSICS_STEP`; empty = the unmodified 0.2 ms upstream world).

```bash
docker build -t osrr/langcode-hub__fdc-mppi:demo .
docker run --rm --cpus=3 osrr/langcode-hub__fdc-mppi:demo
```

The default command starts gzserver headless (copy of `gazeboSim.launch` without GUI/RViz),
the costmap and FR-MHE nodes and `junior_ctrl`, feeds the keys `2` and `4` to the controller
through a pipe, records the base trajectory and prints `[demo] RESULT: PASS|FAIL`
(PASS = goal reached per the controller, no fall, base centre never inside a box).
`DEMO_DISTURBANCE=1` also presses `3` (30 N push) during the run; `DEMO_TIMEOUT` (s) and
`DEMO_OUTPUT_DIR` (trajectory.csv and node logs) are optional. The image runs as user `fdc`.
