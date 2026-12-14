# CLAUDE.md

## What this is

SVG-MPPI (Honda et al., "Stein Variational Guided Model Predictive Path Integral Control: Proposal and
Experiments with Fast Maneuvering Vehicles", ICRA 2024): sampling-based MPC for a 1/10 racecar. A few
Stein-variational (SVGD) particles find a guide mode of the optimal-control distribution, whose mean and an
adapted covariance then drive a standard MPPI sampling step. ROS 1 Noetic, C++ (OpenMP, CPU only), with the
F1TENTH gym (Python) as simulator and a Python evaluation node that reproduces the paper's simulation tables.

## Layout

- `src/mppi_controller/` - the controllers: `forward_mppi.cpp` (vanilla MPPI), `reverse_mppi.cpp`,
  `stein_variational_mpc.cpp` (SV-MPC baseline), `stein_variational_guided_mppi.cpp` (proposed),
  `mpc_base.cpp` (dynamics/cost rollouts), `mppi_controller_ros.cpp` (node: odom + local costmap + reference
  SDF -> `/drive` AckermannDriveStamped, `mppi/eval_metrics`). Parameters: `config/mppi_controller.yaml`
  (`mpc_mode`, `common.thread_num` = OpenMP threads, per-method sections).
- `src/local_costmap_generator/` (laser scan -> grid_map local costmap), `src/reference_sdf_generator/`
  (reference path -> signed distance field), `src/reference_waypoint_loader/` (CSV waypoints),
  `src/racecar_model/`, `src/custom_msgs/` (`mppi_metrics_msgs`, `waypoint_msgs`).
- `src/simulator/` - ROS package `f1tenth_gym_ros` (`scripts/gym_bridge.py`, `launch/gym_bridge.launch`,
  `params.yaml`, `maps/` = Berlin map) plus a bundled copy of `f1tenth_gym/` (pip package `f110_gym`,
  gym==0.19.0, numba). Upstream runs it in its own container (`src/simulator/Dockerfile`, `docker.sh`,
  `--net=host`). Random static obstacles are placed on the opponent waypoints, seeded by `/seed`.
- `src/eval/` - package `eval_local_planner`: `src/eval.py` (resets the gym per trial, counts lap success,
  obstacle collisions, timeouts > 50 s, solve times; writes `<eval_name>.csv`), `script/plot.py`,
  `log/` = the paper's results (`obstacle_avoidance/result.txt`: success 84% svg_mppi vs 57% sv_mpc,
  46% best forward_mppi, 25% reverse_mppi over 100 trials).
- `launch/simulation_launcher.launch` (controller stack, optional RViz), `script/` (`launch_simulator.sh`,
  `launch_controllers.sh`, `eval.sh`, `eval_all.sh`: GUI-based, use gnome-terminal + xdotool + yq),
  `data/` (maps, reference paths, rviz config).

## Build / run (upstream)

```bash
make docker_build                    # image svg-mppi:latest from ./Dockerfile (ROS Noetic, no workspace build)
make bash                            # X11 shell with the repo mounted at /workspace; then `make build`
./script/launch_simulator.sh         # host: builds/starts the f1tenth_gym container
./script/launch_controllers.sh       # in the container
cd script && ./eval_all.sh           # full paper evaluation (GUI terminals)
```

## Docker (replication)

- `Dockerfile` (upstream, untouched) builds fine: `docker build -t svg-mppi:latest .`
- `docker/Dockerfile.demo` (`ARG BASE_IMAGE=svg-mppi:latest`): adds missing ROS deps (pcl_ros, voxel_grid,
  laser_geometry, grid_map filters/loader), installs the bundled `f110_gym` (pip 23.0.1 / setuptools 65.5 pinned
  so that `gym==0.19.0` installs), builds the catkin workspace in `/workspace` (`catkin build -j3`, Release),
  symlinks `/catkin_ws/src/f1tenth_gym_ros` -> `/workspace/src/simulator` (path hard-coded in `params.yaml`),
  sets `OMP_WAIT_POLICY=PASSIVE`, runs as `developer`.
- `docker/demo/run_demo.sh` (default CMD): per mode in `DEMO_MODES` (default `svg_mppi`) starts roscore, the gym
  bridge with `DEMO_OBSTACLES` (5), the controller stack without RViz, and the upstream eval node for
  `DEMO_TRIALS` (10) laps; `thread_num` set to the container CPU quota (`DEMO_THREADS`). Results go to
  `DEMO_OUT` (default a mktemp dir).
- `docker/demo/summarize.py` - success / collision rate / solve-time table like `plot.py`, paper reference
  values, `[demo] RESULT: PASS` if svg_mppi success >= `DEMO_MIN_SUCCESS` (0.5).
- Without `OMP_WAIT_POLICY=PASSIVE` and under `--cpus=3`, spin-waiting OpenMP threads of the three solver nodes
  starve each other (solve time ~320 ms, 3 Hz control).
