# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

Code release for the ICRA 2023 paper "Obstacle avoidance using Raycasting and Riemannian Motion Policies at kHz rates for MAVs" (ETH ASL). It is a ROS 1 (Noetic) catkin repository with four packages:

- `rmpcpp/`: header-only C++ library of Riemannian Motion Policies (spaces, geometries, policies, trapezoidal integrator) plus `example.cc`.
- `rmpcpp_planner/`: the planner and evaluation code. It links nvblox (CUDA TSDF/ESDF mapping), which is the git submodule `rmpcpp_planner/nvblox` (`git@github.com:Isarm/nvblox.git`, branch `public`; the tree records no gitlink commit, so it must be cloned by hand).
- `rmpcpp_ros/`: RViz helpers (arrow renderer, RMP field marker publisher).
- `rmpcpp_lidar_sim/`: Gazebo/RotorS world and lidar URDF for the simulated MAV (`mav.launch`).

## Build (from README.md)

Requires ROS Noetic, CUDA (10.2 to 11.5 tested by nvblox), glog, gflags, gtest, Boost.program_options, `catkin_simple`, `eigen_catkin`.

```bash
mkdir -p ws/src && cd ws && catkin init && cd src
git clone https://github.com/catkin/catkin_simple.git
git clone https://github.com/ethz-asl/eigen_catkin.git
git clone --recurse-submodules https://github.com/ethz-asl/reactive_avoidance rmpcpp   # must be named rmpcpp (see below)
catkin build rmpcpp rmpcpp_planner -DBUILD_TESTS=OFF -DBUILD_EXPERIMENTS=OFF
```

Gotchas:
- `rmpcpp_planner/CMakeLists.txt` hard-codes `CMAKE_CUDA_ARCHITECTURES 61` and `-arch=sm_61` (Pascal). Focal's CMake 3.16 ignores `CMAKE_CUDA_ARCHITECTURES`, so pass `-DCMAKE_CUDA_FLAGS=-gencode=arch=compute_86,code=sm_86` (or your GPU) explicitly.
- A post-build step copies the binary to `<ws>/src/rmpcpp/rmpcpp_planner/build/`, so the repo has to be checked out as `src/rmpcpp`.
- nvblox downloads Eigen 3.4 (gitlab) and stdgpu (GitHub, pinned commit) at configure time, so the build needs network access.
- README mentions a gflags namespace conflict. The fallback is the nvblox branch `gflags_namespace_fix`.

## Run

`rmpcpp_planner_runtest` (in `devel/lib/rmpcpp_planner/`) generates random worlds, plans and writes statistics. Options are listed in `rmpcpp_planner/src/testing/parser.cc`. The important ones are `--policy_type` (1 = GPU raycasting, the paper's method; 0 = ESDF baseline), `--obstacles`, `--n_runs`, `--seed`, `--world_type` (0 = spheres, 1 = spheres and boxes), `--data_path` (needs a trailing `/`), `--world_path` (PLY export; an empty value disables it), `--N_sqrt` (sqrt of the ray count), `--r`, `--dt`, and `--stats_only`. Each run prints `Success: <ms>` or `Failure: <ms>`. `stats.txt` (summary: success rate, time, length, integration steps, steps/s, smoothness, density) and `stats_full.txt` go to `data_path`, and `trajectoryNNN.txt` plus world PLYs are written unless `--stats_only 1`. `rmpcpp_planner/eval/run_statistics.py` sweeps parameters (the binary path is hard-coded to the author's machine).

`rmpcpp_planner_lidarnode` plus `launch/planner_sim.launch` is the ROS node for the Gazebo/RotorS closed-loop simulation (`rmpcpp_lidar_sim`). It is not built in the Docker image.

## Architecture

- `src/core/planner_rmp.cc`: `PlannerRMP::plan` integrates the RMP sum (target policy plus world policy) with a trapezoidal integrator until the goal is reached, a collision occurs, or `max_length` is hit. `trajectory_rmp.cc` stores the states and computes length and smoothness.
- `src/core/world_rmp.cc`, `world.cc`: wrap nvblox TSDF/ESDF layers (collision checks, distance queries).
- `src/policies/raycasting_CUDA.cu`: the paper's policy. It casts `N_sqrt^2` rays on the GPU through the nvblox TSDF (unified memory) and sums per-ray repulsive and damping RMPs (metric stretched along the ray direction) into one policy.
- `src/policies/lidarray_CUDA.cu`: the same policy evaluated on raw lidar rays (used by the ROS node; `USE_OUSTER_LIDAR` selects the point layout).
- `src/policies/simple_ESDF.cc`: baseline ESDF-gradient obstacle policy.
- `src/testing/{tester,worldgen,parser}.cc`: random worlds (nvblox primitives in a 10.4 m cube, 0.2 m voxels, start (1,1,1), goal (9,9,9)), run loop, and statistics (`include/testing/statistics.h`).

## Docker

Added files (untracked): `Dockerfile`, `docker/run_demo.sh`, `docker/summarize.py`, this `CLAUDE.md`. The base is `nvidia/cuda:11.1.1-devel-ubuntu20.04` plus ROS Noetic from apt. The Dockerfile clones nvblox `public@9065b8e` over https, ignores `rmpcpp_ros`/`rmpcpp_lidar_sim`, sets the CUDA arch to `CUDA_ARCH` (default 86), and builds `rmpcpp` and `rmpcpp_planner`.

```bash
docker build --progress=plain -t osrr/ethz-asl__reactive_avoidance:demo .
docker run --rm --gpus all --name osrr_rmpraycast osrr/ethz-asl__reactive_avoidance:demo
# env: OBSTACLES="50 100 200" N_RUNS=10 POLICIES="1 0"; outputs in /results
```

The demo runs the raycasting (GPU) and ESDF policies on seeded random sphere and box worlds, prints a per-configuration table, and ends with `[demo] RESULT: PASS|FAIL`. PASS requires that raycasting succeeds in at least 80 % of runs at the lowest density and integrates at 1 kHz or faster. There is no CPU-only path: nvblox layers and the raycasting policy are CUDA.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/ethz-asl__reactive_avoidance:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/ethz-asl__reactive_avoidance:demo osrr/ethz-asl__reactive_avoidance:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
