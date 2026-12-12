# CLAUDE.md

## What this is

Quatro (ICRA 2022, "A Single Correspondence Is Enough: Robust Global Registration to Avoid
Degeneracy in Urban Environments", Lim et al.). A ROS 1 (catkin) C++ package implementing
quasi-SO(3) global point cloud registration: rotation is restricted to yaw (Quatro estimates a
4-DoF transform, yaw + 3D translation), making it a dimension-reduced TEASER++ that stays robust
when only very few correct correspondences exist. The repo is a re-implementation (README
note); the method has since been merged into TEASER++.

## Build

ROS Noetic (upstream tested on Melodic), PCL >= 1.10, OpenCV, Eigen, Boost, OpenMP.

```
mkdir -p ~/catkin_ws/src && cd ~/catkin_ws/src && git clone <this repo> quatro
cd ~/catkin_ws && catkin build quatro
```

CMake configure time does two network things: downloads the toy KITTI scans
`materials/000540.bin` / `001319.bin` (from urserver.kaist.ac.kr) and fetches/builds the `pmc`
max-clique library as an ExternalProject (`3rdparty/pmc/pmc.cmake`).

## Run

- `roslaunch quatro quatro.launch` -- example + two RViz windows.
- `roslaunch quatro quatro_headless.launch` -- example only; prints the estimate as
  `[QUATRO_OUTPUT] m00 ... m33` and keeps publishing clouds until killed.
- Parameters: `config/params.yaml` (voxel size, FPFH radii, Quatro noise bound, GNC) and
  `config/patchwork_params.yaml` (ground segmentation).

## Architecture

- `examples/run_global_registration.cpp` -- the only executable (`run_example`): loads two KITTI
  .bin scans, Patchwork ground segmentation (`include/patchwork.hpp`) + LeGO-LOAM-style image
  projection / sub-cluster rejection (`include/imageProjection.hpp`), voxelized FPFH extraction
  and matching (`include/fpfh_manager.hpp`, `src/teaser_utils/`), then Quatro.
- `include/quatro.hpp` -- `Quatro<PointSource, PointTarget>`, a `pcl::Registration` subclass:
  TEASER-style TIMs, max-clique inlier selection (`src/graph.cc` + pmc), GNC-TLS yaw solver,
  adaptive-voting (COTE) translation.
- `include/teaser/`, `include/teaser_utils/` -- vendored TEASER++ helpers.
- `msg/cloud_info.msg`, `rviz/` -- ROS plumbing / visualization.

## Docker

- Upstream: `docker/Dockerfile` (bare `ros:noetic-perception` dev image) + `docker/run.sh`
  (bind-mounts the repo, catkin builds in named volumes) + `docker/regress.sh` (loose bounds on
  the toy-pair estimate). Works as is.
- Replication (OSRR): `docker/Dockerfile.demo` bakes the package in and runs
  `docker/demo/run_demo.bash`: 10 trials of the headless example on KITTI seq 05 scans
  540 -> 1319, each scored by `docker/demo/evaluate.py` against KITTI ground truth
  (computed at build time by `docker/demo/kitti_gt.py` from the official odometry poses).
  Prints `[demo] RESULT: PASS` when >= 80 % of trials meet RRE < 5 deg, RTE < 2 m and the
  upstream regress bounds.

```
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/url-kaist__quatro:demo .
docker run --rm --name osrr_quatro -e NVIDIA_VISIBLE_DEVICES=void osrr/url-kaist__quatro:demo
```

CPU only; no GPU needed. ROS 1 master is started inside the container by roslaunch.
