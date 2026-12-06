# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

LiPMatch (Jiang et al., RA-L 2020, "LiDAR Point Cloud Plane based Loop-Closure") is a ROS 1 catkin package
(`LiPMatch`) that adds a plane-graph loop-closure module to A-LOAM. Upstream ships only source code: no
README instructions, no data, no Docker. It depends on two things that are not in the repo:

- **rangenet_lib** (PRBonn, TensorRT, pretrained `darknet53` RangeNet++ model). `laserMapping` runs
  semantic segmentation on every mapped scan (`net->infer`) and splits points into ground / structure /
  vehicle / pole+trunk; LiPMatch uses those clouds. A GPU + TensorRT is therefore mandatory; there is no CPU path.
- **slam6d/3DTK `libshape.a` + `shapes/convexplane.h`** from the authors' private, *modified* copy of 3DTK
  (`ConvexPlane(double[4], pcl::PointCloud<PointXYZI>::Ptr)` and `rPlanes()` do not exist upstream).
  Hard-coded at `/home/jjwen/software/slam6d-code`.

Many paths are hard-coded under `/home/jjwen` (KITTI data in `kittiHelper.cpp`, model in
`laserMapping.cpp`, outputs `poses_ori.txt` / `poses_opm.txt` in `LiPMatch.cpp`). The Docker image
recreates those paths instead of editing upstream sources.

## Architecture

```
kittiHelper      reads /home/jjwen/data/KITTI/odometry/05/{times.txt,velodyne/*.bin} -> /velodyne_points
ascanRegistration  (src/scanRegistration.cpp)  A-LOAM feature extraction (edges/planes), 64 lines
alaserOdometry     (src/laserOdometry.cpp)     scan-to-scan odometry (Ceres, lidarFactor.hpp)
alaserMapping      (src/laserMapping.cpp)      scan-to-map + RangeNet++ semantic split + keyframes
   └── LiPMatch lib (src/LiPMatch.cpp, SubgraphMatcher.cpp, include/LiPMatch/*.h), own thread:
       per keyframe: plane / pole / vehicle extraction (PCL region growing + RANSAC, ConvexPlane hull),
       plane-graph matching against earlier keyframes (SubgraphMatcher), ICP verification
       (scene_alignment.h, accept if icp_score < 0.31 -> prints "I believe this is true loop."),
       Ceres pose-graph optimisation, writes /home/jjwen/result/poses_{ori,opm}.txt
```

Launch files: `launch/aloam_velodyne_HDL_64.launch` (the three nodes + rviz, `rviz:=false` for headless)
and `launch/kitti_helper.launch` (player; paths ignored by the code, which hard-codes them).

## Build (native)

Ubuntu 18.04 / ROS Melodic, PCL 1.8, Ceres, OpenCV, yaml-cpp, CUDA + TensorRT, rangenet_lib in the same
catkin workspace, `catkin build rangenet_lib LiPMatch`. CMake uses `-std=c++11` (newer PCL needs C++14).

## Docker (replication)

- `Dockerfile`: `nvcr.io/nvidia/tensorrt:20.11-py3` (Ubuntu 18.04, CUDA 11.1, TensorRT 7.2) + ROS Melodic.
  Builds `docker/convexplane/` (reconstructed ConvexPlane) into `/home/jjwen/software/slam6d-code/obj/libshape.a`,
  clones rangenet_lib at a pinned commit and ports it to TensorRT 7 with `docker/patch_rangenet_trt7.py`,
  downloads the darknet53 model to `/home/jjwen/model/darknet53`.
- `docker/fetch_kitti_seq.py`: host-side fetch of one KITTI odometry sequence via HTTP range requests.
- `docker/run_demo.bash` (default CMD): roscore + launch + kittiHelper over `/kitti/sequences/$SEQ`,
  then counts accepted loops, prints `[demo] RESULT: PASS|FAIL`.

```bash
docker build --progress=plain -t osrr/ahandsomeperson__lipmatch:demo .
python3 docker/fetch_kitti_seq.py 07 /data/kitti
docker run --rm --gpus all --name osrr_lipmatch -e ROS_MASTER_URI=http://localhost:11390 \
  -v /data/kitti/dataset:/kitti:ro -v /tmp/lipmatch_out:/home/jjwen/result osrr/ahandsomeperson__lipmatch:demo
```
Env knobs: `SEQ`, `PUBLISH_DELAY` (default 3 -> 3.3 Hz), `MAX_FRAMES`, `ENGINE_CACHE`, `DRAIN_SECONDS`.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/ahandsomeperson__lipmatch:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/ahandsomeperson__lipmatch:demo osrr/ahandsomeperson__lipmatch:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
