---
venue: RAL
year: 2020
repo: ahandsomeperson__LiPMatch
url: https://github.com/ahandsomeperson/LiPMatch
commit: 0b4dd0b
paper: "LiPMatch: LiDAR Point Cloud Plane Based Loop-Closure"
languages: C++
ros: ROS 1 Melodic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.bash, docker/fetch_kitti_seq.py, docker/patch_rangenet_trt7.py, docker/convexplane/convexplane.{h,cc}
base_image: nvcr.io/nvidia/tensorrt:20.11-py3 (Ubuntu 18.04, CUDA 11.1, TensorRT 7.2.1) + ROS Melodic
gpu_required: "yes"
data: downloaded KITTI odometry seq 07 velodyne (1101 scans, 2.1 GB, range requests from the official zip) + RangeNet++ darknet53 model (200 MB, in image)
demo: KITTI 07 played headless through kittiHelper -> A-LOAM scanRegistration/odometry -> laserMapping with RangeNet++ (TensorRT, GPU) -> LiPMatch plane-graph loop closure + pose-graph optimisation
run_command: docker build -t osrr/ahandsomeperson__lipmatch:demo . && python3 docker/fetch_kitti_seq.py 07 /data/kitti && docker run --rm --gpus all --name osrr_lipmatch -e ROS_MASTER_URI=http://localhost:11390 -e ENGINE_CACHE=/cache -v /data/kitti/dataset:/kitti:ro -v $PWD/engine:/cache -v $PWD/out:/home/jjwen/result osrr/ahandsomeperson__lipmatch:demo
result: success
result_detail: "KITTI 07: 1101/1101 scans, 26 LiPMatch keyframes, 1 loop accepted (kf 25 -> kf 0, 7 matched planes/poles/vehicles, ICP score 0.248 < 0.31), pose graph optimised (Ceres converged), poses_ori/opm.txt written; RESULT: PASS"
fixes: rangenet_lib ported from TensorRT 5 to 7 (no onnxparser_runtime/IPluginFactory, explicit-batch network, enqueueV2); CUDA 11.1 base for RTX 3090 (sm_86); reconstructed missing modified 3DTK ConvexPlane (PCL ctor + rPlanes()) as libshape.a at the hard-coded /home/jjwen path; recreated hard-coded /home/jjwen data/model/result paths; ROS Melodic apt key via signed-by; set +u around ROS setup.bash
image_size: 9.4 GB
build_minutes: 19
work_minutes: 85
date: "2026-12-05"
---

## Summary

LiPMatch is a ROS 1 (catkin) loop-closure module built into A-LOAM: `laserMapping` runs RangeNet++ semantic
segmentation (TensorRT, pretrained darknet53) on every scan, and LiPMatch extracts planes, poles and vehicles per
keyframe, matches plane graphs against earlier keyframes, checks candidates with ICP and optimises a pose graph.
The repo ships only source code and depends on two things it does not include: PRBonn `rangenet_lib` (TensorRT 5)
and a privately modified 3DTK `libshape.a`. I containerised it on the NVIDIA TensorRT 20.11 image (Ubuntu 18.04 / CUDA 11.1 /
TRT 7.2) with ROS Melodic, ported rangenet_lib to TRT 7, and reconstructed the missing ConvexPlane API. On the full KITTI
odometry sequence 07 (which revisits its start at scans 1045-1100), the pipeline ran on the RTX 3090 with no node crash.
It accepted one loop closure (keyframe 25 -> keyframe 0) and wrote the optimised pose graph. **success**.

## Repository

- `src/scanRegistration.cpp`, `src/laserOdometry.cpp`, `src/laserMapping.cpp`: A-LOAM nodes (modified; laserMapping
  calls RangeNet++ through `src/RangenetAPI.cpp`, then pushes keyframes into the LiPMatch thread).
- `src/LiPMatch.cpp`, `src/SubgraphMatcher.cpp`, `include/LiPMatch/*.h`: plane/pole/vehicle extraction, plane-graph
  matching, ICP scene alignment, Ceres pose-graph optimisation.
- `src/kittiHelper.cpp`: KITTI player with paths hard-coded to `/home/jjwen/data/KITTI/odometry/05/...`.
- `launch/aloam_velodyne_HDL_64.launch` (3 nodes + rviz). No README instructions, no data, no Docker.
- Hard-coded paths: `/home/jjwen/software/slam6d-code/{include,obj/libshape.a}`, `/home/jjwen/model/darknet53`,
  `/home/jjwen/result/poses_{ori,opm}.txt`.

## Steps

1. Read the sources. RangeNet++ inference is required in `laserMapping` (there is no switch to turn it off), so a GPU and TensorRT are mandatory.
   The network is pretrained and only used for inference, so this is not a training repo.
   `Plane.h` calls `ConvexPlane(double[4], pcl::PointCloud<PointXYZI>::Ptr)` and `rPlanes()`. Neither exists in upstream 3DTK
   (checked the GitHub mirror), so the authors used a modified, unpublished copy.
2. Base image: the RTX 3090 needs CUDA >= 11.1, and ROS Melodic needs Ubuntu 18.04. `nvcr.io/nvidia/tensorrt:20.11-py3` is
   the last 18.04 TensorRT container (TRT 7.2.1, CUDA 11.1). I added ROS Melodic from packages.ros.org (current key, `signed-by`),
   plus PCL 1.8, Ceres 1.13 and OpenCV 3.2 from apt.
3. rangenet_lib (pinned 3fc223e) targets TRT 5.1. `docker/patch_rangenet_trt7.py` removes `nvonnxparser_runtime` / `NvOnnxParserRuntime.h` /
   `IPluginFactory`, uses `createNetworkV2(kEXPLICIT_BATCH)` and `enqueueV2` (same approach as rangenet_lib issue #9).
4. `docker/convexplane/`: re-implements the missing ConvexPlane constructor and `rPlanes()` with 3DTK's Jarvis-march hull.
   It projects onto the dominant axis plane and back-projects the hull vertices to 3D. The build puts it in `libshape.a` at the hard-coded path.
5. Model: `darknet53.tar.gz` from ipb.uni-bonn.de (still online) is extracted to `/home/jjwen/model/darknet53`.
6. The first `docker build` succeeded (catkin build of rangenet_lib + LiPMatch in 97 s, only deprecation warnings).
7. Data: the KITTI odometry velodyne zip (80 GB) stores files uncompressed, so `remotezip` range requests fetch only
   sequence 07 (1101 scans, 2.14 GB, slightly above the 2 GB guideline). I chose seq 07 because it is the smallest KITTI sequence with a loop: from the GT poses, scans
   1045-1100 return to within 5 m of scans 0-28. Seq 00/05 are 5.5-8.8 GB. Download speed was about 0.35 MB/s per connection. A few
   connections hung, so I fetched 5 missing scans separately.
8. First smoke run failed immediately: `ROS_DISTRO: unbound variable` (`set -u` + ROS setup.bash). Fixed with `set +u` around the `source` lines.
9. Smoke run with 150 scans: building the TensorRT engine from ONNX took about 3 min (cached via `ENGINE_CACHE`). Bindings were `[1,5,64,2048] -> [1,20,64,2048]`.
   All nodes ran: 2 keyframes with 24/14 planes, 8/1 poles, 16/6 vehicles. There was no loop, as expected, so the result was FAIL.
10. Full seq 07 run at 10/3 Hz (`PUBLISH_DELAY=3`; the launch file default of 8 is 1.25 Hz) took 7 min 16 s in total. Result: PASS.

## Result

```
[demo] sequence 07: 1101 scans, publishing at 10/3 Hz
[demo] t=300s scans sent=951 keyframes=25 loops=0
[demo] t=330s scans sent=1046 keyframes=26 loops=1
...
this_kf 0
bestMatch.size() 3
bestMatchPole.size() 2
bestMatchVehicle.size() 2
allMatchedSize 7
align time 0.607176
ICP inlier threshold = 0.248092
ICP_q =  0.000660418 -0.000822092    0.0056464     0.999984
ICP_t =   0.999942 -0.0648789  0.0270332
I believe this is true loop.
Ceres Solver Report: Iterations: 9, Initial cost: 2.250785e-01, Final cost: 2.622767e-06, Termination: CONVERGENCE
[demo] scans published: 1101/1101, LiPMatch keyframes processed: 26, accepted loop closures: 1, crashed nodes: 0
[demo] pose graph optimised: poses_ori.txt / poses_opm.txt with 26 keyframe poses
[demo] RESULT: PASS
```

The last keyframe (25, near scan ~1046) was matched to keyframe 0 (start of the sequence). This agrees with the KITTI GT, where scans
1045+ revisit scans 0-28. The relative ICP correction was about 1 m. In the optimised graph, the final keyframe moves from (7.24, 1.39) to (8.21, 1.40).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ahandsomeperson__LiPMatch.git
cd ahandsomeperson__LiPMatch
docker build --progress=plain -t osrr/ahandsomeperson__lipmatch:demo .
pip install remotezip && python3 docker/fetch_kitti_seq.py 07 /data/kitti      # 2.1 GB
docker run --rm --gpus all --name osrr_lipmatch -e ROS_MASTER_URI=http://localhost:11390 \
  -e ENGINE_CACHE=/cache -v /data/kitti/dataset:/kitti:ro -v $PWD/engine:/cache \
  -v $PWD/out:/home/jjwen/result osrr/ahandsomeperson__lipmatch:demo
```
Env: `SEQ`, `PUBLISH_DELAY`, `MAX_FRAMES`, `ENGINE_CACHE`, `DRAIN_SECONDS`. Outputs are written to the result volume: `lipmatch_demo.log`, `poses_ori.txt`, `poses_opm.txt`.
Build log: `/data/ecervera/replication_scratch/ahandsomeperson__LiPMatch/build.log`; demo logs: `full.log`, `out_full/`.

## Limitations / notes

- The ConvexPlane / `libshape.a` code is a **reconstruction**: the authors' modified 3DTK was never published. It only affects the
  plane convex-hull contour, centre and area that LiPMatch uses for matching. Results may differ slightly from the paper's.
- TensorRT 7.2 with FP16 is used instead of the paper's TensorRT 5.1, so segmentation output can differ slightly.
- GPU is required: RangeNet++ inference runs on every mapped scan, and there is no CPU path.
- Only one sequence (07) was run. There is no quantitative evaluation (the paper's precision/recall on KITTI 00/05/08 needs 5.5-8.8 GB
  per sequence). The pose files are keyframe-indexed and not aligned with KITTI GT.
- The node logs show `terminate called without an active exception` at shutdown (LiPMatch/A-LOAM threads are not joined
  when SIGINT arrives). This happens after the processing is finished, and no node died during the run.
- Data download is 2.14 GB, slightly above the 2 GB guideline, because seq 07 is the smallest KITTI sequence with a loop.
- Image size 9.4 GB, mostly from the TensorRT base image.
