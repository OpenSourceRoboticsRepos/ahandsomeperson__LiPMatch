# LiPMatch (RA-L 2020) -- LiDAR plane-based loop closure on top of A-LOAM + RangeNet++
# semantic segmentation (TensorRT, GPU). ROS 1 Melodic on Ubuntu 18.04.
#
# Base: NVIDIA TensorRT 20.11 container (Ubuntu 18.04, CUDA 11.1, TensorRT 7.2.1).
# CUDA >= 11.1 is needed for the RTX 30xx (sm_86); the paper era used TensorRT 5.1.
#
# Build:
#   docker build --progress=plain -t osrr/ahandsomeperson__lipmatch:demo .
#
# Data (host side, KITTI odometry velodyne scans of one sequence + times.txt,
# fetched with HTTP range requests out of the official 80 GB zip; seq 07 = 1101 scans, 2.1 GB):
#   python3 docker/fetch_kitti_seq.py 07 /path/to/kitti          # needs `pip install remotezip`
#
# Run the headless demo (kittiHelper -> scanRegistration -> laserOdometry ->
# laserMapping[RangeNet++ on GPU] -> LiPMatch loop closure). Prints
# "[demo] RESULT: PASS" if at least one loop closure is accepted and the
# pose graph is optimized:
#   docker run --rm --gpus all --name osrr_lipmatch -e ROS_MASTER_URI=http://localhost:11390 \
#       -v /path/to/kitti/dataset:/kitti:ro -v /path/to/out:/home/jjwen/result \
#       osrr/ahandsomeperson__lipmatch:demo
# Options (env): SEQ=07  PUBLISH_DELAY=3 (kittiHelper publishes at 10/PUBLISH_DELAY Hz)
#   MAX_FRAMES=<n> (stop after n scans)  ENGINE_CACHE=/cache (persist the TensorRT engine)
#
# The RangeNet++ TensorRT engine (model.trt) is built from model.onnx on the
# first run (a few minutes); mount a volume at $ENGINE_CACHE to reuse it.

FROM nvcr.io/nvidia/tensorrt:20.11-py3

ENV DEBIAN_FRONTEND=noninteractive LANG=C.UTF-8 LC_ALL=C.UTF-8

# ---- ROS Melodic (EOL; packages.ros.org still serves it, key rotated in 2025) ----
RUN apt-get update && apt-get install -y --no-install-recommends curl gnupg2 lsb-release ca-certificates \
    && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key | gpg --dearmor -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu bionic main" \
         > /etc/apt/sources.list.d/ros1.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        ros-melodic-ros-base ros-melodic-pcl-ros ros-melodic-pcl-conversions \
        ros-melodic-cv-bridge ros-melodic-image-transport ros-melodic-tf \
        ros-melodic-rosbag ros-melodic-nav-msgs ros-melodic-visualization-msgs \
        python-catkin-tools python-empy \
        build-essential cmake git wget \
        libpcl-dev libceres-dev libgoogle-glog-dev libeigen3-dev \
        libyaml-cpp-dev libboost-all-dev libopencv-dev \
    && rm -rf /var/lib/apt/lists/*

# ---- slam6d "shape" library: the authors used a private, modified 3DTK ConvexPlane.
# A reconstruction (same Jarvis-march hull, plus the PCL constructor / rPlanes()
# LiPMatch calls) is built at the hard-coded path the CMakeLists expects.
COPY docker/convexplane /tmp/convexplane
RUN mkdir -p /home/jjwen/software/slam6d-code/include/shapes /home/jjwen/software/slam6d-code/obj \
    && cp /tmp/convexplane/convexplane.h /home/jjwen/software/slam6d-code/include/shapes/ \
    && g++ -std=c++11 -O3 -fPIC -c /tmp/convexplane/convexplane.cc \
         -I/home/jjwen/software/slam6d-code/include -I/usr/include/pcl-1.8 -I/usr/include/eigen3 \
         -o /tmp/convexplane.o \
    && ar rcs /home/jjwen/software/slam6d-code/obj/libshape.a /tmp/convexplane.o

# ---- RangeNet++ C++ library (PRBonn/rangenet_lib, pinned) ported to TensorRT 7 ----
ARG RANGENET_COMMIT=3fc223ea31251dc4380f6a0013c271d408a5eefa
COPY docker/patch_rangenet_trt7.py /tmp/
RUN mkdir -p /catkin_ws/src && cd /catkin_ws/src \
    && git clone https://github.com/PRBonn/rangenet_lib.git && cd rangenet_lib && git checkout ${RANGENET_COMMIT} \
    && python3 /tmp/patch_rangenet_trt7.py /catkin_ws/src/rangenet_lib

# ---- pretrained RangeNet++ darknet53 model (SemanticKITTI), default model_path of laserMapping ----
RUN mkdir -p /home/jjwen/model /home/jjwen/result \
    && wget -q https://www.ipb.uni-bonn.de/html/projects/semantic_suma/darknet53.tar.gz -O /tmp/darknet53.tar.gz \
    && tar -xzf /tmp/darknet53.tar.gz -C /home/jjwen/model && rm /tmp/darknet53.tar.gz \
    && ls -l /home/jjwen/model/darknet53

# ---- LiPMatch ----
COPY . /catkin_ws/src/LiPMatch
RUN cd /catkin_ws && . /opt/ros/melodic/setup.sh \
    && catkin config --extend /opt/ros/melodic -DCMAKE_BUILD_TYPE=Release \
    && catkin build --no-status -j"$(nproc)" rangenet_lib LiPMatch \
    && rm -rf build/LiPMatch/CMakeFiles logs

RUN chmod +x /catkin_ws/src/LiPMatch/docker/run_demo.bash
ENV ROS_MASTER_URI=http://localhost:11311
CMD ["/catkin_ws/src/LiPMatch/docker/run_demo.bash"]
