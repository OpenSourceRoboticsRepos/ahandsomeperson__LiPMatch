#!/bin/bash
# Headless LiPMatch demo: KITTI odometry sequence -> A-LOAM + RangeNet++ -> LiPMatch loop closure.
# Expects the KITTI odometry tree mounted at /kitti (sequences/$SEQ/velodyne/*.bin,
# sequences/$SEQ/times.txt, optionally poses/$SEQ.txt). Prints "[demo] RESULT: PASS|FAIL".
set -u
SEQ=${SEQ:-07}
PUBLISH_DELAY=${PUBLISH_DELAY:-3}
MAX_FRAMES=${MAX_FRAMES:-0}
KITTI=${KITTI:-/kitti}
ENGINE_CACHE=${ENGINE_CACHE:-}
DRAIN_SECONDS=${DRAIN_SECONDS:-60}
LOG=/home/jjwen/result/lipmatch_demo.log

set +u
source /opt/ros/melodic/setup.bash
source /catkin_ws/devel/setup.bash
set -u
mkdir -p /home/jjwen/result
rm -f /home/jjwen/result/poses_ori.txt /home/jjwen/result/poses_opm.txt

SEQDIR=$KITTI/sequences/$SEQ
if [ ! -d "$SEQDIR/velodyne" ] || [ ! -f "$SEQDIR/times.txt" ]; then
  echo "[demo] missing $SEQDIR/velodyne or $SEQDIR/times.txt (see docker/fetch_kitti_seq.py)"
  echo "[demo] RESULT: FAIL"; exit 1
fi

# kittiHelper hard-codes /home/jjwen/data/KITTI/odometry/05/{times.txt,velodyne/} and .../05.txt
D=/home/jjwen/data/KITTI/odometry
mkdir -p $D/05
ln -sfn "$SEQDIR/velodyne" $D/05/velodyne
NSCANS=$(ls "$SEQDIR/velodyne" | wc -l)
N=$(wc -l < "$SEQDIR/times.txt"); [ "$NSCANS" -lt "$N" ] && N=$NSCANS
[ "$MAX_FRAMES" -gt 0 ] && [ "$MAX_FRAMES" -lt "$N" ] && N=$MAX_FRAMES
head -n "$N" "$SEQDIR/times.txt" > $D/05/times.txt
if [ -f "$KITTI/poses/$SEQ.txt" ]; then
  head -n "$N" "$KITTI/poses/$SEQ.txt" > $D/05.txt
else  # ground truth is only republished for visualisation; identity is fine
  yes "1 0 0 0 0 1 0 0 0 0 1 0" | head -n "$N" > $D/05.txt
fi
echo "[demo] sequence $SEQ: $N scans, publishing at 10/$PUBLISH_DELAY Hz"

MODEL=/home/jjwen/model/darknet53
if [ -n "$ENGINE_CACHE" ]; then
  mkdir -p "$ENGINE_CACHE"; ln -sfn "$ENGINE_CACHE/model.trt" $MODEL/model.trt
fi

nvidia-smi --query-gpu=name,memory.used,memory.total --format=csv,noheader || true

roscore -p "$(echo "$ROS_MASTER_URI" | sed 's#.*:##')" > /tmp/roscore.log 2>&1 &
sleep 4
roslaunch LiPMatch aloam_velodyne_HDL_64.launch rviz:=false > "$LOG" 2>&1 &
LAUNCH_PID=$!

echo "[demo] waiting for RangeNet++ TensorRT engine (first run builds it from ONNX, a few minutes)"
for i in $(seq 1 900); do
  grep -q "Binding: 1" "$LOG" && break
  if ! kill -0 $LAUNCH_PID 2>/dev/null || grep -q "process has died" "$LOG"; then break; fi
  sleep 1
done
grep -E "Binding|deserializ|Generating|engine|ERROR|died" "$LOG" | head -20
if ! grep -q "Binding: 1" "$LOG"; then
  tail -40 "$LOG"; echo "[demo] RESULT: FAIL (RangeNet++ engine not ready)"; exit 1
fi

T0=$(date +%s)
rosrun LiPMatch kittiHelper _dataset_folder:=$D/ _sequence_number:=05 _to_bag:=false \
    _publish_delay:=$PUBLISH_DELAY > /tmp/kittihelper.log 2>&1 &
HELPER_PID=$!
while kill -0 $HELPER_PID 2>/dev/null; do
  sleep 30
  echo "[demo] t=$(( $(date +%s) - T0 ))s scans sent=$(grep -c 'points in this lidar frame' /tmp/kittihelper.log)" \
       "keyframes=$(grep -c 'plane seg time' "$LOG") loops=$(grep -c 'I believe this is true loop' "$LOG")"
  grep -q "process has died" "$LOG" && { grep "process has died" "$LOG"; break; }
done

# let laserMapping / LiPMatch drain their queues until the log is quiet
last=0
for i in $(seq 1 $((DRAIN_SECONDS * 10))); do
  sz=$(stat -c %s "$LOG")
  if [ "$sz" != "$last" ]; then last=$sz; quiet=0; else quiet=$((quiet + 1)); fi
  [ "${quiet:-0}" -ge "$DRAIN_SECONDS" ] && break
  sleep 1
done

kill -INT $LAUNCH_PID 2>/dev/null; sleep 5; pkill -f roscore; sleep 1

SENT=$(grep -c 'points in this lidar frame' /tmp/kittihelper.log)
KF=$(grep -c 'plane seg time' "$LOG")
LOOPS=$(grep -c 'I believe this is true loop' "$LOG")
DIED=$(grep -c "process has died" "$LOG")
echo "[demo] ---- LiPMatch loop-closure output (last accepted loop) ----"
grep -B2 -A14 "I believe this is true loop" "$LOG" | tail -30
echo "[demo] ----"
echo "[demo] scans published: $SENT/$N, LiPMatch keyframes processed: $KF, accepted loop closures: $LOOPS, crashed nodes: $DIED"
if [ -f /home/jjwen/result/poses_opm.txt ]; then
  echo "[demo] pose graph optimised: poses_ori.txt / poses_opm.txt with $(wc -l < /home/jjwen/result/poses_opm.txt) keyframe poses"
fi
if [ "$LOOPS" -ge 1 ] && [ -f /home/jjwen/result/poses_opm.txt ] && [ "$DIED" -eq 0 ]; then
  echo "[demo] RESULT: PASS"; exit 0
else
  echo "[demo] RESULT: FAIL"; exit 1
fi
