#!/usr/bin/env bash
# Runs INSIDE the ROS Noetic container (see run_official_hba_docker.sh).
# Builds official HKU HBA and optimizes /data/export_liosam/<OFFICIAL_DATA>.
# Each roslaunch pass = one full hierarchical BA + PGO pass over all poses.
set -ex
source /opt/ros/noetic/setup.bash

DATA_DIR="/data/export_liosam/${OFFICIAL_DATA:-official}"

apt-get update -qq
apt-get install -y -qq --no-install-recommends ros-noetic-catkin

mkdir -p /catkin_ws/src
cd /catkin_ws/src
rm -rf HBA
git clone --depth 1 https://github.com/hku-mars/HBA.git

cd HBA
sed -i "s#value=\"/home/sam/Desktop/kitti07/\"#value=\"${DATA_DIR}/\"#" launch/hba.launch
sed -i 's#name="pcd_name_fill_num" type="int" value="5"#name="pcd_name_fill_num" type="int" value="6"#' launch/hba.launch
sed -i 's#name="thread_num" type="int" value="16"#name="thread_num" type="int" value="1"#' launch/hba.launch
sed -i 's#<node pkg="hba"#<node required="true" pkg="hba"#' launch/hba.launch
grep 'param name' launch/hba.launch

# visualize_map needs Ceres (not installed); the core hba target does not.
sed -i '/visualize_map/d' CMakeLists.txt

cd /catkin_ws
catkin_make -j8
source devel/setup.bash

# Bound glibc arena growth for the multi-threaded octree allocations.
export MALLOC_ARENA_MAX=2

# Memory profile of the official HBA node (one line every 5 s: epoch, VmRSS kB).
( while true; do
    PID=$(pgrep -f 'devel/lib/hba/hba' | head -1)
    if [ -n "$PID" ]; then
        echo "$(date +%s) $(grep VmRSS /proc/$PID/status 2>/dev/null | awk '{print $2}')"
    fi
    sleep 5
  done ) >> "$DATA_DIR/rss.log" 2>/dev/null &
RSS_PID=$!

for i in 1 2 3; do
    echo "===== official HBA pass $i ====="
    timeout 2400 roslaunch hba hba.launch
    cp "$DATA_DIR/pose.json" "$DATA_DIR/pose_iter_$i.json"
done
kill $RSS_PID 2>/dev/null || true
echo OFFICIAL_HBA_DONE
