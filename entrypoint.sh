#!/bin/bash
# Container entrypoint: select the features via environment variables and hand over to the ROS launch file.
# Feature logic lives in src/packages/navigation/launch/nvblox_nav.launch.py.
set -eo pipefail

# Source ROS environments
source /opt/ros/humble/setup.bash
source /opt/ros_ws/install/setup.bash
source /workspace/install/setup.bash

USE_VSLAM="${USE_VSLAM:-true}"              # true / false: Isaac ROS visual SLAM
USE_NVBLOX="${USE_NVBLOX:-true}"            # true / false: NVBLOX 3D reconstruction and costmap
USE_NAVIGATION="${USE_NAVIGATION:-true}"    # true / false: slam_toolbox + EKF + Nav2
NAV_PLANNER="${NAV_PLANNER:-smac2d}"        # smac2d / navfn: path planner of Nav2
USE_REALSENSE="${USE_REALSENSE:-true}"      # true / false: camera driver and splitter, false in simulation
USE_SIM_TIME="${USE_SIM_TIME:-false}"       # true / false: time from /clock (simulation)
COLOR_PROFILE="${COLOR_PROFILE:-640x480x15}" # RealSense color WxHxFPS; 1280x720x15 for 3D scans

# Per-run logs for later analysis (tools/summarize_runs.py), one numbered directory per container start
# in navigation/run_logs/. Numbered because the Jetson has no working RTC: offline every boot starts at
# the same wall-clock time, so dates do not sort the runs. Best effort: a failure here must not stop
# navigation, so it runs in an || context (set -e is off inside).
RUN_LOG_ROOT="${RUN_LOG_ROOT:-/workspace/run_logs}"
RUN_LOG_KEEP=200
start_run_logging() {
    local owner last n boot
    owner=$(stat -c %u:%g /workspace)
    mkdir -p "$RUN_LOG_ROOT"
    last=$(ls -1 "$RUN_LOG_ROOT" | grep -E '^[0-9]{4}_' | sort | tail -1 | cut -c1-4)
    n=$(printf '%04d' $((10#${last:-0} + 1)))
    boot=$(cut -c1-8 /proc/sys/kernel/random/boot_id)
    RUN_DIR="$RUN_LOG_ROOT/${n}_$(date +%Y%m%d-%H%M%S)_boot${boot}"
    mkdir -p "$RUN_DIR"
    {
        echo "run=${n}"
        echo "wall_start=$(date -Is)  (wrong when the robot booted without network)"
        echo "uptime_start=$(cut -d' ' -f1 /proc/uptime)"
        echo "boot_id=$(cat /proc/sys/kernel/random/boot_id)"
        echo "USE_VSLAM=${USE_VSLAM} USE_NVBLOX=${USE_NVBLOX} USE_NAVIGATION=${USE_NAVIGATION}"
        echo "NAV_PLANNER=${NAV_PLANNER}"
        echo "USE_REALSENSE=${USE_REALSENSE} USE_SIM_TIME=${USE_SIM_TIME}"
    } > "$RUN_DIR/meta.txt"
    # The parameters this run actually used (installed copy, which may differ from src/)
    cp -r /workspace/install/share/navigation/config "$RUN_DIR/config"
    cp -r /workspace/install/share/navigation/launch "$RUN_DIR/launch"
    # Kernel messages (USB resets, throttling, OOM) with uptime stamps; includes this boot's history
    dmesg -w > "$RUN_DIR/kernel.log" 2>&1 &
    # 1 Hz memory / CPU / GPU / temperature / power rails; also fsyncs the run directory
    python3 /workspace/tools/run_monitor.py "$RUN_DIR" > "$RUN_DIR/monitor.err" 2>&1 &
    ls -1d "$RUN_LOG_ROOT"/[0-9][0-9][0-9][0-9]_* | sort | head -n -"$RUN_LOG_KEEP" | xargs -r rm -rf
    # This container runs as root; hand the logs (also the previous runs' files) to the workspace owner
    chown -R "$owner" "$RUN_LOG_ROOT"
    # Everything from here on (header + ros2 launch) also goes to launch.log with uptime stamps
    exec > >(python3 -u /workspace/tools/run_logtee.py "$RUN_DIR/launch.log") 2>&1
    echo "Run logs: navigation/run_logs/$(basename "$RUN_DIR")"
}
start_run_logging || echo "WARNING: run logging setup failed, continuing without it"

echo "=============================================="
echo "  Navigation Container Startup"
echo "  VSLAM:      ${USE_VSLAM}"
echo "  NVBLOX:     ${USE_NVBLOX}"
echo "  Navigation: ${USE_NAVIGATION}"
echo "  Planner:    ${NAV_PLANNER}"
echo "=============================================="

# ros2 launch runs as a child (not exec) so this script can write an end marker into launch.log:
# a run log without "ENTRYPOINT END" ended by power cut or freeze. docker stop's SIGTERM is forwarded
# to ros2 launch, which shuts all nodes down cleanly as before.
ros2 launch navigation nvblox_nav.launch.py \
    use_vslam:="${USE_VSLAM}" \
    use_nvblox:="${USE_NVBLOX}" \
    use_navigation:="${USE_NAVIGATION}" \
    planner:="${NAV_PLANNER}" \
    use_realsense:="${USE_REALSENSE}" \
    use_sim_time:="${USE_SIM_TIME}" \
    color_profile:="${COLOR_PROFILE}" &
LAUNCH_PID=$!

# Light rosbag of the run (run_logs/<run>/bag, mcap) to trace obstacles in the costmaps back to their
# source (lidar, nvblox slice, camera layer = neither) and to the robot's tilt (VSLAM pitch, accel).
# No camera images, no camera point clouds and no /map (several MB/s each). ~1 MB/s; bags of the newest
# RECORD_BAG_KEEP runs are kept. A 2 MB write cache bounds the loss on a power cut.
RECORD_BAG="${RECORD_BAG:-true}"
RECORD_BAG_KEEP=30
BAG_TOPICS=(
    /tf /tf_static
    /scan
    /odom_wheel /odometry/filtered /visual_slam/tracking/odometry
    /camera0/accel/sample /camera0/gyro/sample
    /local_costmap/costmap /local_costmap/costmap_updates
    /global_costmap/costmap /global_costmap/costmap_updates
    /nvblox_node/static_map_slice
    # VL53L5CX ToF (8x8 points, ~12 kB/s) and the cells tof_clearing_layer freed with ToF / lidar
    # and marked with ToF
    /pointcloud /local_costmap/tof_clearing_layer/cleared /local_costmap/lidar_clearing_layer/lidar_cleared
    /local_costmap/tof_clearing_layer/marked /local_costmap/low_obstacle_layer/marked
    /cmd_vel /cmd_vel_nav /plan /local_plan /goal_pose
    /behavior_tree_log
)
BAG_PID=""
if [ "$RECORD_BAG" = "true" ] && [ -n "${RUN_DIR:-}" ]; then
    # || true: without any bag yet ls exits 2, and set -e would stop the container
    { ls -1d "$RUN_LOG_ROOT"/[0-9][0-9][0-9][0-9]_*/bag 2>/dev/null | sort | head -n -"$((RECORD_BAG_KEEP - 1))" | xargs -r rm -rf; } || true
    ros2 bag record -o "$RUN_DIR/bag" -s mcap --max-cache-size 2000000 --polling-interval 1000 \
        "${BAG_TOPICS[@]}" > "$RUN_DIR/bag.log" 2>&1 &
    BAG_PID=$!
fi

STOP_SIGNAL=""
stop_children() {
    echo "ENTRYPOINT: received SIG$1, stopping ros2 launch${BAG_PID:+ and the rosbag}"
    STOP_SIGNAL=$1
    [ -n "$BAG_PID" ] && kill -TERM "$BAG_PID" 2>/dev/null
    kill -TERM "$LAUNCH_PID" 2>/dev/null
}
trap 'stop_children TERM' TERM
# background jobs of a non-interactive bash ignore SIGINT, so Ctrl-C is forwarded as SIGTERM
trap 'stop_children INT' INT
set +e
wait "$LAUNCH_PID"; RC=$?
# wait returns early when a trap fires; wait again for the real exit
while kill -0 "$LAUNCH_PID" 2>/dev/null; do wait "$LAUNCH_PID"; RC=$?; done
if [ -n "$BAG_PID" ]; then
    # finalize the mcap (index) if launch ended on its own; docker stop SIGKILLs after 10 s
    kill -TERM "$BAG_PID" 2>/dev/null
    for _ in $(seq 30); do kill -0 "$BAG_PID" 2>/dev/null || break; sleep 0.1; done
fi
echo "ENTRYPOINT END: ros2 launch exited with code ${RC}${STOP_SIGNAL:+ after SIG${STOP_SIGNAL}}"
sleep 0.5  # let run_logtee write and the monitor fsync the last lines
sync -f "${RUN_DIR:-/workspace}" 2>/dev/null
exit "$RC"
