#!/bin/bash
# ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
# switch_mode.sh — Clean mode switching for Jetson pipeline
# Usage:
#   ./switch_mode.sh pipeline   → GoPro + YOLO + Depth + Thermal
#   ./switch_mode.sh slam       → OAK-D + RTABMap SLAM
#   ./switch_mode.sh stop       → Kill everything
#   ./switch_mode.sh status     → Show current mode and memory
# ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

set -e

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

MODE_FILE="/tmp/.pipeline_mode"
LOG_DIR="/data/logs"
mkdir -p "$LOG_DIR"

# ─── Functions ────────────────────────────────────────

show_memory() {
    echo -e "${CYAN}── Memory ──${NC}"
    free -h | head -3
    echo ""
}

kill_all() {
    echo -e "${YELLOW}Stopping all pipeline processes...${NC}"

    # Kill ROS2 launch processes
    pkill -f "ros2 launch" 2>/dev/null || true
    sleep 1

    # Kill individual nodes
    pkill -f "capture_node" 2>/dev/null || true
    pkill -f "qc_node" 2>/dev/null || true
    pkill -f "thermal_node" 2>/dev/null || true
    pkill -f "yolo_node" 2>/dev/null || true
    pkill -f "depth_node" 2>/dev/null || true
    pkill -f "compositor_node" 2>/dev/null || true
    pkill -f "dashboard_node" 2>/dev/null || true
    pkill -f "oak_node" 2>/dev/null || true
    pkill -f "rtabmap" 2>/dev/null || true
    pkill -f "rgbd_odometry" 2>/dev/null || true
    pkill -f "static_transform_publisher" 2>/dev/null || true

    sleep 2

    # Clear ROS2 daemon
    ros2 daemon stop 2>/dev/null || true
    ros2 daemon start 2>/dev/null || true

    # Free GPU memory
    sync
    echo 3 > /proc/sys/vm/drop_caches 2>/dev/null || true

    echo -e "${GREEN}All processes stopped.${NC}"
    echo "stopped" > "$MODE_FILE"
    show_memory
}

start_pipeline() {
    echo -e "${CYAN}━━━ Starting PIPELINE Mode ━━━${NC}"
    echo -e "GoPro + YOLO (GPU) + Depth Anything V2 (CPU) + Thermal"
    echo -e "Dashboard: http://192.168.144.10:8080"
    echo ""

    kill_all

    echo -e "${GREEN}Launching pipeline nodes...${NC}"

    # Source ROS2
    source /opt/ros/humble/setup.bash
    source /home/rmb/ros2_ws/install/setup.bash

    # Launch with logging
    ros2 launch pipeline_nodes pipeline.launch.py \
        2>&1 | tee "$LOG_DIR/pipeline_$(date +%Y%m%d_%H%M%S).log" &

    echo "pipeline" > "$MODE_FILE"

    sleep 3
    echo ""
    echo -e "${GREEN}Pipeline mode running.${NC}"
    echo -e "Dashboard: ${CYAN}http://192.168.144.10:8080${NC}"
    echo -e "Start capture: ros2 topic pub /capture/trigger std_msgs/msg/Bool '{data: true}' --once"
    show_memory
}

start_slam() {
    echo -e "${CYAN}━━━ Starting SLAM Mode ━━━${NC}"
    echo -e "OAK-D S2 + RTABMap (visual odometry + mapping)"
    echo -e "Dashboard: http://192.168.144.10:8080"
    echo ""

    kill_all

    echo -e "${GREEN}Launching SLAM nodes...${NC}"

    # Source ROS2
    source /opt/ros/humble/setup.bash
    source /home/rmb/ros2_ws/install/setup.bash

    # Launch with logging
    ros2 launch pipeline_nodes slam.launch.py \
        2>&1 | tee "$LOG_DIR/slam_$(date +%Y%m%d_%H%M%S).log" &

    echo "slam" > "$MODE_FILE"

    sleep 3
    echo ""
    echo -e "${GREEN}SLAM mode running.${NC}"
    echo -e "Dashboard: ${CYAN}http://192.168.144.10:8080${NC}"
    echo -e "Watch map growth: ros2 topic echo /rtabmap/info | grep -E 'nodes|WM'"
    echo -e "${YELLOW}TIP: Move the OAK-D slowly for best SLAM results${NC}"
    show_memory
}

start_slam_lite() {
    echo -e "${CYAN}━━━ Starting SLAM LITE Mode ━━━${NC}"
    echo -e "OAK-D S2 + RTABMap (built-in odometry, lower memory)"
    echo -e "Use this if regular SLAM mode OOMs"
    echo ""

    kill_all

    echo -e "${GREEN}Launching SLAM LITE nodes...${NC}"

    source /opt/ros/humble/setup.bash
    source /home/rmb/ros2_ws/install/setup.bash

    ros2 launch pipeline_nodes slam_lite.launch.py \
        2>&1 | tee "$LOG_DIR/slam_lite_$(date +%Y%m%d_%H%M%S).log" &

    echo "slam_lite" > "$MODE_FILE"

    sleep 3
    echo ""
    echo -e "${GREEN}SLAM LITE mode running.${NC}"
    echo -e "Dashboard: ${CYAN}http://192.168.144.10:8080${NC}"
    echo -e "Watch map growth: ros2 topic echo /rtabmap/info | grep -E 'nodes|WM'"
    echo -e "${YELLOW}TIP: Move the OAK-D slowly for best SLAM results${NC}"
    show_memory
}

show_status() {
    current=$(cat "$MODE_FILE" 2>/dev/null || echo "unknown")
    echo -e "${CYAN}━━━ Pipeline Status ━━━${NC}"
    echo -e "Current mode: ${GREEN}$current${NC}"
    echo ""

    echo -e "${CYAN}── Active ROS2 Nodes ──${NC}"
    ros2 node list 2>/dev/null || echo "  (none or ROS2 not running)"
    echo ""

    echo -e "${CYAN}── Active Topics ──${NC}"
    ros2 topic list 2>/dev/null | head -20 || echo "  (none)"
    echo ""

    show_memory

    echo -e "${CYAN}── GPU Usage ──${NC}"
    if command -v tegrastats &> /dev/null; then
        timeout 2 tegrastats --interval 1000 2>/dev/null | head -1 || echo "  (tegrastats unavailable)"
    else
        echo "  tegrastats not available"
    fi
}

# ─── Main ─────────────────────────────────────────────

case "${1:-}" in
    pipeline)
        start_pipeline
        ;;
    slam)
        start_slam
        ;;
    slam_lite)
        start_slam_lite
        ;;
    stop)
        kill_all
        ;;
    status)
        show_status
        ;;
    *)
        echo "Usage: $0 {pipeline|slam|slam_lite|stop|status}"
        echo ""
        echo "  pipeline   — GoPro + YOLO + Depth Anything V2 + Thermal + Dashboard"
        echo "  slam       — OAK-D S2 + RTABMap SLAM (separate odom node)"
        echo "  slam_lite  — OAK-D S2 + RTABMap SLAM (built-in odom, less memory)"
        echo "  stop       — Kill all pipeline processes"
        echo "  status     — Show current mode, nodes, and memory"
        exit 1
        ;;
esac
