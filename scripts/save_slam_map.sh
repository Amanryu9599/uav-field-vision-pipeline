#!/bin/bash
# ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
# save_slam_map.sh — Save and export RTABMap SLAM data
#
# Saves the current RTABMap map database and exports
# point cloud in multiple formats for survey use.
#
# Usage:
#   ./save_slam_map.sh [name]
#   ./save_slam_map.sh site_survey_01
# ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

set -e

CYAN='\033[0;36m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m'

NAME="${1:-slam_$(date +%Y%m%d_%H%M%S)}"
SAVE_DIR="/data/slam_maps/$NAME"

mkdir -p "$SAVE_DIR"

echo -e "${CYAN}━━━ Saving SLAM Map: $NAME ━━━${NC}"
echo "Output: $SAVE_DIR"
echo ""

# 1. Save RTABMap database
echo -e "${CYAN}1. Saving RTABMap database...${NC}"
RTABMAP_DB="$HOME/.ros/rtabmap.db"
if [ -f "$RTABMAP_DB" ]; then
    cp "$RTABMAP_DB" "$SAVE_DIR/rtabmap.db"
    DB_SIZE=$(du -h "$SAVE_DIR/rtabmap.db" | cut -f1)
    echo -e "  ${GREEN}✓ Database saved ($DB_SIZE)${NC}"
else
    echo -e "  ${YELLOW}⚠ No rtabmap.db found — is SLAM mode running?${NC}"
fi

# 2. Export point cloud via rtabmap-export
echo -e "${CYAN}2. Exporting point cloud...${NC}"
if command -v rtabmap-export &>/dev/null && [ -f "$SAVE_DIR/rtabmap.db" ]; then
    # Export as PLY (widely compatible with survey software)
    rtabmap-export \
        --output "$SAVE_DIR/pointcloud.ply" \
        "$SAVE_DIR/rtabmap.db" 2>/dev/null && \
        echo -e "  ${GREEN}✓ PLY exported${NC}" || \
        echo -e "  ${YELLOW}⚠ PLY export failed${NC}"

    # Export as PCD (PCL format)
    rtabmap-export \
        --output "$SAVE_DIR/pointcloud.pcd" \
        --pcd \
        "$SAVE_DIR/rtabmap.db" 2>/dev/null && \
        echo -e "  ${GREEN}✓ PCD exported${NC}" || \
        echo -e "  ${YELLOW}⚠ PCD export failed${NC}"
else
    echo -e "  ${YELLOW}⚠ rtabmap-export not available or no database${NC}"
fi

# 3. Save latest JSON point cloud (Three.js format)
echo -e "${CYAN}3. Saving web point cloud data...${NC}"
if [ -f /data/latest_pointcloud.json ]; then
    cp /data/latest_pointcloud.json "$SAVE_DIR/pointcloud_web.json"
    echo -e "  ${GREEN}✓ Web point cloud saved${NC}"
fi

# 4. Save RTABMap info
echo -e "${CYAN}4. Saving map metadata...${NC}"
source /opt/ros/humble/setup.bash
source /home/rmb/ros2_ws/install/setup.bash

# Get map info if available
timeout 5 ros2 topic echo /rtabmap/info --once 2>/dev/null > "$SAVE_DIR/map_info.txt" || true
echo "Saved: $(date)" >> "$SAVE_DIR/map_info.txt"
echo -e "  ${GREEN}✓ Metadata saved${NC}"

# 5. Summary
echo ""
echo -e "${CYAN}━━━ Map Saved ━━━${NC}"
echo "Location: $SAVE_DIR"
ls -lh "$SAVE_DIR/"
echo ""
echo "Files:"
echo "  rtabmap.db         — Full RTABMap database (reload with rtabmap-databaseViewer)"
echo "  pointcloud.ply     — Point cloud for survey software (CloudCompare, MeshLab)"
echo "  pointcloud.pcd     — Point cloud for PCL processing"
echo "  pointcloud_web.json — Three.js compatible for web viewer"
echo "  map_info.txt       — Map statistics"
echo ""
echo -e "${GREEN}Copy to your workstation:${NC}"
echo "  scp -r rmb@192.168.144.10:$SAVE_DIR ."
