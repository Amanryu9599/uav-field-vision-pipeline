#!/bin/bash
# ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
# fix_mk15_network.sh — Fix MK15 controller → Jetson connectivity
#
# PROBLEM:
#   MK15 controller WiFi hotspot = 192.168.43.x (isolated)
#   SIYI air unit radio bridge  = 192.168.144.x
#   Controller browser CANNOT reach Jetson dashboard at 192.168.144.10
#
# The SIYI HM30 air unit acts as a bridge between the controller
# and the Jetson, but the controller's own WiFi hotspot is on a
# separate subnet. The controller screen/browser connects via
# the radio link, which IS on 192.168.144.x.
#
# SOLUTION OPTIONS:
#   1. Access dashboard via air unit's built-in HTTP proxy (if supported)
#   2. SSH into air unit and set up port forwarding
#   3. Connect a device to the MK15's WiFi and access from there
#   4. Use the controller's built-in browser pointing to 192.168.144.10
#
# This script sets up the Jetson side to be reachable.
# ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

set -e

CYAN='\033[0;36m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m'

echo -e "${CYAN}━━━ MK15 Network Diagnostics ━━━${NC}"
echo ""

# 1. Check Jetson network interface
echo -e "${CYAN}1. Jetson Network Interface:${NC}"
ip addr show enP8p1s0 2>/dev/null || echo "  enP8p1s0 not found!"
echo ""

# 2. Check if air unit is reachable
echo -e "${CYAN}2. Air Unit Connectivity:${NC}"
if ping -c 1 -W 2 192.168.144.11 &>/dev/null; then
    echo -e "  ${GREEN}✓ Air unit reachable at 192.168.144.11${NC}"
else
    echo -e "  ✗ Air unit NOT reachable — check cable/connection"
fi
echo ""

# 3. Check what ports the air unit exposes
echo -e "${CYAN}3. Air Unit Open Ports:${NC}"
for port in 22 80 554 5864 8554; do
    if timeout 2 bash -c "echo >/dev/tcp/192.168.144.11/$port" 2>/dev/null; then
        echo -e "  ${GREEN}✓ Port $port open${NC}"
    else
        echo "  ✗ Port $port closed"
    fi
done
echo ""

# 4. Check if dashboard is running
echo -e "${CYAN}4. Dashboard Status:${NC}"
if curl -s -o /dev/null -w "%{http_code}" http://localhost:8080 2>/dev/null | grep -q 200; then
    echo -e "  ${GREEN}✓ Dashboard running on port 8080${NC}"
else
    echo "  ✗ Dashboard not running"
fi
echo ""

# 5. Ensure Jetson is listening on all interfaces
echo -e "${CYAN}5. Ensuring dashboard binds to 0.0.0.0:${NC}"
if ss -tlnp | grep -q ":8080"; then
    echo -e "  ${GREEN}✓ Port 8080 is listening${NC}"
    ss -tlnp | grep ":8080"
else
    echo "  ✗ Port 8080 not listening — start the pipeline first"
fi
echo ""

# 6. Firewall check
echo -e "${CYAN}6. Firewall Check:${NC}"
if command -v ufw &>/dev/null; then
    STATUS=$(sudo ufw status 2>/dev/null | head -1)
    echo "  UFW: $STATUS"
    if echo "$STATUS" | grep -q "active"; then
        echo -e "  ${YELLOW}Adding firewall rule for port 8080...${NC}"
        sudo ufw allow 8080/tcp
        sudo ufw allow from 192.168.144.0/24
        echo -e "  ${GREEN}✓ Firewall rules added${NC}"
    fi
else
    echo "  No UFW installed — firewall not blocking"
fi
echo ""

# 7. Try SSH tunnel through air unit
echo -e "${CYAN}7. Air Unit SSH Access:${NC}"
echo "  Attempting to check if air unit SSH is accessible..."
if timeout 3 bash -c "echo >/dev/tcp/192.168.144.11/22" 2>/dev/null; then
    echo -e "  ${GREEN}✓ SSH port open on air unit${NC}"
    echo ""
    echo -e "${YELLOW}  You can try port forwarding through the air unit:${NC}"
    echo "  ssh root@192.168.144.11 -L 8080:192.168.144.10:8080"
    echo ""
    echo "  Or set up a reverse tunnel from Jetson:"
    echo "  ssh -R 8080:localhost:8080 root@192.168.144.11"
else
    echo "  ✗ SSH not available on air unit"
fi
echo ""

# 8. Instructions
echo -e "${CYAN}━━━ Connection Methods ━━━${NC}"
echo ""
echo "METHOD 1: Direct browser access (most likely to work)"
echo "  On MK15 controller browser, go to:"
echo -e "  ${GREEN}http://192.168.144.10:8080${NC}"
echo "  This works if the controller's radio link is on 192.168.144.x"
echo ""
echo "METHOD 2: Through air unit web interface"
echo "  The air unit at http://192.168.144.11:80 may have a"
echo "  proxy or tunnel feature. Check SIYI assistant app settings."
echo ""
echo "METHOD 3: Connect a laptop/phone to MK15 WiFi hotspot"
echo "  The MK15 creates a hotspot at 192.168.43.x"
echo "  From a connected device, you may need to manually route:"
echo "  sudo ip route add 192.168.144.0/24 via <mk15_gateway>"
echo ""
echo "METHOD 4: RTSP stream (for video feed on controller screen)"
echo "  If you just need video (not the full dashboard),"
echo "  set up an RTSP stream from Jetson and configure"
echo "  the SIYI app to receive rtsp://192.168.144.10:8554/live"
echo ""
echo -e "${YELLOW}NOTE: The controller screen browser IS on the 192.168.144.x"
echo -e "network via the radio link. Method 1 should work if the"
echo -e "dashboard is running and the Jetson interface is up.${NC}"
