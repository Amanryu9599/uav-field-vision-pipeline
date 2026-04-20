# UAV Field Vision Pipeline

**Onboard Image Processing in UAV and Its Real-Time Transmission to the Ground Station**

> Multi-sensor edge AI pipeline running on NVIDIA Jetson Orin Nano (8GB) for aerial survey, inspection, and real-time monitoring via SIYI MK15 ground controller.

---

## Overview

This project implements a complete onboard vision pipeline for UAVs that:

- Captures high-resolution images from **GoPro Hero 13** via WiFi HTTP API
- Runs **YOLOv8** object detection with bounding boxes and class labels
- Generates **monocular depth maps** using Depth Anything V2
- Processes **thermal imagery** from FLIR Vue Pro (with built-in simulator)
- Performs **visual SLAM** and 3D point cloud mapping using OAK-D S2 + RTABMap
- Streams all outputs to a **web dashboard** accessible from the SIYI MK15 ground controller over a digital radio link

Everything runs on the Jetson Orin Nano with only 7.4GB of unified RAM, managed through two mutually exclusive operating modes.

---

## System Architecture

```
┌─────────────────────────────────────────────────────────────┐
│                    JETSON ORIN NANO 8GB                      │
│                                                             │
│  MODE A: PIPELINE                                           │
│  ┌──────────┐  ┌──────┐  ┌──────┐  ┌───────────┐          │
│  │ GoPro    │→│ QC   │→│ GPS  │→│ YOLO      │          │
│  │ capture  │  │filter│  │ tag  │  │ detect    │          │
│  └──────────┘  └──────┘  └──────┘  └─────┬─────┘          │
│  ┌──────────┐  ┌────────────────┐        │               │
│  │ Thermal  │  │ Depth Anything │        ▼               │
│  │ sim/real │  │ V2 (CPU)       │  ┌──────────┐          │
│  └──────────┘  └────────────────┘  │Dashboard │          │
│                                     │ :8080    │          │
│  MODE B: SLAM                       └────┬─────┘          │
│  ┌──────────┐  ┌────────────┐           │               │
│  │ OAK-D S2 │→│ RTABMap    │           │               │
│  │ RGB+Depth│  │ SLAM       │           │               │
│  └──────────┘  └────────────┘           │               │
├─────────────────────────────────────────┼───────────────────┤
│                    Ethernet             │                   │
│              ┌──────────────┐           │                   │
│              │ SIYI HM30    │←──────────┘                   │
│              │ Air Unit     │                               │
│              └──────┬───────┘                               │
│                     │ radio                                 │
│              ┌──────▼───────┐                               │
│              │ SIYI MK15    │                               │
│              │ Controller   │                               │
│              └──────────────┘                               │
└─────────────────────────────────────────────────────────────┘
```

---

## Hardware Requirements

| Component | Specification | Weight | Power |
|-----------|--------------|--------|-------|
| NVIDIA Jetson Orin Nano | 8GB, 6-core ARM, 1024-core GPU | 158g | 7–25W |
| GoPro Hero 13 Black | 27MP, WiFi API, GPS | 154g | 3–5W |
| FLIR Vue Pro 640 | 640×512, 14-bit radiometric | 113g | 1.2W |
| Luxonis OAK-D S2 | IMX296, stereo depth 0.7–11m | ~97g | 3–5W |
| SIYI HM30 Air Unit | Ethernet bridge, 15km range | 100g | 3.2W |
| SIYI MK15 Controller | 7" 1080p, Android, Chromium | Ground | Ground |
| **Total Payload** | | **~968g** | **~21W typical** |

---

## Software Stack

| Layer | Technology | Version |
|-------|-----------|---------|
| OS | Ubuntu 22.04 (JetPack) | L4T 36.x |
| Middleware | ROS2 Humble | Hawksbill |
| Object Detection | YOLOv8n (Ultralytics) | 8.x |
| Depth Estimation | Depth Anything V2 (ViT-S) | v2 |
| Visual SLAM | RTABMap | 0.21.x |
| Stereo Camera SDK | DepthAI | 3.5.0 |
| Web Dashboard | Flask | 2.x |
| Computer Vision | OpenCV (CUDA build) | 4.x |
| Deep Learning | PyTorch (Jetson wheel) | 2.x |

---

## ROS2 Node Descriptions

### Sensing Nodes

| Node | Description |
|------|-------------|
| `capture_node` | Connects to GoPro Hero 13 via WiFi HTTP API (10.5.5.9). Triggers photo capture, waits for new JPEG, downloads full 27MP image. Also captures FLIR frames via V4L2. Stays paused until `/capture/trigger` receives `True`. |
| `thermal_node` | Converts raw 16-bit FLIR radiometric data to Celsius temperatures using the Planck radiation equation (R1=17497.771, R2=0.012545258, B=1428.0). Outputs calibrated temperature map and INFERNO colourmap. |
| `thermal_simulator` | Generates synthetic 16-bit thermal frames simulating outdoor/indoor/drone scenes. Publishes on `/thermal/raw` at configurable rate. Use when real FLIR is not connected. |
| `oak_node` | Interfaces with OAK-D S2 via DepthAI v3 API. Publishes RGB, stereo depth, point cloud, and camera intrinsics. Requires explicit left/right camera linking for stereo (DepthAI v3 requirement). |

### Processing Nodes

| Node | Description |
|------|-------------|
| `qc_node` | Quality control filter. Computes Laplacian variance (blur) and mean brightness. Rejects blurry (< threshold) or improperly exposed frames. Publishes clean frames on `/camera/rgb/filtered`. |
| `gps_node` | Interpolates GPS coordinates from GoPro's NavSatFix stream and embeds them as EXIF metadata using `exiftool`. Publishes geotagged images on `/camera/rgb/geotagged`. |
| `yolo_node` | Runs YOLOv8n object detection. Resizes images to 640px for inference. Publishes `Detection2DArray` messages. Filters frames containing moving objects (persons, vehicles, animals) to prevent photogrammetric artefacts. |
| `depth_node` | Runs Depth Anything V2 (ViT-Small, 24.8M params) on CPU. Inputs resized to 518×518, normalised with ImageNet statistics. Outputs relative depth map with MAGMA colourmap. ~15–17s per frame on CPU. |
| `camera_info_node` | Publishes `sensor_msgs/CameraInfo` with GoPro Hero 13 intrinsics (fx=2800, default). All numeric fields must be explicit Python `float` values (not `int`). Required by RTABMap. |

### Output Nodes

| Node | Description |
|------|-------------|
| `compositor_node` | Timer-based (2s) compositor. Collects latest frame from RGB, thermal, and depth streams. Overlays YOLO detections. Outputs composite with thermal corner-insert and depth overlay. Also attempts RTSP via GStreamer. |
| `dashboard_node` | Flask web application serving MJPEG video streams, pipeline status, GPS map, and interactive controls on port 8080. Accessible from MK15 controller browser via air unit Ethernet bridge. |
| `odm_node` | Collects every Nth clean frame for OpenDroneMap 3D reconstruction preview. |
| `rtsp_server_node` | RTSP video server for streaming to SIYI MK15 video input. |
| `pointcloud_node` | Exports accumulated SLAM point cloud maps in PLY/PCD formats for survey software (CloudCompare, MeshLab). |

### System Nodes

| Node | Description |
|------|-------------|
| `power_node` | Manages Jetson power modes (15W / 25W). |

---

## Operating Modes

The 7.4GB RAM constraint requires two mutually exclusive modes:

### Pipeline Mode (~4.3 GB)
```
GoPro → QC → GPS → YOLO → Depth → Thermal → Compositor → Dashboard
```
For live monitoring: object detection, depth estimation, thermal imaging.

### SLAM Mode (~2.8 GB)
```
OAK-D S2 → RTABMap (visual odometry + mapping) → Dashboard
```
For survey: 3D point cloud generation and SLAM mapping.

**Never run both modes simultaneously** — this exhausts RAM and triggers OOM kills.

---

## Installation

### Prerequisites

- NVIDIA Jetson Orin Nano with JetPack (Ubuntu 22.04, L4T 36.x)
- ROS2 Humble installed (`/opt/ros/humble/`)
- OpenCV built from source with CUDA support (do NOT pip install opencv-python)
- PyTorch installed from NVIDIA Jetson wheel (do NOT use generic pip torch)

### Step 1: Clone the Repository

```bash
cd ~
git clone https://github.com/YOUR_USERNAME/uav-field-vision-pipeline.git
cd uav-field-vision-pipeline
```

### Step 2: Set Up Data Directories

```bash
sudo mkdir -p /data/{raw/rgb,raw/thermal,preprocessed/rgb,preprocessed/rgb_clean,rejected/rgb,rejected/rgb_moving,calibration/models,logs,slam_maps,odm_preview}
sudo chown -R $(whoami):$(whoami) /data
```

### Step 3: Install Python Dependencies

```bash
# CRITICAL: setuptools must be 58.2.0 for colcon compatibility
pip3 install setuptools==58.2.0 --break-system-packages

# Ultralytics WITHOUT pulling wrong opencv/torch
pip3 install ultralytics --no-deps --break-system-packages

# Other safe dependencies
pip3 install requests flask pyyaml --break-system-packages
```

> **Warning:** Never run `pip install opencv-python` or `pip install torch` — these will overwrite your CUDA-enabled builds and break everything.

### Step 4: Download Depth Anything V2 Model

```bash
# Clone Depth Anything V2 repository
cd ~
git clone https://github.com/DepthAnything/Depth-Anything-V2.git

# Download ViT-Small weights
mkdir -p /data/calibration/models
wget -O /data/calibration/models/depth_anything_v2_vits.pth \
  https://huggingface.co/depth-anything/Depth-Anything-V2-Small/resolve/main/depth_anything_v2_vits.pth
```

### Step 5: Build the ROS2 Workspace

```bash
cd ~/uav-field-vision-pipeline

# Source ROS2
source /opt/ros/humble/setup.bash

# Build
colcon build --packages-select pipeline_nodes

# Verify executables
source install/setup.bash
ros2 pkg executables pipeline_nodes
```

You should see all nodes listed: `capture_node`, `qc_node`, `yolo_node`, `depth_node`, etc.

> **Troubleshooting:** If executables install to `bin/` instead of `lib/pipeline_nodes/`, ensure `setup.cfg` exists with:
> ```ini
> [install]
> install_scripts=$base/lib/pipeline_nodes
> ```

### Step 6: Configure Network (for SIYI MK15)

```bash
# Set static IP on Ethernet interface for air unit connection
sudo nmcli con add type ethernet con-name mk15-link ifname enP8p1s0 ip4 192.168.144.10/24 autoconnect yes
sudo nmcli con up mk15-link

# Open firewall for dashboard
sudo ufw allow 8080/tcp
sudo ufw allow from 192.168.144.0/24
```

### Step 7: Add Shell Aliases (optional)

```bash
echo '
# UAV Pipeline aliases
source /opt/ros/humble/setup.bash
source ~/uav-field-vision-pipeline/install/setup.bash
alias pipeline="~/uav-field-vision-pipeline/scripts/switch_mode.sh pipeline"
alias slam="~/uav-field-vision-pipeline/scripts/switch_mode.sh slam"
alias stop-all="~/uav-field-vision-pipeline/scripts/switch_mode.sh stop"
alias pstatus="~/uav-field-vision-pipeline/scripts/switch_mode.sh status"
' >> ~/.bashrc
source ~/.bashrc
```

---

## Usage

### Quick Start — Pipeline Mode

```bash
# Source workspace
source ~/uav-field-vision-pipeline/install/setup.bash

# Launch pipeline (GoPro + YOLO + Depth + Thermal + Dashboard)
ros2 launch pipeline_nodes pipeline.launch.py

# In a new terminal — start GoPro capture
source ~/uav-field-vision-pipeline/install/setup.bash
ros2 topic pub /capture/trigger std_msgs/msg/Bool '{data: true}' --once

# Open dashboard
# From Jetson:  http://localhost:8080
# From MK15:    http://192.168.144.10:8080
```

### Quick Start — SLAM Mode

```bash
# Launch SLAM (OAK-D S2 + RTABMap)
ros2 launch pipeline_nodes pipeline_slam.launch.py

# Monitor map growth
ros2 topic echo /rtabmap/info | grep -E 'nodes|WM'

# Save map when done
./scripts/save_slam_map.sh my_survey_01
```

### Stop Everything

```bash
ros2 topic pub /capture/trigger std_msgs/msg/Bool '{data: false}' --once
# Then Ctrl+C in the launch terminal
```

### Using the Mode Switcher Script

```bash
./scripts/switch_mode.sh pipeline    # Start pipeline mode
./scripts/switch_mode.sh slam        # Start SLAM mode
./scripts/switch_mode.sh stop        # Kill all nodes
./scripts/switch_mode.sh status      # Show current status + memory
```

---

## Topic Map

### Pipeline Mode

```
/camera/rgb/raw          ← capture_node (5568×4872 BGR8)
/camera/rgb/filtered     ← qc_node
/camera/rgb/geotagged    ← gps_node
/camera/rgb/clean        ← yolo_node (moving objects filtered)
/detections/rgb          ← yolo_node (Detection2DArray)
/depth/image             ← depth_node (32FC1 relative)
/depth/colourmap         ← depth_node (BGR8 MAGMA)
/thermal/raw             ← capture_node or thermal_simulator (16UC1)
/thermal/celsius         ← thermal_node (32FC1)
/thermal/display         ← thermal_node (BGR8 INFERNO)
/stream/composite        ← compositor_node
/camera/camera_info      ← camera_info_node (CameraInfo)
/gopro/gps               ← capture_node (NavSatFix)
/capture/trigger         → capture_node (Bool: start/stop)
/pipeline/status         ← all nodes (JSON status)
```

### SLAM Mode

```
/oak/rgb                 ← oak_node (BGR8 1280×720)
/oak/depth               ← oak_node (32FC1 metres)
/oak/depth_colour        ← oak_node (BGR8 MAGMA)
/oak/points              ← oak_node (PointCloud2)
/oak/camera_info         ← oak_node (CameraInfo)
/rtabmap/cloud_map       ← rtabmap (accumulated map)
/rtabmap/odom            ← rtabmap (nav_msgs/Odometry)
```

---

## Project Structure

```
uav-field-vision-pipeline/
├── README.md
├── LICENSE
├── .gitignore
│
├── src/pipeline_nodes/           # ROS2 package
│   ├── package.xml
│   ├── setup.py
│   ├── setup.cfg
│   ├── resource/pipeline_nodes
│   │
│   ├── pipeline_nodes/           # Node source code
│   │   ├── __init__.py
│   │   ├── capture_node.py       # GoPro WiFi + FLIR capture
│   │   ├── qc_node.py            # Blur/brightness filter
│   │   ├── gps_node.py           # GPS EXIF injection
│   │   ├── camera_info_node.py   # CameraInfo publisher
│   │   ├── yolo_node.py          # YOLOv8 detection
│   │   ├── depth_node.py         # Depth Anything V2
│   │   ├── thermal_node.py       # FLIR Planck conversion
│   │   ├── thermal_simulator.py  # Synthetic thermal frames
│   │   ├── compositor_node.py    # Multi-stream compositor
│   │   ├── dashboard_node.py     # Flask web dashboard
│   │   ├── oak_node.py           # OAK-D S2 stereo camera
│   │   ├── power_node.py         # Jetson power management
│   │   ├── odm_node.py           # OpenDroneMap export
│   │   ├── rtsp_server_node.py   # RTSP streaming
│   │   └── pointcloud_node.py    # Point cloud export
│   │
│   ├── launch/
│   │   ├── pipeline.launch.py        # Pipeline mode
│   │   ├── pipeline_oak.launch.py    # Pipeline + OAK-D
│   │   ├── pipeline_slam.launch.py   # SLAM mode
│   │   ├── pipeline_test.launch.py   # Testing
│   │   ├── rtabmap.launch.py         # RTABMap standalone
│   │   ├── rviz.launch.py            # RViz pipeline
│   │   └── rviz_slam.launch.py       # RViz SLAM
│   │
│   ├── config/                   # YAML configuration files
│   └── rviz/                     # RViz configuration files
│
├── scripts/
│   ├── switch_mode.sh            # Mode switcher
│   ├── fix_mk15_network.sh       # Network diagnostics
│   └── save_slam_map.sh          # SLAM map export
│
└── docs/
    └── STATUS_REPORT_v1.0.md     # Version control status report
```

---

## Configuration

### GoPro Settings

The GoPro must be in **Photo mode** (preset ID 786432) and connected to the Jetson via WiFi (AP at `10.5.5.9`).

### QC Thresholds

Adjust blur threshold in the launch file:
- **Indoor testing:** `blur_thresh: 5.0`
- **Flight operations:** `blur_thresh: 80.0`

### Memory Budget

| Component | Pipeline Mode | SLAM Mode |
|-----------|:---:|:---:|
| Ubuntu + ROS2 | 1.2 GB | 1.2 GB |
| YOLOv8n | 0.8 GB | — |
| Depth Anything V2 | 1.5 GB | — |
| Thermal + QC + GPS | 0.5 GB | — |
| Dashboard + Capture | 0.3 GB | 0.3 GB |
| OAK-D Node | — | 0.5 GB |
| RTABMap | — | 0.8 GB |
| **Total** | **4.3 GB** | **2.8 GB** |
| **Free (of 7.4 GB)** | **3.1 GB** | **4.6 GB** |

---

## Known Issues & Fixes Applied

| Issue | Root Cause | Fix |
|-------|-----------|-----|
| `camera_info_node` AssertionError on `r` field | ROS2 CameraInfo requires explicit `float`, not `int` | Changed `[1,0,0...]` to `[1.0,0.0,0.0...]` |
| RTABMap crash: `kpt.x=1294 > width=1280` | ORB features detected at image edge | `Vis/BorderSize: 15` in launch params |
| OAK-D S2: `StereoDepth input left must be connected` | DepthAI v3 requires explicit camera linking | Added `cam_left.build(CAM_B)` + `.link(stereo.left)` |
| Executables install to `bin/` not `lib/pkg/` | Missing `setup.cfg` for colcon | Added `install_scripts=$base/lib/pipeline_nodes` |
| `setup.py` indentation error | `oak_node` and `rtsp_server_node` lines misaligned | Fixed indentation in entry_points |
| `package.xml` invalid email | `rmb@local` rejected by colcon validator | Changed to valid email format |

---

## Performance

| Metric | Current | Optimised (planned) |
|--------|---------|-------------------|
| GoPro capture | 8–12 s/frame | ~0.1s (webcam mode) |
| YOLO inference | 2–5 s (CPU) | ~20 ms (GPU) |
| Depth inference | 15–17 s (CPU) | On-demand only |
| Thermal processing | <50 ms | <50 ms |
| End-to-end | 25–35 s | <1 s (projected) |
| Dashboard latency | <500 ms | <500 ms |

---

## Contributing

1. Fork the repository
2. Create a feature branch (`git checkout -b feature/your-feature`)
3. Commit your changes (`git commit -m 'Add your feature'`)
4. Push to the branch (`git push origin feature/your-feature`)
5. Open a Pull Request

---

## Critical Rules

> These are hard-won lessons. Violating any of these will break the system.

1. **NEVER** `pip install opencv-python` — destroys the CUDA build
2. **NEVER** install PyTorch from generic pip — use NVIDIA Jetson wheel only
3. `setuptools` **MUST** be `58.2.0` for `colcon` compatibility
4. `ultralytics`: install with `--no-deps` flag
5. Network interface is `enP8p1s0` (NOT `eth0`)
6. CameraInfo `k`/`d`/`r`/`p` fields must be explicit Python `float` values
7. DepthAI v3: `Device()` first, `Pipeline(device)` inside context
8. OAK-D stereo needs explicit `cam_left` + `cam_right` creation and linking

---

## License

This project is licensed under the MIT License — see [LICENSE](LICENSE) for details.

---

## Acknowledgements

- NVIDIA for Jetson Orin Nano and JetPack SDK
- Ultralytics for YOLOv8
- Luxonis for OAK-D S2 and DepthAI
- IntroLab for RTABMap
- SIYI Technology for MK15/HM30 communication system
- Yang et al. for Depth Anything V2
- Open Robotics for ROS2 Humble
