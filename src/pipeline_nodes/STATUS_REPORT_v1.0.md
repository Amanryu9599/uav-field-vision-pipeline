# JETSON FIELD VISION PIPELINE — VERSION CONTROL SNAPSHOT

## Version: v1.0-restored
## Date: April 18, 2026
## Status: WORKING ✓ (slow performance)

---

## 1. WHAT'S WORKING RIGHT NOW

| Component | Status | Notes |
|-----------|--------|-------|
| GoPro WiFi Capture | ✓ Working | Takes photos via HTTP API at 10.5.5.9 |
| QC Filter | ✓ Working | Blur/brightness rejection, threshold=5.0 for indoor |
| GPS Node | ✓ Working | EXIF geotagging with exiftool |
| YOLO Detection | ✓ Working | YOLOv8n on CPU, bounding boxes + labels |
| Depth Anything V2 | ✓ Working | CPU inference, MAGMA colormap |
| Thermal Simulator | ✓ Working | Synthetic FLIR frames on /thermal/raw |
| Thermal Node | ✓ Working | Planck conversion + INFERNO colormap |
| Compositor | ✓ Working | Timer-based 2x2 composite + RTSP attempt |
| Camera Info | ✓ Working | Fixed float assertion, publishes intrinsics |
| Dashboard (Flask) | ✓ Working | MJPEG streams + GPS map + 3D viewer on :8080 |
| Capture Trigger | ✓ Working | /capture/trigger Bool topic |

## 2. WHAT WAS FIXED IN THIS SESSION

| Fix | Problem | Solution |
|-----|---------|----------|
| camera_info_node | `r` field AssertionError: values must be float | Changed `[1,0,0...]` to `[1.0,0.0,0.0...]` |
| setup.py | Indentation error on oak_node/rtsp_server_node lines | Fixed indentation to match other entries |
| setup.cfg | Executables installed to bin/ instead of lib/pkg/ | Added setup.cfg with install_scripts path |
| package.xml | Invalid email + `<n>` typo | Fixed email and tag name |
| pipeline.launch.py | power_node and odm_node missing/broken | Removed both, added compositor + camera_info |
| OAK-D stereo | StereoDepth left/right inputs not connected | Added left+right camera build() + link() |
| RTABMap keypoint crash | kpt.x=1294 > image_width=1280 | Added Vis/BorderSize=15 (in slam launch) |

## 3. KNOWN ISSUES

- Pipeline is VERY SLOW (see performance analysis below)
- MK15 controller cannot access dashboard (networking not configured)
- RTABMap SLAM WM stuck at 1 (not tested since restore)
- RTSP stream in compositor may not work (gst pipeline)
- OAK-D node not part of pipeline launch (separate slam mode only)
- No FLIR hardware connected (simulator only)

## 4. FILE INVENTORY

### Nodes (16 files):
```
pipeline_nodes/
├── capture_node.py        # GoPro WiFi API capture
├── qc_node.py             # Blur/brightness quality control
├── gps_node.py            # GPS EXIF injection
├── camera_info_node.py    # CameraInfo publisher (FIXED)
├── yolo_node.py           # YOLOv8 detection
├── depth_node.py          # Depth Anything V2
├── thermal_node.py        # FLIR raw → celsius → colormap
├── thermal_simulator.py   # Synthetic thermal frames
├── compositor_node.py     # Timer-based composite + RTSP
├── dashboard_node.py      # Flask web dashboard
├── oak_node.py            # OAK-D S2 stereo camera
├── power_node.py          # Power management
├── odm_node.py            # OpenDroneMap preview
├── pointcloud_node.py     # Point cloud processing
├── rtsp_server_node.py    # RTSP video server
└── __init__.py
```

### Launch Files (7 files):
```
launch/
├── pipeline.launch.py       # Main pipeline mode (UPDATED)
├── pipeline_oak.launch.py   # Pipeline + OAK-D
├── pipeline_slam.launch.py  # SLAM mode
├── pipeline_test.launch.py  # Testing
├── rtabmap.launch.py        # RTABMap standalone
├── rviz.launch.py           # RViz for pipeline
└── rviz_slam.launch.py      # RViz for SLAM
```

### Data Flow:
```
capture_node (GoPro WiFi, 2.5s interval)
  → /camera/rgb/raw (5568x4872 BGR8)
    → qc_node (blur check)
      → /camera/rgb/filtered
        → gps_node (EXIF tag + save)
          → /camera/rgb/geotagged
            → yolo_node (CPU, resize to 640) → /detections/rgb + /camera/rgb/clean
            → depth_node (CPU, resize to 518x518) → /depth/colourmap
            → camera_info_node → /camera/camera_info

thermal_simulator (0.5Hz) → /thermal/raw (640x512 16UC1)
  → thermal_node (Planck conversion) → /thermal/display (BGR8 INFERNO)

compositor_node (2s timer) → /stream/composite
dashboard_node (Flask :8080) → MJPEG streams + web UI
```

---

## 5. PERFORMANCE ANALYSIS — WHY IT'S SLOW

### Current Bottlenecks (in order of severity):

#### A. GoPro Capture Loop (~8-12 seconds per frame)
- Shutter trigger: ~0.4s
- Wait for file to appear: ~3-6s (polling every 0.5s, up to 20 attempts)
- Download full 5568x4872 JPEG over WiFi: ~2-4s
- This is the #1 bottleneck — everything downstream waits for this

#### B. Image Size (5568x4872 = 27 megapixels)
- Every node receives and processes 27MP images
- QC node runs Laplacian on full resolution
- GPS node copies full image + runs exiftool
- YOLO resizes to 640 (wasteful to send 27MP just to resize)
- Depth resizes to 518x518 (same waste)
- All this copying/serialization through ROS2 topics is expensive

#### C. YOLO on CPU (~2-5 seconds per frame)
- Running on CPU to "avoid OOM with depth_node"
- But depth_node is also on CPU, so GPU is completely idle!
- YOLOv8n on GPU would be ~20ms instead of ~2-5s

#### D. Depth Anything V2 on CPU (~15-17 seconds per frame)
- Heaviest single operation in the pipeline
- CPU-bound, single-threaded
- Blocks everything else while running

#### E. Compositor runs every 2 seconds
- Creates composite even when no new frames exist
- Copies and resizes images repeatedly

### Total per-frame latency: ~25-35 seconds

---

## 6. PERFORMANCE OPTIMIZATION RECOMMENDATIONS

### Quick Wins (no architecture change):

#### 1. Resize early, publish small
Instead of sending 27MP through every topic, resize ONCE in capture_node:
```python
# In capture_node, after downloading:
img_small = cv2.resize(img, (1920, 1680))  # or even (1280, 1120)
# Publish small version for processing
# Save full resolution to disk only
```
**Expected speedup: 3-5x** for QC, GPS, serialization

#### 2. Move YOLO back to GPU
YOLO and Depth don't run simultaneously (they trigger on the same frame sequentially).
At 0.2Hz capture rate, GPU has plenty of idle time between frames.
```python
# In yolo_node:
self.model.to('cuda')  # instead of 'cpu'
```
**Expected speedup: 100x** for YOLO (2s → 20ms)

#### 3. Skip depth when not needed
Add a parameter to enable/disable depth processing.
For live monitoring, you usually just want YOLO detections.
Run depth only when saving for survey:
```python
# Add parameter
self.declare_parameter('enabled', True)
if not self.get_parameter('enabled').value:
    return
```
**Expected speedup: eliminates 15-17s** when disabled

#### 4. Use GoPro video stream instead of photo capture
Instead of: trigger photo → wait → download JPEG
Use: `http://10.5.5.9:8080/gopro/camera/stream/start` for live preview
Or use webcam mode: `http://10.5.5.9/gopro/webcam/start`
```
GoPro webcam mode gives 1080p at 30fps via USB or WiFi
Much faster than photo-download loop
```
**Expected speedup: 10x** (continuous 1080p vs 8-12s per 27MP photo)

#### 5. On-demand processing
Don't process every frame automatically. Instead:
- Dashboard shows live preview (low-res, no AI)
- User clicks "Analyze" button to run YOLO+Depth on current frame
- Or set interval: "Process every Nth frame"

### Architecture Changes (bigger effort):

#### 6. Two-resolution pipeline
```
capture_node → /camera/rgb/full (5568x4872, saved to disk only)
             → /camera/rgb/preview (1280x720, published for processing)
```
All nodes subscribe to preview. Full resolution only for disk saves.

#### 7. Async depth processing
Run depth_node in a separate process that doesn't block the main pipeline.
It processes frames from a queue and publishes when ready.
Dashboard shows "Depth: processing..." until result arrives.

#### 8. Eliminate unnecessary nodes for live view
For live monitoring on MK15, you only need:
- capture_node (or GoPro webcam stream)
- yolo_node (GPU, fast)
- dashboard_node
Skip: qc, gps, depth, thermal, compositor
Add them back only for survey/recording mode.

---

## 7. NEXT PRIORITY: MK15 AIR UNIT CONNECTION

### Current Network Setup:
```
Jetson (192.168.144.10) ←ethernet→ SIYI Air Unit (192.168.144.11) ←radio→ MK15 Controller
```

### Steps to Connect:
1. Verify Jetson ethernet interface is up with correct IP
2. Verify air unit is reachable from Jetson
3. Open firewall for port 8080
4. Test from MK15 browser: http://192.168.144.10:8080
5. If MK15 browser can't reach it, investigate air unit routing

### Dashboard Requirements for MK15:
- MK15 screen resolution: 1920x1080 (7-inch)
- Browser: likely Chromium-based
- Connection: limited bandwidth over radio link
- MJPEG streams must be LOW resolution (640x360 max)
- Dashboard must be lightweight (no heavy JS libraries if possible)

---

## 8. RECOMMENDED NEXT STEPS (in order)

1. **Connect MK15** — get dashboard visible on controller browser
2. **Resize early** — publish 1280x720 instead of 27MP through pipeline
3. **Move YOLO to GPU** — instant 100x speedup on detection
4. **Make depth optional** — skip unless explicitly requested
5. **Test GoPro webcam mode** — continuous 1080p instead of photo loop
6. **Optimize dashboard** — reduce MJPEG quality/resolution for radio link
7. **Test SLAM mode** — with OAK-D stereo fix applied
