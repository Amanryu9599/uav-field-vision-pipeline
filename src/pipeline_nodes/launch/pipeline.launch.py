"""
Pipeline Mode Launch — GoPro + YOLO + Depth Anything V2 + Thermal + Dashboard

Data flow:
  capture_node (GoPro WiFi) → /camera/rgb/raw
    → qc_node → /camera/rgb/filtered
      → gps_node → /camera/rgb/geotagged
        → yolo_node → /camera/rgb/clean + /detections/rgb
        → depth_node → /depth/colourmap
        → camera_info_node → /camera/camera_info
  thermal_simulator → /thermal/raw
    → thermal_node → /thermal/display
  compositor_node → /stream/composite (timer-based 2x2 grid)
  dashboard_node → HTTP :8080 (MJPEG streams + web UI)
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([

        # GoPro Hero 13 WiFi capture + FLIR V4L2
        Node(
            package='pipeline_nodes',
            executable='capture_node',
            name='capture_node',
            output='screen',
            parameters=[{
                'gopro_ip':    '10.5.5.9',
                'flir_device': '/dev/video0',
                'raw_rgb_dir': '/data/raw/rgb',
                'raw_thm_dir': '/data/raw/thermal',
                'interval_s':  2.5,
            }]
        ),

        # QC filter — low threshold for testing, raise to 80 for flight
        Node(
            package='pipeline_nodes',
            executable='qc_node',
            name='qc_node',
            output='screen',
            parameters=[{
                'blur_thresh':   5.0,
                'dark_thresh':   30.0,
                'bright_thresh': 220.0,
            }]
        ),

        # Thermal simulator — comment this out when real FLIR is connected
        Node(
            package='pipeline_nodes',
            executable='thermal_simulator',
            name='thermal_simulator',
            output='screen',
            parameters=[{
                'scene_type': 'outdoor',
                'rate_hz':    0.5,
                'save_sample': False,
            }]
        ),

        # Thermal preprocessing
        Node(
            package='pipeline_nodes',
            executable='thermal_node',
            name='thermal_node',
            output='screen',
            parameters=[{
                'planck_r1': 17497.771,
                'planck_r2': 0.012545258,
                'planck_b':  1428.0,
                'planck_f':  1.0,
                'planck_o':  -7340.0,
                'ffc_path':  '/data/calibration/flir_ffc.tiff',
            }]
        ),

        # GPS EXIF injection
        Node(
            package='pipeline_nodes',
            executable='gps_node',
            name='gps_node',
            output='screen',
            parameters=[{
                'out_dir': '/data/preprocessed/rgb',
            }]
        ),

        # Camera intrinsics (needed by RTABMap and depth processing)
        Node(
            package='pipeline_nodes',
            executable='camera_info_node',
            name='camera_info_node',
            output='screen',
            parameters=[{
                'image_width':  5568,
                'image_height': 4872,
                'frame_id':     'camera_rgb',
            }]
        ),

        # YOLOv8 moving object detection
        Node(
            package='pipeline_nodes',
            executable='yolo_node',
            name='yolo_node',
            output='screen',
            parameters=[{
                'engine_path': '/data/calibration/yolov8n_rgb.engine',
                'model_path':  'yolov8n.pt',
                'conf_thresh':  0.45,
                'clean_dir':   '/data/preprocessed/rgb_clean',
                'moving_dir':  '/data/rejected/rgb_moving',
            }]
        ),

        # Depth Anything V2
        Node(
            package='pipeline_nodes',
            executable='depth_node',
            name='depth_node',
            output='screen',
            parameters=[{
                'model_path': '/data/calibration/models/depth_anything_v2_vits.pth',
                'model_dir':  '/home/rmb/Depth-Anything-V2',
            }]
        ),

        # Compositor — timer-based, combines RGB+thermal+depth
        Node(
            package='pipeline_nodes',
            executable='compositor_node',
            name='compositor_node',
            output='screen',
            parameters=[{
                'rtsp_port': 8554,
                'alpha_thm': 0.35,
                'alpha_dep': 0.25,
            }]
        ),

        # Web dashboard (Flask)
        Node(
            package='pipeline_nodes',
            executable='dashboard_node',
            name='dashboard_node',
            output='screen',
            parameters=[{'port': 8080}]
        ),
    ])
