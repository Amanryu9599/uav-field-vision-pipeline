"""
Pipeline with:
- GoPro Hero 13 (RGB capture + YOLO + GPS)
- Depth Anything V2 (monocular depth from GoPro frames)
- OAK-D S2 (stereo RGB + metric depth + point cloud + SLAM)
- Thermal simulator (until real FLIR connected)
- RTABMap SLAM via OAK-D
- Dashboard + RViz2
Removed: odm_node, pointcloud_node, compositor_node
"""
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([

        # ── OAK-D S2 ─────────────────────────────────────────────
        Node(package='pipeline_nodes', executable='oak_node',
             name='oak_node', output='screen',
             parameters=[{
                 'rgb_fps':          5.0,
                 'depth_fps':        5.0,
                 'max_depth_m':      15.0,
                 'point_downsample':  6,
             }]),

        # ── Camera info (for RTABMap) ─────────────────────────────
        Node(package='pipeline_nodes', executable='camera_info_node',
             name='camera_info_node', output='screen',
             parameters=[{
                 'intrinsics_path': '/data/calibration/gopro_intrinsics.yaml',
                 'image_width':     1920,
                 'image_height':    1080,
             }]),

        # ── GoPro capture ─────────────────────────────────────────
        Node(package='pipeline_nodes', executable='capture_node',
             name='capture_node', output='screen',
             parameters=[{
                 'gopro_ip':    '10.5.5.9',
                 'flir_device': '/dev/video0',
                 'raw_rgb_dir': '/data/raw/rgb',
                 'raw_thm_dir': '/data/raw/thermal',
                 'interval_s':  2.5,
             }]),

        # ── QC filter ─────────────────────────────────────────────
        Node(package='pipeline_nodes', executable='qc_node',
             name='qc_node', output='screen',
             parameters=[{
                 'blur_thresh':   5.0,
                 'dark_thresh':   30.0,
                 'bright_thresh': 220.0,
             }]),

        # ── Thermal simulator (replace with thermal_node when FLIR connected)
        Node(package='pipeline_nodes', executable='thermal_simulator',
             name='thermal_simulator', output='screen',
             parameters=[{
                 'scene_type':  'outdoor',
                 'rate_hz':     1.0,
                 'save_sample': False,
             }]),

        # ── Thermal preprocessing ─────────────────────────────────
        Node(package='pipeline_nodes', executable='thermal_node',
             name='thermal_node', output='screen',
             parameters=[{
                 'ffc_path': '/data/calibration/flir_ffc.tiff',
             }]),

        # ── GPS injection ─────────────────────────────────────────
        Node(package='pipeline_nodes', executable='gps_node',
             name='gps_node', output='screen',
             parameters=[{'out_dir': '/data/preprocessed/rgb'}]),

        # ── YOLO detection ────────────────────────────────────────
        Node(package='pipeline_nodes', executable='yolo_node',
             name='yolo_node', output='screen',
             parameters=[{
                 'model_path':  'yolov8n.pt',
                 'conf_thresh':  0.45,
             }]),

        # ── Depth Anything V2 (monocular depth from GoPro) ────────
        Node(package='pipeline_nodes', executable='depth_node',
             name='depth_node', output='screen',
             parameters=[{
                 'model_path': '/data/calibration/models/depth_anything_v2_vits.pth',
                 'model_dir':  '/home/rmb/Depth-Anything-V2',
                 'use_cuda':   False,
             }]),

        # ── Dashboard ─────────────────────────────────────────────
        Node(package='pipeline_nodes', executable='dashboard_node',
             name='dashboard_node', output='screen',
             parameters=[{'port': 8080}]),
    ])
