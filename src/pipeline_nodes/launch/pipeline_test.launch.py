from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([

        Node(package='pipeline_nodes', executable='capture_node',
             name='capture_node', output='screen',
             parameters=[{
                 'gopro_ip':    '10.5.5.9',
                 'flir_device': '/dev/video0',
                 'raw_rgb_dir': '/data/raw/rgb',
                 'raw_thm_dir': '/data/raw/thermal',
                 'interval_s':  2.5,
             }]),

        Node(package='pipeline_nodes', executable='qc_node',
             name='qc_node', output='screen',
             parameters=[{
                 'blur_thresh':   5.0,
                 'dark_thresh':   30.0,
                 'bright_thresh': 220.0,
             }]),

        Node(package='pipeline_nodes', executable='thermal_simulator',
             name='thermal_simulator', output='screen',
             parameters=[{
                 'scene_type':  'outdoor',
                 'rate_hz':     0.5,
                 'save_sample': False,
             }]),

        Node(package='pipeline_nodes', executable='thermal_node',
             name='thermal_node', output='screen',
             parameters=[{'ffc_path':'/data/calibration/flir_ffc.tiff'}]),

        Node(package='pipeline_nodes', executable='gps_node',
             name='gps_node', output='screen',
             parameters=[{'out_dir':'/data/preprocessed/rgb'}]),

        Node(package='pipeline_nodes', executable='yolo_node',
             name='yolo_node', output='screen',
             parameters=[{
                 'model_path':  'yolov8n.pt',
                 'conf_thresh':  0.45,
             }]),

        Node(package='pipeline_nodes', executable='depth_node',
             name='depth_node', output='screen',
             parameters=[{
                 'model_path': '/data/calibration/models/depth_anything_v2_vits.pth',
                 'model_dir':  '/home/rmb/Depth-Anything-V2',
             }]),

        Node(package='pipeline_nodes', executable='compositor_node',
             name='compositor_node', output='screen',
             parameters=[{
                 'rtsp_port': 8554,
                 'alpha_thm': 0.35,
                 'alpha_dep': 0.25,
             }]),

        Node(package='pipeline_nodes', executable='pointcloud_node',
             name='pointcloud_node', output='screen',
             parameters=[{
                 'intrinsics_path': '/data/calibration/gopro_intrinsics.yaml',
                 'max_depth':        20.0,
                 'downsample':       8,
             }]),

        Node(package='pipeline_nodes', executable='camera_info_node',
             name='camera_info_node', output='screen',
             parameters=[{
                 'intrinsics_path': '/data/calibration/gopro_intrinsics.yaml',
                 'image_width':     5568,
                 'image_height':    4872,
             }]),

        Node(package='pipeline_nodes', executable='dashboard_node',
             name='dashboard_node', output='screen',
             parameters=[{'port': 8080}]),

        Node(package='pipeline_nodes', executable='rtsp_server_node',
             name='rtsp_server_node', output='screen',
             parameters=[{
                 'port':    '8554',
                 'path':    '/live',
                 'width':   1920,
                 'height':  1080,
                 'fps':     1,
                 'bitrate': 2000000,
                 'use_hw':  True,
             }]),

        Node(package='pipeline_nodes', executable='oak_node',
             name='oak_node', output='screen',
             parameters=[{
                 'rgb_fps':          10.0,
                 'depth_fps':        10.0,
                 'max_depth_m':      20.0,
                 'point_downsample':  4,
             }]),
    ])

# append before the closing ])
