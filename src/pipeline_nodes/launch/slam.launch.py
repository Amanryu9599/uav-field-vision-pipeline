"""
SLAM Mode Launch — OAK-D S2 + RTABMap
Memory budget: ~3.5GB / 7.4GB available

FIXES:
1. RTABMap keypoint crash (kpt.x=1294 > width=1280):
   - Vis/BorderSize=15 excludes features near image edges
   - oak_node forces exact cv2.resize to match camera_info dimensions
2. OOM from rgbd_odometry:
   - Odom/ImageDecimation=2 processes at half resolution internally
   - Vis/MaxFeatures reduced to 300
   - Mem/ImagePreDecimation=2
3. WM stuck at 1:
   - Very low linear/angular update thresholds (0.01)
   - STMSize=20
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    IMG_W = 1280
    IMG_H = 720

    return LaunchDescription([

        # 1. OAK-D S2 Camera Node
        Node(
            package='pipeline_nodes',
            executable='oak_node',
            name='oak_node',
            output='screen',
            parameters=[{
                'rgb_width': IMG_W,
                'rgb_height': IMG_H,
                'fps': 5,
                'max_depth_m': 8.0,
                'min_depth_m': 0.7,
            }],
        ),

        # 2. Static TF: map → odom (identity, RTABMap updates odom→base)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_map_odom',
            arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
        ),

        # 3. RTABMap Visual Odometry
        Node(
            package='rtabmap_odom',
            executable='rgbd_odometry',
            name='rgbd_odometry',
            output='screen',
            parameters=[{
                'frame_id': 'oak_rgb',
                'odom_frame_id': 'odom',
                'publish_tf': True,
                'approx_sync': True,
                'queue_size': 10,
                'wait_for_transform': 0.3,

                'Odom/Strategy': '0',
                'Odom/ResetCountdown': '2',
                'Odom/GuessSmoothingDelay': '0',
                'Vis/FeatureType': '6',        # ORB
                'Vis/MaxFeatures': '300',
                'Vis/MinInliers': '8',
                # CRITICAL: exclude features near image border
                # prevents crash when kpt.x >= image width
                'Vis/BorderSize': '15',
                'Odom/ImageDecimation': '2',   # halve resolution to save RAM
            }],
            remappings=[
                ('rgb/image', '/oak/rgb'),
                ('depth/image', '/oak/depth'),
                ('rgb/camera_info', '/oak/camera_info'),
            ],
        ),

        # 4. RTABMap SLAM
        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            output='screen',
            parameters=[{
                'subscribe_depth': True,
                'subscribe_rgb': True,
                'approx_sync': True,
                'queue_size': 10,
                'frame_id': 'oak_rgb',
                'odom_frame_id': 'odom',
                'wait_for_transform': 0.3,

                'Vis/FeatureType': '6',
                'Vis/MaxFeatures': '300',
                'Vis/MinInliers': '8',
                'Vis/BorderSize': '15',

                'Mem/DepthAsMask': 'false',
                'Mem/ImagePreDecimation': '2',
                'Mem/STMSize': '20',
                'Mem/LaserScanNormalK': '0',

                'Rtabmap/DetectionRate': '1',
                'RGBD/LinearUpdate': '0.01',
                'RGBD/AngularUpdate': '0.01',
                'RGBD/OptimizeMaxError': '3.0',
                'RGBD/CreateOccupancyGrid': 'false',

                'Grid/3D': 'true',
                'Grid/RangeMax': '8.0',
                'Grid/CellSize': '0.05',
                'Grid/FromDepth': 'true',
                'Grid/NormalsSegmentation': 'false',
            }],
            remappings=[
                ('rgb/image', '/oak/rgb'),
                ('depth/image', '/oak/depth'),
                ('rgb/camera_info', '/oak/camera_info'),
            ],
        ),

        # 5. Dashboard
        Node(
            package='pipeline_nodes',
            executable='dashboard_node',
            name='dashboard_node',
            output='screen',
            parameters=[{
                'port': 8080,
            }],
        ),
    ])
