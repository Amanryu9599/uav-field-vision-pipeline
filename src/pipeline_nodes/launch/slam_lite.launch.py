"""
SLAM Lite Launch — OAK-D S2 + RTABMap (built-in odometry)
Memory budget: ~2.5GB / 7.4GB available

USE THIS IF rgbd_odometry OOMs (exit code -6).
This uses RTABMap's internal odometry which runs in the same process
and shares memory more efficiently.

The key difference: visual_odometry=true makes rtabmap compute
odometry internally instead of subscribing to /odom.
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([

        # 1. OAK-D S2 Camera
        Node(
            package='pipeline_nodes',
            executable='oak_node',
            name='oak_node',
            output='screen',
            parameters=[{
                'rgb_width': 1280,
                'rgb_height': 720,
                'fps': 5,
                'max_depth_m': 8.0,
                'min_depth_m': 0.7,
            }],
        ),

        # 2. TF
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_map_odom',
            arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
        ),

        # 3. RTABMap with BUILT-IN visual odometry
        #    No separate rgbd_odometry node needed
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

                # ── CRITICAL: built-in odometry ──
                'visual_odometry': True,
                'odom_frame_id': 'odom',
                'publish_tf': True,
                'wait_for_transform': 0.3,

                # ── Features ──
                'Odom/Strategy': '0',
                'Vis/FeatureType': '6',        # ORB
                'Vis/MaxFeatures': '300',
                'Vis/MinInliers': '8',
                'Vis/BorderSize': '15',        # Prevent edge keypoint crash

                # ── Memory saving ──
                'Mem/DepthAsMask': 'false',
                'Mem/ImagePreDecimation': '2',
                'Mem/STMSize': '20',
                'Odom/ImageDecimation': '2',

                # ── Map building ──
                'Rtabmap/DetectionRate': '1',
                'RGBD/LinearUpdate': '0.01',
                'RGBD/AngularUpdate': '0.01',
                'RGBD/CreateOccupancyGrid': 'false',

                # ── 3D ──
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

        # 4. Dashboard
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
