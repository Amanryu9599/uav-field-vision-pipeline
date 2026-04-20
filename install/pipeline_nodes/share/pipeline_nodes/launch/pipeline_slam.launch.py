from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([

        # OAK-D S2
        Node(package='pipeline_nodes', executable='oak_node',
             name='oak_node', output='screen',
             parameters=[{
                 'rgb_fps':          3.0,
                 'depth_fps':        3.0,
                 'max_depth_m':      10.0,
                 'point_downsample':  8,
             }]),

        # Camera info
        Node(package='pipeline_nodes', executable='camera_info_node',
             name='camera_info_node', output='screen',
             parameters=[{
                 'intrinsics_path': '/data/calibration/gopro_intrinsics.yaml',
                 'image_width':     1280,
                 'image_height':    720,
             }]),

        # RTABMap with built-in odometry — no separate odom node needed
        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            output='screen',
            parameters=[{
                'subscribe_depth':          True,
                'subscribe_rgb':            True,
                # Use built-in odometry — no separate odom node
                'subscribe_odom':           False,
                'subscribe_odom_info':      False,
                'approx_sync':              True,
                'approx_sync_max_interval': 1.0,
                'frame_id':                 'oak_rgb',
                'map_frame_id':             'map',
                'odom_frame_id':            'odom',
                # Built-in visual odometry
                'RGBD/CreateOccupancyGrid': 'false',
                'Mem/DepthAsMask':          'false',
                'Mem/ImagePreDecimation':   '1',
                'Odom/Strategy':            '0',
                'Vis/FeatureType':          '6',
                'Vis/MaxFeatures':          '500',
                'Vis/MinInliers':           '8',
                'Rtabmap/DetectionRate':    '1',
                'Mem/IncrementalMemory':    'true',
                'Grid/3D':                  'true',
                'Grid/RangeMax':            '8.0',
                'RGBD/LinearUpdate':        '0.01',
                'RGBD/AngularUpdate':       '0.01',
                'Mem/STMSize':              '20',
            }],
            remappings=[
                ('rgb/image',       '/oak/rgb'),
                ('depth/image',     '/oak/depth'),
                ('rgb/camera_info', '/oak/camera_info'),
            ],
        ),

        # Static transforms
        Node(package='tf2_ros',
             executable='static_transform_publisher',
             name='odom_to_oak',
             arguments=['0','0','0','0','0','0','odom','oak_rgb'],
             output='screen'),

        Node(package='tf2_ros',
             executable='static_transform_publisher',
             name='map_to_odom',
             arguments=['0','0','0','0','0','0','map','odom'],
             output='screen'),

        # Dashboard
        Node(package='pipeline_nodes', executable='dashboard_node',
             name='dashboard_node', output='screen',
             parameters=[{'port': 8080}]),
    ])
