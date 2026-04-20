from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([

        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            output='screen',
            parameters=[{
                'subscribe_depth':  True,
                'subscribe_rgb':    True,
                'subscribe_odom':   False,
                'approx_sync':      True,
                'approx_sync_max_interval': 0.5,
                'frame_id':         'oak_rgb',
                'map_frame_id':     'map',
                'odom_frame_id':    'odom',
                'Mem/IncrementalMemory':    'true',
                'Mem/InitWMWithAllNodes':   'true',
                'RGBD/AngularUpdate':       '0.01',
                'RGBD/LinearUpdate':        '0.01',
                'RGBD/OptimizeFromGraphEnd':'false',
                'Rtabmap/TimeThr':          '0',
                'Rtabmap/DetectionRate':    '1',
                'Grid/3D':                  'true',
                'Grid/MaxGroundHeight':     '0.0',
            }],
            remappings=[
                ('rgb/image',       '/oak/rgb'),
                ('depth/image',     '/oak/depth'),
                ('rgb/camera_info', '/oak/camera_info'),
            ],
        ),
    ])
