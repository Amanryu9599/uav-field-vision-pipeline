from setuptools import setup, find_packages
from glob import glob

package_name = 'pipeline_nodes'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/rviz',   glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rmb',
    maintainer_email='rmb@example.com',
    description='Airborne photogrammetry pipeline nodes',
    license='MIT',
    entry_points={
        'console_scripts': [
            'capture_node      = pipeline_nodes.capture_node:main',
            'qc_node           = pipeline_nodes.qc_node:main',
            'thermal_node      = pipeline_nodes.thermal_node:main',
            'thermal_simulator = pipeline_nodes.thermal_simulator:main',
            'gps_node          = pipeline_nodes.gps_node:main',
            'yolo_node         = pipeline_nodes.yolo_node:main',
            'depth_node        = pipeline_nodes.depth_node:main',
            'compositor_node   = pipeline_nodes.compositor_node:main',
            'odm_node          = pipeline_nodes.odm_node:main',
            'dashboard_node    = pipeline_nodes.dashboard_node:main',
            'power_node        = pipeline_nodes.power_node:main',
            'oak_node          = pipeline_nodes.oak_node:main',
            'rtsp_server_node  = pipeline_nodes.rtsp_server_node:main',
            'pointcloud_node   = pipeline_nodes.pointcloud_node:main',
            'camera_info_node  = pipeline_nodes.camera_info_node:main',
        ],
    },
)
