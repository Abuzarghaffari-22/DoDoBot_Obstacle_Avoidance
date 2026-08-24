import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'obstacle_avoidance'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'models'), glob('models/*.pt') + glob('models/*.onnx')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dodo',
    maintainer_email='dodo@dodo.com',
    description=(
        'Task 4: distance computation + safety-zone obstacle avoidance using '
        'a trained YOLO11 model fused with monocular depth estimation.'
    ),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'camera_node = obstacle_avoidance.camera_node:main',
            'yolo_node = obstacle_avoidance.yolo_node:main',
            'depth_estimation_node = obstacle_avoidance.depth_estimation_node:main',
            'distance_node = obstacle_avoidance.distance_node:main',
            'safety_zone_node = obstacle_avoidance.safety_zone_node:main',
            'robot_controller_node = obstacle_avoidance.robot_controller_node:main',
            'visualization_node = obstacle_avoidance.visualization_node:main',
            'calibrate_depth = obstacle_avoidance.calibrate_depth:main',
        ],
    },
)
