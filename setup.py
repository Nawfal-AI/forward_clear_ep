from setuptools import setup
import os
from glob import glob

package_name = 'forward_clear_ep'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        # ament index
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        # package manifest
        ('share/' + package_name, ['package.xml']),
        # launch files
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Nawfal Abdul Malick',
    maintainer_email='nawfal.abdulmalick@usi.ch',
    description=(
        'Autonomous obstacle-clearing robot using RoboMaster EP with ROS 2. '
        'HSV vision detection + state-machine planner + arm/plow controller.'
    ),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # ros2 run forward_clear_ep vision_detector
            'vision_detector = forward_clear_ep.vision_detector:main',
            # ros2 run forward_clear_ep planner_node
            'planner_node    = forward_clear_ep.planner_node:main',
            # ros2 run forward_clear_ep arm_plow
            'arm_plow        = forward_clear_ep.arm_plow:main',
        ],
    },
)
