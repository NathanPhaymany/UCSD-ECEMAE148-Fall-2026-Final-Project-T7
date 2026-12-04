from glob import glob
from setuptools import find_packages, setup

package_name = 'search_and_destroy'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='nathanphaymany@gmail.com',
    description='ROS 2 action server for searching for and approaching TNT',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'movement = search_and_destroy.movement:main',
            'servo_turn = search_and_destroy.servo_turn_node:main',
            'tnt_detector = search_and_destroy.tnt_detection:main',
            'udp_detection_receiver = search_and_destroy.udp_detection_receiver:main',
            'tnt_search_action = search_and_destroy.tnt_search_action:main',
            'camera_scan_test = search_and_destroy.camera_scan_test:main',
            'tnt_scan_stage = search_and_destroy.tnt_scan_stage:main',
            'approach_debug = search_and_destroy.approach_debug:main',
            'udp_test_sender = search_and_destroy.udp_test_sender:main',
        ],
    },
)
