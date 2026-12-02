from setuptools import find_packages, setup

package_name = 'search_and_destroy'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='nathanphaymany@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'movement = search_and_destroy.movement:main',
            'tnt_approach = search_and_destroy.tnt_approach:main',
            'servo_turn = search_and_destroy.servo_turn_node:main',
            'camera_tracking = search_and_destroy.camera_tracking:main',
        ],
    },
)
