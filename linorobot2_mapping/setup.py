from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'linorobot2_mapping'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AGV-Warehouse',
    maintainer_email='maintainers@agv-warehouse.local',
    description='Modular SLAM, frontier auto-mapping, and one-click map saving package.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mode_guard = linorobot2_mapping.mode_guard:main',
            'frontier_explorer = linorobot2_mapping.frontier_explorer:main',
            'map_saver_node = linorobot2_mapping.map_saver_node:main',
        ],
    },
)
