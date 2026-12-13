from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'linorobot2_direct_control'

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
    description='Standalone UNSAFE_DIRECT rosbridge control package with mutual-exclusion guard.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'mode_guard = linorobot2_direct_control.mode_guard:main',
        ],
    },
)
