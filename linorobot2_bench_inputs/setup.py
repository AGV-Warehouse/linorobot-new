from setuptools import find_packages, setup

package_name = 'linorobot2_bench_inputs'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AGV-Warehouse',
    maintainer_email='maintainers@agv-warehouse.local',
    description='Explicit opt-in wheels-up bench-test publisher for battery_state and fleet/safety_state.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'bench_inputs_publisher = linorobot2_bench_inputs.bench_inputs_publisher:main',
        ],
    },
)
