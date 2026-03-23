from setuptools import find_packages, setup

package_name = 'go2_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/robot.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='albert-foo',
    maintainer_email='albert-foo@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'imu_node = go2_bridge.imu_node:main',
            'camera_node = go2_bridge.camera_node:main',
            'lidar_node = go2_bridge.lidar_node:main',
        ],
    },
)
