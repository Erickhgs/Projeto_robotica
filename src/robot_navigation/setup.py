from glob import glob
from setuptools import find_packages, setup

package_name = 'robot_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.rviz')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='cauetnunes',
    maintainer_email='cauetnunesp@gmail.com',
    description='Navegação do robô',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'slam_odometry = robot_navigation.odometry_node:main',
        'bt_visualizer = robot_navigation.bt_visualizer:main',
    ]},
)
