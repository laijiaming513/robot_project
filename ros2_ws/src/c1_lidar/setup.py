import os
from glob import glob

from setuptools import setup

package_name = 'c1_lidar'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'web'), glob('web/*.html')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='laijinxuan',
    maintainer_email='laijinxuan@example.com',
    description='RPLIDAR C1 薄封装',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'scan_filter = c1_lidar.scan_filter:main',
        'scan_viewer = c1_lidar.scan_viewer:main',
    ]},
)
