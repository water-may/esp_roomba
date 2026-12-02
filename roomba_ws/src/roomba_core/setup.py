from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'roomba_core'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Automatically package all launch files
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        # Automatically package all config files
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nugas',
    maintainer_email='nugasdangal@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'udp_bridge = roomba_core.udp_bridge:main',
            'fake_roomba = roomba_core.fake_roomba:main',
            'clean_tracker = roomba_core.clean_tracker:main',
            'roomba_driver  = roomba_core.roomba_driver:main',
            'wanderer  = roomba_core.wanderer:main',
            'odom_spy  = roomba_core.odom_spy:main',

        ],
    },
)