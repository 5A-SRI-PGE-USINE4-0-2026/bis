from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'usine40_manipulation'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml'),
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.py'),
        ),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    maintainer='UPSSITECH SRI Usine 4.0 Team',
    maintainer_email='sri-usine40@upssitech.fr',
    description=(
        'Lot 3 — Robotized manipulation servers (Yaskawa HC10DT, HC10, Staubli TX2-60L) '
        'and ROS 1 / MotoROS bridge parity adapter for Usine 4.0 Collaborative.'
    ),
    license='Apache-2.0',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'manipulation_station_node = '
            'usine40_manipulation.manipulation_station_node:main',
            'yaskawa_ros1_bridge_adapter = '
            'usine40_manipulation.yaskawa_ros1_bridge_adapter:main',
        ],
    },
)
