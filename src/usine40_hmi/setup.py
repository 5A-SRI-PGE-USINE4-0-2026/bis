from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'usine40_hmi'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'static'), glob('usine40_hmi/static/*')),
    ],
    package_data={
        package_name: ['static/*'],
    },
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='UPSSITECH SRI Usine 4.0 Team',
    maintainer_email='sri@upssitech.eu',
    description='Lot 7 Industry 4.0 Web HMI Dashboard for Usine 4.0 Collaborative (MFJA Room 315).',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'hmi_server_node = usine40_hmi.hmi_server_node:main',
        ],
    },
)
