from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'usine40_montrac'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            [os.path.join('resource', package_name)],
        ),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='UPSSITECH SRI Usine 4.0 Team',
    maintainer_email='sri@upssitech.fr',
    description=(
        'Lot 4 — Intra-bloc Montrac intralogistics sequencer for physically '
        'separated Bloc A (Left) and Bloc B (Right) loops in Usine 4.0 Collaborative (MFJA Room 315).'
    ),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'montrac_sequencer_node = usine40_montrac.montrac_sequencer_node:main',
        ],
    },
)
