from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'usine40_supervision'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'pddl'), glob('pddl/*.pddl')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='UPSSITECH SRI PGE Team',
    maintainer_email='sri-pge@upssitech.eu',
    description=(
        'Lot 1 & Lot 8: Fail-closed safety supervision, PlanSys2/POPF orchestration, '
        'workpiece digital twin, Industry 4.0 KPIs, and bilingual NL-to-PlanSys2 gateway.'
    ),
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'cell_safety_supervisor_node = usine40_supervision.cell_safety_supervisor_node:main',
            'workpiece_twin_manager_node = usine40_supervision.workpiece_twin_manager_node:main',
            'production_orchestrator_node = usine40_supervision.production_orchestrator_node:main',
            'nl_planner_gateway_node = usine40_supervision.nl_planner_gateway_node:main',
            'plansys2_planner_cli = usine40_supervision.pddl_planner:main',
        ],
    },
)
