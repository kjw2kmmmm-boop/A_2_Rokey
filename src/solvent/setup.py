from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'solvent'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='asus',
    maintainer_email='seongwoo4353@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'leak_detector = solvent.vision.leak_detector_node:main',
            'wrist_inspector = solvent.vision.wrist_inspector_node:main',
            'amr_control = solvent.arm.amr_control_node:main',
            'arm_control = solvent.arm.arm_control_node:main',
            'suction_clean = solvent.arm.suction_clean_node:main',
            'ridgeback_drive = solvent.nav.ridgeback_drive_node:main',
            'ridgeback_patrol = solvent.nav.patrol_manager:main',
            'ridgeback_scan_adapter = solvent.nav.scan_adapter_node:main',
            'spill_navigation = solvent.nav.spill_navigation_node:main',
            'spill_approach = solvent.nav.spill_approach_node:main',
            'master_status = solvent.nav.master_status_node:main',
            'task_manager = solvent.task_manager.task_manager_node:main',
            'leak_response = solvent.task_manager.leak_response_node:main',
            'phase1_judge = solvent.task_manager.phase1_judge_node:main',
            'phase1_leak = solvent.facility.phase1_leak_cli:main',
            'leak_scenario = solvent.facility.leak_scenario_node:main',
            'mock_master = solvent.facility.mock_master_node:main',
            'mock_world = solvent.facility.mock_world_node:main',
            'history_query = solvent.history.history_query_node:main',
        ],
    },
)
