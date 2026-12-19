import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'auv_bt'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sye',
    maintainer_email='yusuf.eskin@metu.edu.tr',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'gate_servo = gate.gate_servo:main',
            'visual_servo = pool.visual_servo:main',
            'teknofest = pool.teknofest:main',
            'manager =  lifecycle_manager.manager:main',
            'gate_gyro = gate.gate_gyro:main',
            'main_behaviour_tree1 = pool.main_behaviour_tree1:main',
            'main_behaviour_tree2 = pool.main_behaviour_tree2:main',
            'slalom_bt = slalom.slalom_bt:main',
            'main_behaviour_tree = pool.main_behaviour_tree:main',
            'gate_mission = gate_mission.gate_mission_bt:main',
            'slalom_mission = slalom_mission.slalom_mission_bt:main',
            'course_mission = course_mission.course_mission_bt:main',

        ],
    },
)
