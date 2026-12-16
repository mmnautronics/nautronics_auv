from setuptools import find_packages, setup
import os
from glob import glob
package_name = 'auv_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'models'), glob('models/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),

    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yusufeskin',
    maintainer_email='samiyusufeskin@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
    'console_scripts': [
        'pnp_solver = auv_vision.pnp_solver:main',
        'pnp_solver_sqpnp = auv_vision.pnp_solver_sqpnp:main',
        'pnp_solver_ippe = auv_vision.pnp_solver_ippe:main',
        'bbox_pnp_solver = auv_vision.bbox_pnp_solver:main',
        'camera_info_publisher = auv_vision.camera_info_publisher:main',
        'universal_yolo_node = auv_vision.universal_yolo_node:main',
        'gate_estimation_node = auv_vision.gate_estimation_node:main',
        'gate_pnp_recorder = auv_vision.gate_pnp_recorder:main',
        'gate_teleport_sweep = auv_vision.gate_teleport_sweep:main',
        'gate_detection_dataset = auv_vision.gate_detection_dataset:main',
    ],
	},
)
