from glob import glob

from setuptools import find_packages, setup

package_name = 'auv_dvl_learning'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nautronics',
    maintainer_email='yusuf.eskin@metu.edu.tr',
    description='DVL hizini ogrenen model icin veri toplama',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'sim_battery = auv_dvl_learning.sim_battery:main',
            'excitation = auv_dvl_learning.excitation:main',
            'bag_to_csv = auv_dvl_learning.bag_to_csv:main',
            'pseudo_dvl = auv_dvl_learning.pseudo_dvl:main',
            'compare_odom = auv_dvl_learning.compare_odom:main',
        ],
    },
)
