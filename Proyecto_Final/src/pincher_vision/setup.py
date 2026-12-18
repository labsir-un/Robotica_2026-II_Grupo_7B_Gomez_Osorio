from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'pincher_vision'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Samuel Osorio',
    maintainer_email='samuel@local.invalid',
    description='Visión artificial en ROS 2 Lyrical para detección de codo y tubo de PVC.',
    license='BSD-3-Clause',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'pvc_vision_node = pincher_vision.pvc_vision_node:main',
            'pxp_yolo_node = pincher_vision.pxp_yolo_node:main',
        ],
    },
)
