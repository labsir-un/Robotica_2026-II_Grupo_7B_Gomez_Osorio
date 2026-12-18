from setuptools import find_packages, setup

package_name = 'my_turtle_controller'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Santiago Gómez Camargo, Samuel David Osorio Gutiérrez',
    maintainer_email='sgomezcam@unal.edu.co',
    description=(
        'Laboratorio 04 - Control de Turtlesim en ROS 2 Lyrical Luth '
        '(control manual, trayectorias automáticas, iniciales y líder-seguidor).'
    ),
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'move_turtle = my_turtle_controller.move_turtle:main',
            'turtle_follower = my_turtle_controller.turtle_follower:main',
        ],
    },
)
