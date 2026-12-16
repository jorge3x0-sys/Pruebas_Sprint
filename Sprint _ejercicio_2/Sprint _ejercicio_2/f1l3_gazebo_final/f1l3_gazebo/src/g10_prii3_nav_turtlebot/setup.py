import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'g10_prii3_nav_turtlebot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pau',
    maintainer_email='pau@todo.todo',
    description='Paquete de navegacion y vision Sprint 3 - Grupo 10',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'aruco_detector = g10_prii3_nav_turtlebot.aruco_detector:main',
            'predefined_navigation = g10_prii3_nav_turtlebot.predefined_navigation:main',
            'autonomous_navigation = g10_prii3_nav_turtlebot.autonomous_navigation:main',
        ],
    },
)
