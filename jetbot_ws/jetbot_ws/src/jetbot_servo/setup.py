import os
from glob import glob
from setuptools import setup

package_name = 'jetbot_servo'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Grupo',
    maintainer_email='grupo@example.com',
    description='Visual servoing de un JetBot con la camara cenital (ArUco)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'jetbot_driver = jetbot_servo.jetbot_driver:main',
            'aruco_detector = jetbot_servo.aruco_detector:main',
            'aruco_overlay = jetbot_servo.aruco_overlay:main',
            'calibrate = jetbot_servo.calibrate:main',
            'visual_servo = jetbot_servo.visual_servo:main',
        ],
    },
)
