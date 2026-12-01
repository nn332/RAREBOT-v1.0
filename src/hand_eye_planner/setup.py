from setuptools import setup, find_packages
import os
from glob import glob

package_name = 'hand_eye_planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Plane pick + A/B point planner',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            'planner = hand_eye_planner.app:main',
        ],
    },
)
