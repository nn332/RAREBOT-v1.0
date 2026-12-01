from setuptools import find_packages
from setuptools import setup

setup(
    name='cuboid_annotation_ros2',
    version='0.1.0',
    packages=find_packages(
        include=('cuboid_annotation_ros2', 'cuboid_annotation_ros2.*')),
)
