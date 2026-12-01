from setuptools import setup
import os
from glob import glob

package_name = 'cuboid_annotator'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rarebot',
    maintainer_email='rarebot@example.com',
    description='Manual cuboid corner annotation tool with 3D pose estimation',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cuboid_annotator_node = cuboid_annotator.cuboid_annotator_node:main',  # 改为 _node
        ],
    },
)
