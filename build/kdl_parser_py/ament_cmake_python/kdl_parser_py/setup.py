from setuptools import find_packages
from setuptools import setup

setup(
    name='kdl_parser_py',
    version='2.6.4',
    packages=find_packages(
        include=('kdl_parser_py', 'kdl_parser_py.*')),
)
