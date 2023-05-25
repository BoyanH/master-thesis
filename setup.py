#!/usr/bin/env python

from setuptools import setup
from catkin_pkg.python_setup import generate_distutils_setup

setup_args = generate_distutils_setup(
    packages=[
        'fub_reachability_based_planner'
    ],
    python_requires='==3.8')

setup(**setup_args)
