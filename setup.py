# Installs the ROS-free planner core (src/aspirante) through catkin_python_setup().
# Do not run directly; catkin calls it.
from setuptools import setup
from catkin_pkg.python_setup import generate_distutils_setup

setup(**generate_distutils_setup(
    packages=['aspirante'],
    package_dir={'': 'src'},
))
