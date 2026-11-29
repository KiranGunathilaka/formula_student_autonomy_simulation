from setuptools import setup
import os
from glob import glob

package_name = 'falcon_planning'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='FalconE Racing',
    maintainer_email='falcone@gmail.com',
    description='Path planning and control for Falcon autonomy stack',
    license='MIT',
    scripts=['scripts/path_planner_node', 'scripts/pure_pursuit_node', 'scripts/mpc_node'],
)
