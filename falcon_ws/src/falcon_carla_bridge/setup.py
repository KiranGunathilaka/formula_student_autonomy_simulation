from setuptools import setup

package_name = 'falcon_carla_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='FalconE Racing',
    maintainer_email='falcone@gmail.com',
    description='CARLA to Falcon bridge',
    license='MIT',
    entry_points={
        'console_scripts': [
            'carla_bridge = falcon_carla_bridge.bridge_node:main',
            'spawn_track = falcon_carla_bridge.track:main',
        ],
    },
)
