from glob import glob
from setuptools import setup

package_name = 'cnc_bridge'
setup(
    name=package_name,
    version='0.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='ROS 2 bridge to the LinuxCNC gateway',
    license='MIT',
    entry_points={'console_scripts': ['cnc_bridge = cnc_bridge.bridge_node:main']},
)
