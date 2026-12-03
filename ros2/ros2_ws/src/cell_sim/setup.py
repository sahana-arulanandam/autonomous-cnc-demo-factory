from glob import glob
from setuptools import setup

package_name = 'cell_sim'
setup(
    name=package_name, version='0.3.0', packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.config')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'], zip_safe=True, license='MIT',
    description='Simulated world for CNC demo',
    entry_points={'console_scripts': ['cell_sim = cell_sim.sim_main:main']},
)
