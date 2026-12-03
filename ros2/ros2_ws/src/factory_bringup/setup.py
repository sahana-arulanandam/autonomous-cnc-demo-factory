from glob import glob
from setuptools import setup

package_name = 'factory_bringup'
setup(name=package_name, version='0.6.0', packages=[package_name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                  ('share/' + package_name, ['package.xml']),
                  ('share/' + package_name + '/launch', glob('launch/*.launch.py'))],
      install_requires=['setuptools'], zip_safe=True, license='MIT', description='Bringup',
      entry_points={'console_scripts': ['cell_services = factory_bringup.cell_services:main']})
