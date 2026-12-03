from glob import glob
from setuptools import setup

package_name = 'workpiece_perception'
setup(name=package_name, version='0.5.0', packages=[package_name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                  ('share/' + package_name, ['package.xml']),
                  ('share/' + package_name + '/config', glob('config/*.yaml'))],
      install_requires=['setuptools'], zip_safe=True, license='MIT', description='Workpiece perception')
