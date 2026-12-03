from glob import glob
from setuptools import setup

package_name = 'factory_orchestrator'
setup(name=package_name, version='0.6.0', packages=[package_name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                  ('share/' + package_name, ['package.xml']),
                  ('share/' + package_name + '/config', glob('config/*.yaml'))],
      install_requires=['setuptools'], zip_safe=True, license='MIT', description='Cell orchestrator',
      entry_points={'console_scripts': ['orchestrator = factory_orchestrator.orchestrator:main']})
