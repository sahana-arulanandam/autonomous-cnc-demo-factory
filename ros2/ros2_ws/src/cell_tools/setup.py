from glob import glob
from setuptools import setup

package_name = 'cell_tools'
setup(name=package_name, version='0.7.0', packages=[package_name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                  ('share/' + package_name, ['package.xml']),
                  ('share/' + package_name + '/config', glob('config/*'))],
      install_requires=['setuptools'], zip_safe=True, license='MIT', description='Cell tools',
      entry_points={'console_scripts': ['cellctl = cell_tools.cellctl:main',
                                        'cell_markers = cell_tools.cell_markers:main',
                                        'rviz_commander = cell_tools.rviz_commander:main',
                                        'batch = cell_tools.batch_runner:main']})
