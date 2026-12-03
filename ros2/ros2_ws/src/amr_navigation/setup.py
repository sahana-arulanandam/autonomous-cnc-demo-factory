from glob import glob
from setuptools import setup

package_name = 'amr_navigation'
setup(
    name=package_name, version='0.4.0', packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/maps', glob('maps/*')),
        ('share/' + package_name + '/behavior_trees', glob('behavior_trees/*.xml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'], zip_safe=True, license='MIT',
    description='AMR navigation for CNC demo',
    entry_points={'console_scripts': ['amr_server = amr_navigation.amr_server:main',
                                      'make_map = amr_navigation.make_map:main']},
)
