from setuptools import setup, find_packages
import os

package_name = 'erp42_navigation'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/launch', ['launch/erp42_stack.launch.py']),
        (f'share/{package_name}/maps', ['maps/mymap.osm']),
        (f'share/{package_name}/rviz', ['rviz/default.rviz']) if os.path.exists('rviz/default.rviz') else (f'share/{package_name}', []),
        (f'share/{package_name}/config', ['config/ekf.yaml']) if os.path.exists('config/ekf.yaml') else (f'share/{package_name}', []),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='soo',
    maintainer_email='kimsoo04172@gmail.com',
    description='ERP42 navigation: OSM/C SV map visualizer and launch files',
    license='MIT',
    entry_points={
    'console_scripts': [
        'osm_map_marker=erp42_navigation.osm_map_marker_node:main',
        'csv_map_marker=erp42_navigation.csv_map_marker_node:main',
        'csv_any_marker=erp42_navigation.csv_any_marker_node:main',
        'path_from_osm=erp42_navigation.path_from_osm_node:main',
    ],
},
)
