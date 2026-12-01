from glob import glob

from setuptools import setup

package_name = 'poi_navigation'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Matheus Andrade',
    maintainer_email='matheus@example.com',
    description='Geração dinâmica de POIs e coleta autônoma com TurtleBot3 + Nav2.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'poi_spawner = poi_navigation.poi_spawner:main',
            'poi_collector = poi_navigation.poi_collector:main',
        ],
    },
)
