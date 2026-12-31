from setuptools import find_packages, setup

package_name = 'lux_map_server'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='LuxBot Team',
    maintainer_email='dev@luxbot.local',
    description='RTK waypoint map management and vision refinement for LuxBot.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'map_server_node = lux_map_server.map_server_node:main',
        ],
    },
)
