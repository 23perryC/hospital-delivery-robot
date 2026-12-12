from glob import glob

from setuptools import setup

package_name = 'hospital_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.json')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Fatoumah Traore',
    maintainer_email='traor034@umn.edu',
    description='Waypoint navigation for the hospital medication delivery robot',
    license='MIT',
    entry_points={
        'console_scripts': [
            'navigation_node = hospital_navigation.navigation_node:main',
            'waypoint_recorder = hospital_navigation.waypoint_recorder:main',
            'sdf_to_map = hospital_navigation.sdf_to_map:main',
        ],
    },
)
