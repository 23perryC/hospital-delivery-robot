from setuptools import setup


package_name = 'hospital_delivery_scheduler'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/navigation_scheduler_params.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'delivery_scheduler_node = hospital_delivery_scheduler.scheduler_node:main',
        ],
    },
)
