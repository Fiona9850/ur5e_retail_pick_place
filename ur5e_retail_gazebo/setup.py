from glob import glob

from setuptools import find_packages, setup

package_name = 'ur5e_retail_gazebo'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='surud',
    maintainer_email='surud@example.com',
    description='Retail store Gazebo world (shelf, items, tote) generated from one YAML layout.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'generate_world = ur5e_retail_gazebo.world_generator:main',
            'reset_items = ur5e_retail_gazebo.reset_items:main',
        ],
    },
)
