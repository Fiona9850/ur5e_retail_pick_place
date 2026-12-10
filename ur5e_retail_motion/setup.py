from setuptools import find_packages, setup

package_name = 'ur5e_retail_motion'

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
    maintainer='surud',
    maintainer_email='surud@example.com',
    description='MoveIt client, planning-scene publisher and motion demo for the retail UR5e.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'planning_scene = ur5e_retail_motion.planning_scene_node:main',
            'move_demo = ur5e_retail_motion.move_demo:main',
        ],
    },
)
