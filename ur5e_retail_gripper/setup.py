from setuptools import find_packages, setup

package_name = 'ur5e_retail_gripper'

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
    description='ROS 2 driver for the simulated suction gripper (Gazebo DetachableJoint).',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'gripper_node = ur5e_retail_gripper.gripper_node:main',
        ],
    },
)
