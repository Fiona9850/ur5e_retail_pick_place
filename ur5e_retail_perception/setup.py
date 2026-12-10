from glob import glob

from setuptools import find_packages, setup

package_name = 'ur5e_retail_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/models', glob('models/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='surud',
    maintainer_email='surud@example.com',
    description='RGB-D perception: depth segmentation + trained classifier -> 6D grasp poses.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'perception_node = ur5e_retail_perception.perception_node:main',
            'collect_dataset = ur5e_retail_perception.collect_dataset:main',
            'train_classifier = ur5e_retail_perception.train_classifier:main',
            'evaluate_perception = ur5e_retail_perception.evaluate:main',
        ],
    },
)
