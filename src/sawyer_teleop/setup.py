import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'sawyer_teleop'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Andnet DeBoer',
    maintainer_email='deboerandnet@gmail.com',
    description='End-effector teleoperation for Sawyer.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sawyer_teleop = sawyer_teleop.teleop_node:main',
        ],
    },
)
