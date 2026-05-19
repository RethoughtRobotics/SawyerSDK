from setuptools import find_packages, setup

package_name = 'intera_interface'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tomasz Krzeminski',
    maintainer_email='tomekkrzeminski12@gmail.com',
    description='Python interface classes for control of Intera-enable Robots from Rethink Robotics.',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': ['enable_robot = intera_interface.enable_robot:main'],
    },
)
