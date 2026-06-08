from setuptools import find_packages, setup

package_name = 'intera_tools'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/named_poses.yaml']),
        ('share/' + package_name + '/launch', ['launch/calibrate_arm.launch.py']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tomasz Krzeminski',
    maintainer_email='tomekkrzeminski12@gmail.com',
    description='TODO: Package description',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'enable_robot = intera_tools.enable_robot:main',
            'joint_trajectory_action_server = intera_tools.joint_trajectory_action_server:main',
            'calibrate_arm = intera_tools.calibrate_arm:main',
            'home_joints = intera_tools.home_joints:main',
        ],
    },
)
