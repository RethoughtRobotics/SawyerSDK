from setuptools import find_packages, setup

package_name = 'intera_examples'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/joint_position_joystick.launch.xml']),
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
            'head_wobbler = intera_examples.head_wobbler:main',
            'head_display_image = intera_examples.head_display_image:main',
            'navigator_io = intera_examples.navigator_io:main',
            'lights_blink = intera_examples.lights_blink:main',
            'go_to_cartesian_pose = intera_examples.go_to_cartesian_pose:main',
            'camera_display = intera_examples.camera_display:main',
            'gripper_cuff_control = intera_examples.gripper_cuff_control:main',
            'joint_recorder = intera_examples.joint_recorder:main',
            'joint_playback = intera_examples.joint_position_file_playback:main',
            'joint_position_joystick = intera_examples.joint_position_joystick:main',
        ],
    },
)
