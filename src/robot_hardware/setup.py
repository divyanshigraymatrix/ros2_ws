from setuptools import find_packages, setup

package_name = 'robot_hardware'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='divyanshi',
    maintainer_email='divyanshi@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'diff_drive_node = robot_hardware.diff_drive_node:main',
            'encoder_node = robot_hardware.encoder_node:main',
            'motor_driver_node = robot_hardware.motor_driver_node:main',
            'odometry_node = robot_hardware.odometry_node:main',
        ],
    },
)
