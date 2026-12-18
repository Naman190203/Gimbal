from setuptools import find_packages, setup

package_name = 'gimbal_stabilizer'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/gimbal.launch.py']),
        ('share/' + package_name + '/config', ['config/gimbal_params.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Gimbal Developer',
    maintainer_email='you@example.com',
    description='3-DOF gimbal stabilisation with ESP32, MPU6050 and ROS 2',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'serial_bridge = gimbal_stabilizer.serial_bridge:main',
            'attitude_estimator = gimbal_stabilizer.attitude_estimator:main',
            'gimbal_controller = gimbal_stabilizer.gimbal_controller:main',
            'servo_tester = gimbal_stabilizer.servo_tester:main',
        ],
    },
)
