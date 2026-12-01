from setuptools import setup

package_name = 'mpu6050_driver'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'smbus2'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='MPU6050 (GY-521) I2C driver publishing sensor_msgs/Imu',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mpu6050_node = mpu6050_driver.mpu6050_node:main',
        ],
    },
)
