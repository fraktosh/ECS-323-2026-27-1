from glob import glob
from setuptools import setup

package_name = 'tb3_mef_explore'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='MEF-Explore for multiple TurtleBot3 burgers',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'comm_manager = tb3_mef_explore.comm_manager:main',
            'map_merger = tb3_mef_explore.map_merger:main',
            'mef_explorer = tb3_mef_explore.mef_explorer:main',
        ],
    },
)
