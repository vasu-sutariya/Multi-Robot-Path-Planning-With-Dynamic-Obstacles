from setuptools import setup
import os
from glob import glob

package_name = 'ur_dual_sim'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name, 'scripts'],  # 'scripts' is at root, not nested
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Vatsal',
    maintainer_email='vatsal@example.com',
    description='Dual UR simulation package',
    license='BSD-3-Clause',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'move_robots = scripts.move_robots:main',  # Update to 'scripts' module
        ],
    },
)