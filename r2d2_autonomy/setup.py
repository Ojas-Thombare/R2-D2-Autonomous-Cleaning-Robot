from setuptools import setup
import os
from glob import glob

package_name = 'r2d2_autonomy'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'rviz'),   glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ojas',
    maintainer_email='ojas@todo.todo',
    description='Auto Mapping and Auto Cleaning for R2-D2',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'frontier_explorer = r2d2_autonomy.frontier_explorer:main',
            'coverage_executor = r2d2_autonomy.coverage_executor:main',
        ],
    },
)
