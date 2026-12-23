from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'stacking_manager'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MiniCobo Role D',
    maintainer_email='team@example.invalid',
    description='Role D task scheduler and state machine for MiniCobo 4-block stacking.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'stacking_manager_node = stacking_manager.manager_node:main',
            'mock_env_node = stacking_manager.mock_env_node:main',
        ],
    },
)
