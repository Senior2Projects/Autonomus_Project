from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'autonomous_rob'

# Define the base data files (launch, urdf, etc.)
data_files = [
    ('share/ament_index/resource_index/packages',
        ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    
    (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
    (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    (os.path.join('share', package_name, 'meshes'), glob('meshes/*')),
    (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
    (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
]

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=data_files, # Use the list we built above
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mariamelsebaey',
    maintainer_email='mariamelsebaey@gmail.com',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
    'console_scripts': [
        'move_robot = autonomous_rob.move_robot:main',
        'phase2_node = autonomous_rob.phase2_node:main',
        'drift_node = autonomous_rob.drift_node:main',
         ],
    },
)