import os
from setuptools import find_packages, setup
from glob import glob

package_name = 'niihan_description'

def get_data_files():
    data_files = [
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.xml')),
        ('share/' + package_name + '/rviz', glob('rviz/*')),
        ('share/' + package_name + '/urdf', glob('urdf/*')),
        ('share/' + package_name + '/scripts', glob('scripts/*.py')),
    ]

    for directory in ['models', 'worlds']:
        for (path, directories, filenames) in os.walk(directory):
            for filename in filenames:
                data_files.append((os.path.join('share', package_name, path), [os.path.join(path, filename)]))
    return data_files

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=get_data_files(),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Developer',
    maintainer_email='dev@example.com',
    description='niihan_description ROS2 package',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'cliff_detector = niihan_description.cliff_detector:main',
            'scan_tf_gate = niihan_description.scan_tf_gate:main',
            'command_arbiter = niihan_description.command_arbiter:main',
        ],
    },
)
