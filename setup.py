from glob import glob

from setuptools import find_packages, setup


package_name = 'musashi_movebase'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TODO: Maintainer',
    maintainer_email='maintainer@example.com',
    description='Three-wheel omni base velocity controller for EPOS2.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'movebase = musashi_movebase.movebase_node:main',
            'active_finger = musashi_movebase.active_finger_node:main',
        ],
    },
)
