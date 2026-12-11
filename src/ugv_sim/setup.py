from glob import glob

from setuptools import find_packages, setup

package_name = 'ugv_sim'

setup(
    name=package_name,
    version='0.3.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tobias Edman',
    maintainer_email='15126971+TobiasEdman@users.noreply.github.com',
    description='Gazebo Harmonic simulation for the Waveshare UGV Rover PT.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mock_esp32 = ugv_sim.mock_esp32_node:main',
        ],
    },
)
