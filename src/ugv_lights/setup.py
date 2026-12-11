from glob import glob

from setuptools import find_packages, setup

package_name = 'ugv_lights'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tobias Edman',
    maintainer_email='15126971+TobiasEdman@users.noreply.github.com',
    description="The rover's lamps as signals for people, and a light code for other rovers.",
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lights_node = ugv_lights.lights_node:main',
        ],
    },
)
