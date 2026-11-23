from glob import glob
import os

from setuptools import setup

package_name = 'lcp_formation'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='LCP/UFMA',
    maintainer_email='rynaldegabrielsilvaserejo@gmail.com',
    description='ROS 2 glue between lcp_formation_core and Crazyswarm2.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'mission = lcp_formation.mission:main',
            'smoke = lcp_formation.smoke:main',
        ],
    },
)
