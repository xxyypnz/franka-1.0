import os
from glob import glob

from setuptools import setup

package_name = 'anygrasp_fr3_moveit'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob(os.path.join('launch', '*.launch.py'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='anygrasp',
    maintainer_email='anygrasp@example.com',
    description='FR3 MoveIt launch with configurable hand_joint xyz_ee (flange plate offset).',
    license='Apache-2.0',
)
