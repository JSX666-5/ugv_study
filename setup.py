from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'tjark_agv'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.yaml')),
        (os.path.join('share', package_name, 'worlds'),
         glob('worlds/*.world')),
        (os.path.join('share', package_name, 'meshes'),
         glob('meshes/*.STL')),
        (os.path.join('share', package_name, 'urdf'),
         glob('urdf/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='developer',
    maintainer_email='todo@email.com',
    description='AGV robot description and pedestrian following system',
    license='BSD',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pedestrian_simulator = tjark_agv.pedestrian_simulator:main',
            'person_detector = tjark_agv.person_detector:main',
            'multi_object_tracker = tjark_agv.multi_object_tracker:main',
            'follow_controller = tjark_agv.follow_controller:main',
        ],
    },
)
