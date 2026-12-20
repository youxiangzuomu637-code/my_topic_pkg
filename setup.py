import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'my_topic_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='harut',
    maintainer_email='youxiangzuomu637@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'safety_stop = my_topic_pkg.safety_stop:main',
            'move_distance = my_topic_pkg.move_distance:main',
            'turn_angle = my_topic_pkg.turn_angle:main',
            'safe_square_move = my_topic_pkg.safe_square_move:main',
            'frontier_explorer = my_topic_pkg.frontier_explorer:main',
            'tf_listener_node = my_topic_pkg.tf_listener_node:main',
            'waypoint_patrol = my_topic_pkg.waypoint_patrol:main',
            'yolo_detector = my_topic_pkg.yolo_detector:main',
            'person_tracker = my_topic_pkg.person_tracker:main'
        ],
    },
)
