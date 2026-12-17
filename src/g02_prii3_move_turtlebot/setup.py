import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'g02_prii3_move_turtlebot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),

        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')
        ),
     ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='victor',
    maintainer_email='vcascat@upv.edu.es',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    
    entry_points={
    'console_scripts': [
        'navigate_to_door = g02_prii3_move_turtlebot.navigate_to_door:main',
        'draw_number = g02_prii3_move_turtlebot.draw_number:main',
        'obstacle_controller = g02_prii3_move_turtlebot.obstacle_controller:main',
        'obstacle_sim = g02_prii3_move_turtlebot.obstacle_sim:main',
        'detect_aruco = g02_prii3_move_turtlebot.detect_aruco:main',
        'overhead_aruco_detector = g02_prii3_move_turtlebot.overhead_aruco_detector:main',
        'visit_four_arucos = g02_prii3_move_turtlebot.visit_four_arucos:main',
        'visual_servoing = g02_prii3_move_turtlebot.visual_servoing:main',
    ],
},
)
