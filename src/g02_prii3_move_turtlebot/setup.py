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
        'draw_number = g02_prii3_move_turtlebot.draw_number:main',
        'obstacle_controller = g02_prii3_move_turtlebot.obstacle_controller:main',
        'obstacle_sim = g02_prii3_move_turtlebot.obstacle_sim:main',
    ],
},
)
