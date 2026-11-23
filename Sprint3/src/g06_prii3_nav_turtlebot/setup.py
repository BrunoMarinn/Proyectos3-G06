import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'g06_prii3_nav_turtlebot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='andreu',
    maintainer_email='ansacan29@gmail.com',
    description='Navegacion en simulacion TurtleBot3 Grupo 06',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'aruco_cenital = g06_prii3_nav_turtlebot.aruco_cenital:main',
            'predefined_navigation = g06_prii3_nav_turtlebot.predefined_navigation:main',
            'autonomous_navigation = g06_prii3_nav_turtlebot.autonomous_navigation:main',
        ],
    },
)
