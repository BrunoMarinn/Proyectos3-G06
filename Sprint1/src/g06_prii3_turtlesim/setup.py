import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'g06_prii3_turtlesim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Grupo 06',
    maintainer_email='grupo06@todo.com',
    description='Paquete turtlesim para el Grupo 06',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'draw_number = g06_prii3_turtlesim.draw_number:main',
        ],
    },
)
