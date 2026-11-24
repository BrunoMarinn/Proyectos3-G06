import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'g06_prii3_calibracion'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'scripts'), glob('scripts/*.py')),
        (os.path.join('share', package_name, 'data'), glob('data/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Grupo 06',
    maintainer_email='grupo06@todo.com',
    description='Calibracion de camara y deteccion de ArUco (Sprint 2)',
    license='Apache-2.0',
)
