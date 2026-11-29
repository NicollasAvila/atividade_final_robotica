import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'tb3_poi_navigator'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nicollas',
    maintainer_email='nicollas@id.uff.br',
    description='Navegacao autonoma com coleta dinamica de POIs no TurtleBot3 Waffle.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'poi_navigator = tb3_poi_navigator.poi_navigator_node:main',
        ],
    },
)
