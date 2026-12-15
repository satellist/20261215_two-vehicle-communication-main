from glob import glob

from setuptools import find_packages, setup

package_name = 'car_relocalize'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='satellist',
    maintainer_email='satellist@todo.todo',
    description='全域重定位（不需要 GUI）',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'relocalize = car_relocalize.node:main',
        ],
    },
)
