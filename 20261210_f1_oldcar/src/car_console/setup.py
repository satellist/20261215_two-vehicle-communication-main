from setuptools import find_packages, setup

package_name = 'car_console'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='satellist',
    maintainer_email='satellist@todo.todo',
    description='車輛控制台 GUI',
    license='MIT',
    entry_points={
        'console_scripts': [
            'car_console = car_console.main:main',
        ],
    },
)
