from glob import glob

from setuptools import find_packages, setup

package_name = 'car_lead'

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
    description='前車（被超車的那台）自走的安全仲裁與雙車協調',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lead_supervisor = car_lead.lead_supervisor:main',
            'lead_bridge = car_lead.lead_bridge:main',
        ],
    },
)
