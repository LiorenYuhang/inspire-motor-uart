from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'insmotor_driver'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='lyapunov',
    maintainer_email='lyh249bcc5c@163.com',
    description='INSIM LAF series micro servo electric cylinder ROS2 driver',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'motor_node = insmotor_driver.motor_node:main',
        ],
    },
)
