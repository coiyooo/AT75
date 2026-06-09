from setuptools import find_packages, setup

package_name = 'aw01_pico_servo'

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
    maintainer='lico',
    maintainer_email='ls1263871081@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'aw01_servo_twist_test = aw01_pico_servo.aw01_servo_twist_test:main',
            'pico_udp_debug = aw01_pico_servo.pico_udp_debug:main',
            'pico_to_servo_node = aw01_pico_servo.pico_to_servo_node:main',
        ],
    },
)
