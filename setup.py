from setuptools import setup
package_name = 'resq_drone_control'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/control.launch.py']),
        ('share/' + package_name + '/config', ['config/control.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='RESQ-DRONE Team',
    maintainer_email='student@example.com',
    description='Manual control for RESQ-DRONE',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'control_node = resq_drone_control.control_node:main',
            'keyboard_teleop = resq_drone_control.keyboard_teleop:main',
        ],
    },
)
