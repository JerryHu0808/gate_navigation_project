from setuptools import setup

package_name = 'gate_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    author='jerryhu',
    author_email='jerryhu070808@gmail.com',
    description='Gate navigation node for ROS2 AUV task',
    entry_points={
        'console_scripts': [
            'gate_navigation = gate_navigation.gate_navigation:main',
        ],
    },
)
