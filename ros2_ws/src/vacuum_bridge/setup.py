from setuptools import setup

package_name = 'vacuum_bridge'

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
    entry_points={'console_scripts': ['bridge = vacuum_bridge.bridge_node:main',
                                        'imu = vacuum_bridge.imu_node:main']},
)
