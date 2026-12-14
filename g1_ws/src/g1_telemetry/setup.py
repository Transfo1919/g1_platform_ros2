from setuptools import setup

package_name = 'g1_telemetry'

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
    maintainer='you',
    maintainer_email='you@example.com',
    description='Telemetrie G1 : temperatures + batterie',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'telemetry_node = g1_telemetry.telemetry_node:main',
        ],
    },
)
