from setuptools import setup

package_name = 'g1_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'fastapi>=0.115', 'uvicorn[standard]>=0.30'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Pont FastAPI <-> ROS2',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'bridge_node = g1_bridge.bridge_node:main',
        ],
    },
)
