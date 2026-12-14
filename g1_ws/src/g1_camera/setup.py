from setuptools import setup

package_name = 'g1_camera'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/g1_camera.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Camera bridges UGREEN + RealSense',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'ugreen_frame_bridge_node = g1_camera.ugreen_frame_bridge_node:main',
            'realsense_camera_node = g1_camera.realsense_camera_node:main',
        ],
    },
)
