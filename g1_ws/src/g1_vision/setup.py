from setuptools import setup

package_name = 'g1_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/g1_vision.launch.py']),
    ],
    install_requires=['setuptools', 'flask'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='YOLO + fusion detections + pont HTTP',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'yolo_ugreen_node = g1_vision.yolo_ugreen_node:main',
            'merge_node = g1_vision.merge_node:main',
            'vision_http_bridge_node = g1_vision.vision_http_bridge_node:main',
        ],
    },
)
