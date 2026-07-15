import os

from setuptools import setup

package_name = 'terminal_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), [
            'launch/terminal_vision.launch.py',
            'launch/vision_server.launch.py',
            'launch/dual_validator.launch.py',
            'launch/image_collector.launch.py',
        ]),
        (os.path.join('share', package_name, 'config'), [
            'config/goods_location.yaml',
        ]),
        (os.path.join('share', package_name, 'model', 'best_openvino_model'), [
            'model/best_openvino_model/best.xml',
            'model/best_openvino_model/best.bin',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'vision_server = terminal_vision.vision_server:main',
            'dual_validator = terminal_vision.dual_validator:main',
            'image_collector = terminal_vision.image_collector:main',
        ],
    },
)
