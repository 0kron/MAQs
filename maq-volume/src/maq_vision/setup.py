import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'maq_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'models/acuity_vit'), glob('models/acuity_vit/*.json')),
        (os.path.join('share', package_name, 'models/hazmat_vit'), glob('models/hazmat_vit/*.json')),
        (os.path.join('share', package_name, 'models/gauge_vit'), glob('models/gauge_vit/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mateo',
    maintainer_email='mateoquirosaspron@gmail.com',
    description='Computer vision perception package for Unitree Go2 (YOLO, AprilTag, QR, and ViT classifiers)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'vision_node = maq_vision.vision_node:main',
        ],
    },
)
