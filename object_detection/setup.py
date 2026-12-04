from glob import glob

from setuptools import find_packages, setup

package_name = 'object_detection'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/tags', glob('tags/*.pdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='SK',
    maintainer_email='todo@todo.todo',
    description='RealSense + AprilTag detection publishing /object_pose; camera-guided pick for the PiPER',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'tag_detector = object_detection.tag_detector:main',
            'camera_pick = object_detection.camera_pick:main',
            'camera_insert = object_detection.camera_insert:main',
            'make_tags = object_detection.make_tags:main',
        ],
    },
)
