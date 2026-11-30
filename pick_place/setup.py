from setuptools import find_packages, setup

package_name = 'pick_place'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ketan',
    maintainer_email='ketan10923@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
                    'play = pick_place.play:main',
                    'sequence = pick_place.sequence:main',
                    'sequence_moveit = pick_place.sequence_moveit:main',
                    'rod_pick = pick_place.rod_pick:main',
                    'rod_tilt = pick_place.rod_tilt:main',
                    'rod_insert = pick_place.rod_insert:main',
        ],
    },
)
