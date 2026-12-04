from setuptools import find_packages, setup

package_name = 'atlas_missions'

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
    maintainer='ros',
    maintainer_email='ros@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'state_monitor = atlas_missions.state_monitor:main',
            'takeoff_land = atlas_missions.takeoff_land:main',
            'mission1 = atlas_missions.mission1:main',  
            'mission2 = atlas_missions.mission2:main',
            'mission3 = atlas_missions.mission3:main',
        ],
    },
)
