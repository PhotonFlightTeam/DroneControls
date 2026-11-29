from setuptools import find_packages, setup

package_name = 'photon_flight_database_3D'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
         ['launch/flight_capture.launch.py', 'launch/post_processing.launch.py']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools', 'laspy[lazrs]', 'scipy'],
    zip_safe=True,
    maintainer='FreeCharles02',
    maintainer_email='charleskolb02@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
           'lidar_subscriber = photon_flight_database_3D.LiDARSubscriber:main',
           'Conversion_node = photon_flight_database_3D.LiDAR3DConversion:main',
           'Query_subscriber = photon_flight_database_3D.LiDARQuery:main'
        ],
    },
)
