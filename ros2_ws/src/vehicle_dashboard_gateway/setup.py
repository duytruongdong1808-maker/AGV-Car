from setuptools import find_packages, setup


package_name = 'vehicle_dashboard_gateway'


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/dashboard_gateway.launch.py']),
    ],
    install_requires=['setuptools', 'aiohttp>=3.8'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='Truong Dong Duy',
    maintainer_email='duy.truongdong1808@hcmut.edu.vn',
    description='Loopback-only HTTP and WebSocket gateway for the vehicle dashboard.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'dashboard_gateway = vehicle_dashboard_gateway.gateway:main',
        ],
    },
)
