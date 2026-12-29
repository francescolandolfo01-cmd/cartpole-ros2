from setuptools import find_packages, setup

package_name = 'cartpole_py'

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
    maintainer='fraland',
    maintainer_email='francesco.landolfo01@gmail.com',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'fake_plant = cartpole_py.fake_plant:main',
            'state_monitor = cartpole_py.state_monitor:main',
            'reset_client = cartpole_py.reset_client:main',
        ],
    },
)
