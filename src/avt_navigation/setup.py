from glob import glob

from setuptools import setup

package_name = 'avt_navigation'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AVT Subteam 4 (Navigation)',
    maintainer_email='avt@example.com',
    description='Route waypoints, route driver for mapping, and Nav2 route following.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'route_driver = avt_navigation.route_driver:main',
        'route_follower = avt_navigation.route_follower:main',
    ]},
)
