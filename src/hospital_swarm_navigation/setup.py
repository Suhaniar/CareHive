from glob import glob

from setuptools import find_packages, setup

package_name = 'hospital_swarm_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ankan Mondal',
    maintainer_email='ankan.mondal@rekise.com',
    description='Drive a robot to a named place: LQR path following on a Nav2 path.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'navigator = hospital_swarm_navigation.navigator:main',
            'goto = hospital_swarm_navigation.goto:main',
        ],
    },
)
