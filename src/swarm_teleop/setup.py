from setuptools import find_packages, setup

package_name = 'swarm_teleop'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ankan Mondal',
    maintainer_email='ankan.mondal@rekise.com',
    description='Multi-robot joystick teleop for the hospital swarm.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'swarm_teleop_node = swarm_teleop.swarm_teleop_node:main',
        ],
    },
)
