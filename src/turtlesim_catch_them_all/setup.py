from setuptools import find_packages, setup

package_name = 'turtlesim_catch_them_all'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yazdan Bayat',
    maintainer_email='yazdan@todo.todo',
    description='Autonomous target pursuit, target spawning and asynchronous catch service clients.',
    license='LicenseRef-NotSelected',
    entry_points={
        'console_scripts': [
            'turtle_controller = turtlesim_catch_them_all.turtle_controller:main',
            'turtle_spawner = turtlesim_catch_them_all.turtle_spawner:main',
        ],
    },
)
