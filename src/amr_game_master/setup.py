from setuptools import find_packages, setup

package_name = 'amr_game_master'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aaron',
    maintainer_email='aaron@todo.todo',
    description='Game logic node for AMR Game',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'game_master_node = amr_game_master.game_master_node:main',
        ],
    },
)
