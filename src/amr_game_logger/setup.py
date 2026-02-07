from setuptools import find_packages, setup

package_name = 'amr_game_logger'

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
    description='JSONL logging for AMR Game episodes',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'logger_node = amr_game_logger.logger_node:main',
        ],
    },
)
