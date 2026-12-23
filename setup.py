from glob import glob

from setuptools import find_packages, setup

package = 'tb4_formation'
setup(
    name=package,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package]),
        ('share/' + package, ['package.xml']),
        *[(f'share/{package}/{directory}', glob(f'{directory}/*.*'))
          for directory in ('launch', 'config', 'rviz', 'worlds')],
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=False,
    maintainer='Formation workspace maintainers',
    maintainer_email='maintainers@example.com',
    description='Centralized path-history formation control for three TurtleBot 4 robots.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'coordinator = tb4_formation.coordinator:main',
        'local_guard = tb4_formation.local_guard:main',
        'display = tb4_formation.display:main',
        'graph_trial = tb4_formation.graph_trial:main',
        'bag_metrics = tb4_formation.bag_metrics:main',
    ]},
)
