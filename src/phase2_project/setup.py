import os
from glob import glob

from setuptools import setup

package_name = 'phase2_project'

setup(
    name=package_name,
    version='0.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Install every non-code folder so get_package_share_directory() finds it.
        # Without these lines the launch files crash with "file not found".
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.yaml') + glob('config/*.xml') + glob('config/*.rviz')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf') + glob('urdf/*.xacro')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*.pgm') + glob('maps/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Shehu Adekunmi',
    maintainer_email='you@example.com',
    description='ROS 2 roadmap robot package (Phase 1 + Phase 2)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # ---- keep your Phase 1 entries here ----

            # ---- Phase 2 ----
            'colour_detector = phase2_project.colour_detector:main',
            'mission_controller = phase2_project.mission_controller:main',
        ],
    },
)
