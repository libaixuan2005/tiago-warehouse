from setuptools import setup
from glob import glob
import os

package_name = 'course_ugv'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml'),),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Course Staff',
    maintainer_email='course@university.edu',
    description='AI Unmanned Systems Course - UGV lab package',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'perception = course_ugv.perception:main',
            'patrol_system = course_ugv.patrol_system:main',
            'bt_patrol = course_ugv.bt_patrol:main',
            'bt_park = course_ugv.bt_park:main',
            'bt_energy = course_ugv.bt_energy:main',
            'sim_battery = course_ugv.sim_battery:main',
            'nav2_startup = course_ugv.nav2_startup:main',
            'bt_robust = course_ugv.bt_robust:main',
            'detection_relay = course_ugv.detection_relay:main',
            # 园区自主巡检完整 demo
            'park_patrol = course_ugv.park_patrol:main',
            'park_patrol_report = course_ugv.report_logger:main',
        ],
    },
)
