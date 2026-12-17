from glob import glob
from setuptools import setup

setup(name='course_warehouse',version='0.1.0',packages=['course_warehouse'],
 data_files=[('share/ament_index/resource_index/packages',['resource/course_warehouse']),
 ('share/course_warehouse',['package.xml']),
 *[('share/course_warehouse/'+d,glob(d+'/*')) for d in ['config','launch']]],
 install_requires=['setuptools'],license='MIT',
 entry_points={'console_scripts':[
  'fleet = course_warehouse.fleet:main',
  'localization = course_warehouse.localization:main',
  'robot_ready = course_warehouse.bootstrap:main',
 ]})
