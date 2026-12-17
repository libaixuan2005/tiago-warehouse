from glob import glob
from setuptools import setup

setup(
    name='course_tiago', version='1.0.0', packages=['course_tiago'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/course_tiago']),
                ('share/course_tiago', ['package.xml']),
                *[('share/course_tiago/' + folder, glob(folder + '/*'))
                  for folder in ('launch', 'config', 'worlds')]],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Course Project', maintainer_email='student@example.com',
    description='Reproducible TIAGo visual fetch and delivery', license='MIT',
    entry_points={'console_scripts': [
        'mission = course_tiago.mission:main',
        'perception = course_tiago.perception:main',
        'localization = course_tiago.localization:main',
        'evaluate = course_tiago.evaluate:main',
        'course_report_logger = course_ugv.report_logger:main',
    ]},
)
