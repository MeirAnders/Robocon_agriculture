from glob import glob
from setuptools import setup

name = 'c1_astra_yolo'
setup(
    name=name, version='0.2.0', packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml', 'README.md', 'NOTICE.md', 'LICENSE']),
        *[('share/' + name + '/' + directory, glob(directory + '/' + pattern))
          for directory, pattern in [('launch', '*.launch.py'), ('models', '*'),
                                     ('config', '*.yaml'), ('sample', '*.jpg')]]
    ],
    install_requires=['setuptools'], zip_safe=False,
    maintainer='ROBOCON Demo', maintainer_email='robotics@example.org',
    description='C1 and Astra Pro black cup tracker', license='Apache-2.0',
    entry_points={'console_scripts': [
        'tracker = c1_astra_yolo.node:main',
        'sample_sensors = c1_astra_yolo.sample_ros:main',
        'rig_setup = c1_astra_yolo.rig:main',
        'self_check = c1_astra_yolo.check:main',
    ]},
)
