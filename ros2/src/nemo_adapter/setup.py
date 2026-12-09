from glob import glob
from setuptools import setup

setup(
    name='nemo_adapter',
    version='0.1.0',
    packages=['nemo_adapter'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/nemo_adapter']),
        ('share/nemo_adapter', ['package.xml']),
        ('share/nemo_adapter/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': [
        'adapter = nemo_adapter.adapter:main',
        'fake_robot = nemo_adapter.fake_robot:main',
        'go_to = nemo_adapter.go_to:main',
    ]},
)
