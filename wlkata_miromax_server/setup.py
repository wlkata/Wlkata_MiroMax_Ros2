import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'wlkata_miromax_server'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'LICENSE'] + glob('README*.md')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='cxy',
    maintainer_email='136645224gg@gmail.com',
    description='WLKATA MiroMax serial server based on wlkatapython 1.0.0',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'miromax_server=wlkata_miromax_server.server_node:main',
            'joint_command_gui=wlkata_miromax_server.joint_command_gui:main',
        ],
    },
)
