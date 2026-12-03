from glob import glob
import os
import re

from setuptools import find_packages, setup


package_name = 'mybot_explore'
HERE = os.path.dirname(os.path.abspath(__file__))


def _version():
    """版本只认 package.xml。

    2026-12-03 踩过：package.xml 改成 0.2.20，setup.py 里仍写死 0.2.18，
    结果 `importlib.metadata` 报旧版本，让人以为新代码没装上。
    """
    with open(os.path.join(HERE, 'package.xml'), encoding='utf-8') as handle:
        found = re.search(r'<version>([^<]+)</version>', handle.read())
    return found.group(1).strip() if found else '0.0.0'


setup(
    name=package_name,
    version=_version(),
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mybot Maintainer',
    maintainer_email='dev@example.com',
    description='Frontier-based autonomous exploration (static map + coverage layer).',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'explore_node = mybot_explore.node:main',
            'odom_shim = mybot_explore.odom_shim_node:main',
        ],
    },
)
