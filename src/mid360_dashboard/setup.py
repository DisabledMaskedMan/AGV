from glob import glob
from setuptools import setup

setup(
    name='mid360_dashboard', version='0.1.0', packages=['mid360_dashboard'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/mid360_dashboard']),
        ('share/mid360_dashboard', ['package.xml', 'README.md']),
        ('share/mid360_dashboard/launch', glob('launch/*.launch.py')),
    ],
    package_data={'mid360_dashboard': ['static/*']},
    install_requires=['setuptools', 'aiohttp>=3.9,<4'],
    zip_safe=False,
    maintainer='neardi', maintainer_email='neardi@example.com',
    description='Unified lidar workbench', license='Apache-2.0',
    entry_points={'console_scripts': ['dashboard = mid360_dashboard.server:main']},
)
