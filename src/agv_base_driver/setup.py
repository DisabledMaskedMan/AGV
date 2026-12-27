from setuptools import find_packages, setup

package_name = 'agv_base_driver'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='neardi',
    maintainer_email='neardi@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'lora_caller = agv_base_driver.lora_caller:main',
            'agv_base_driver_node = agv_base_driver.agv_base_driver_node:main',
            'agv_forward_1m_0p3mps = agv_base_driver.agv_forward_1m_0p3mps:main',
        ],
    },
)
