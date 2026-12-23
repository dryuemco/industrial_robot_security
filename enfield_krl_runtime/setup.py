"""ENFIELD KRL runtime package setup."""
from setuptools import find_packages, setup

package_name = 'enfield_krl_runtime'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='Yunus Emre Cogurcu',
    maintainer_email='yunusemrecogurcu@gmail.com',
    description='KRL checker and motion simulator for the KUKA KR 3 R540. Not a KUKA controller.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={'console_scripts': ['krl_check = enfield_krl_runtime.cli:main']},
    package_data={package_name: ['config/*.json']},
)
