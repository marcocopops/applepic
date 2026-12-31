import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'applepic_skills'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        # Links to learning/policies: one copy in the repository.
        (os.path.join('share', package_name, 'policies'), glob('policies/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Marc-Antoine Meunier',
    maintainer_email='38975865+marcocopops@users.noreply.github.com',
    description='Learned skills of the ApplePic arm, as ROS 2 actions.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'apple_holder = applepic_skills.apple_holder:main',
            'pick_server = applepic_skills.pick_server:main',
            'unload_server = applepic_skills.unload_server:main',
        ],
    },
)
