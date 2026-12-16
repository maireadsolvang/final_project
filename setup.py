from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'final_project'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*')))
        ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mairead',
    maintainer_email='mairead@mit.edu',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'cam_rect = final_project.cam_rect_node:main',
            'stereo_node = final_project.stereo_node:main',
            'test_node = final_project.test_node:main',
            'info_pub_node = final_project.info_pub_node:main'

        ],
    },
)
