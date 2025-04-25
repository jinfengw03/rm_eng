from setuptools import find_packages, setup

package_name = 'd435i_test'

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
    maintainer='Jinfeng Wang',
    maintainer_email='jinfeng.wang25@gmail.com',
    description='Experimental D435i PointCloud2 center-pixel inspection utility.',
    license='MIT AND Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'd435i_test = d435i_test.d435i_test:main'
        ],
    },
)
