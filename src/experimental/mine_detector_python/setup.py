from setuptools import find_packages, setup

package_name = 'mine_detector_python'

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
    description='Experimental Python Ultralytics YOLO mine detector (Phase 3 pending).',
    license='MIT AND Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mine_detector = mine_detector_python.mine_detector:main',
        ],
    },
)
