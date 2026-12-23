from glob import glob
from setuptools import setup
package_name = 'simtofly_yolo_tower'
setup(
    name=package_name, version='0.1.0', packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/models', glob('models/*.pt')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='ROS User', maintainer_email='user@example.com',
    description='ROS 2 TIC YOLOv8 tower detector', license='MIT',
    entry_points={'console_scripts': ['tower_detector = simtofly_yolo_tower.tower_detector:main']},
)
