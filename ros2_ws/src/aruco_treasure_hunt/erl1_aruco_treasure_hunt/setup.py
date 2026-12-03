from setuptools import setup

package_name = 'erl1_aruco_treasure_hunt'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/treasure_hunt.launch.py']),
        ('share/' + package_name + '/config', ['config/treasure_hunt.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Course assignment student',
    maintainer_email='student@example.com',
    description='ROS 2 ArUco Treasure Hunt visual servoing assignment',
    license='MIT',
    entry_points={'console_scripts': ['treasure_hunt = erl1_aruco_treasure_hunt.treasure_hunt_node:main']},
)
