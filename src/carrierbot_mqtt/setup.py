from setuptools import setup

package_name = 'carrierbot_mqtt'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/goal_subscriber.launch.py']),
        ('share/' + package_name + '/launch', ['launch/reach_goal.launch.py']),
        ('share/' + package_name + '/launch', ['launch/xoay_rfid.launch.py']),
    ],
    install_requires=['setuptools', 'paho-mqtt'],
    zip_safe=True,
    maintainer='duybuntu',
    maintainer_email='quangduy160204@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'goal_subscriber = carrierbot_mqtt.goal_subscriber:main',
            'fablab_waypoint_bridge = carrierbot_mqtt.fablab_waypoint_bridge:main',
            'reach_goal = carrierbot_mqtt.reach_goal:main',
            'xoay_subscriber = carrierbot_mqtt.xoay_subscriber:main',
            'rfid_publisher = carrierbot_mqtt.rfid_publisher:main',
            'location_publisher = carrierbot_mqtt.location_publisher:main',
            'velocity_publisher = carrierbot_mqtt.velocity_publisher:main',
            'robot_manager = carrierbot_mqtt.robot_manager:main',
            'map_stream = carrierbot_mqtt.map_stream:main',
        ],
    },
)
