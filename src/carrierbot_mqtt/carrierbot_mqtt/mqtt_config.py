"""Shared MQTT broker, topic, and delivery configuration."""

MQTT_HOST = "103.179.190.242"
MQTT_PORT = 1883
MQTT_KEEPALIVE_INTERVAL = 5
MQTT_USERNAME = "client"
MQTT_PASSWORD = "viam1234"

MQTT_TOPICS = {
    "goal": "robot/goal",
    "water_intake": "robot/water_intake",
    "waypoints": "robot/waypoints",
    "arrival": "robot/arrival",
    "location": "robot/location",
    "velocity": "robot/velocity",
    "attendance": "robot/attendance",
    "battery": "robot/battery",
    "telemetry": "robot/telemetry",
    "xoay": "robot/xoay",
    "drive_mode": "robot/drive_mode",
    "cmd": "robot/cmd",  # GUI -> robot_manager: start/stop the robot launch
    "state": "robot/state",  # robot_manager -> GUI (retained)
    "scan_map": "robot/scan_map",  # map_stream -> GUI: map image while scanning
    "scan_pose": "robot/scan_pose",  # map_stream -> GUI: robot pose on that map
    "map_image": "robot/map_image",  # robot_manager -> GUI (retained): a saved map's image
}

MQTT_QOS = 0
MQTT_RETAIN = False
