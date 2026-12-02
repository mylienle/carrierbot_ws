#!/usr/bin/env python3
"""Send the map being scanned and the robot pose to the GUI over MQTT.

slam_toolbox.launch.py starts this node when stream_map:=true (robot_manager does that
for a scan started from the GUI).

    /map (OccupancyGrid)              -> robot/scan_map  {"width", "height", "resolution",
                                         "origin_x", "origin_y", "png": base64, "stamp"}
    TF map -> base_footprint          -> robot/scan_pose {"x", "y", "theta"}  (theta in degrees)

The PNG uses the map_saver colours (free white, occupied black, unknown grey) with the
first image row at the top of the map, like the saved .pgm.
"""

import base64
import json
import math
import struct
import time
import zlib

import numpy as np
import paho.mqtt.client as mqtt
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from .mqtt_config import (
    MQTT_HOST,
    MQTT_KEEPALIVE_INTERVAL,
    MQTT_PASSWORD,
    MQTT_PORT,
    MQTT_TOPICS,
    MQTT_USERNAME,
)

MAP_FRAME = 'map'
BASE_FRAME = 'base_footprint'
POSE_PERIOD = 0.5
# A new map is sent at most this often; an unchanged map is sent again so a GUI opened later gets it
MAP_MIN_PERIOD = 2.0
MAP_REPEAT_PERIOD = 5.0
# Same thresholds as map_saver (trinary): occupied >= 65 %, free <= 25 %
OCCUPIED_THRESHOLD = 65
FREE_THRESHOLD = 25


def png_chunk(kind, data):
    chunk = kind + data
    return struct.pack('>I', len(data)) + chunk + struct.pack('>I', zlib.crc32(chunk) & 0xFFFFFFFF)


def encode_gray_png(image):
    """8-bit grayscale numpy image (rows, cols) -> PNG bytes, without extra libraries."""
    height, width = image.shape
    # Each PNG row starts with filter type 0 (none)
    raw = np.zeros((height, width + 1), dtype=np.uint8)
    raw[:, 1:] = image
    header = struct.pack('>IIBBBBB', width, height, 8, 0, 0, 0, 0)
    return (b'\x89PNG\r\n\x1a\n' + png_chunk(b'IHDR', header)
            + png_chunk(b'IDAT', zlib.compress(raw.tobytes(), 6)) + png_chunk(b'IEND', b''))


def grid_to_image(msg):
    data = np.asarray(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
    image = np.full(data.shape, 205, dtype=np.uint8)  # unknown
    image[(data >= 0) & (data <= FREE_THRESHOLD)] = 254
    image[data >= OCCUPIED_THRESHOLD] = 0
    # OccupancyGrid row 0 is the bottom of the map; image row 0 is the top
    return np.flipud(image)


class MapStream(Node):
    def __init__(self):
        super().__init__('mqtt_map_stream')
        self.latest_map = None
        self.map_changed = False
        self.last_map_sent = 0.0
        self.map_payload = None

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(POSE_PERIOD, self.publish_pose)
        self.create_timer(0.5, self.publish_map)

        self.mqttc = mqtt.Client()
        self.mqttc.username_pw_set(MQTT_USERNAME, MQTT_PASSWORD)
        self.mqttc.reconnect_delay_set(min_delay=1, max_delay=5)
        self.mqttc.connect_async(MQTT_HOST, MQTT_PORT, MQTT_KEEPALIVE_INTERVAL)
        self.mqttc.loop_start()
        self.get_logger().info('Map stream: /map -> robot/scan_map, pose -> robot/scan_pose')

    def map_callback(self, msg):
        self.latest_map = msg
        self.map_changed = True

    def publish_map(self):
        now = time.time()
        if self.map_changed and now - self.last_map_sent >= MAP_MIN_PERIOD:
            msg = self.latest_map
            self.map_changed = False
            try:
                png = encode_gray_png(grid_to_image(msg))
            except ValueError as error:  # data length does not match width * height
                self.get_logger().warn(f'Bad map message: {error}')
                return
            origin = msg.info.origin.position
            self.map_payload = json.dumps({
                'width': msg.info.width,
                'height': msg.info.height,
                'resolution': msg.info.resolution,
                'origin_x': origin.x,
                'origin_y': origin.y,
                'png': base64.b64encode(png).decode('ascii'),
                'stamp': now,
            })
        elif self.map_payload is None or now - self.last_map_sent < MAP_REPEAT_PERIOD:
            return
        if self.mqttc.is_connected():
            self.mqttc.publish(MQTT_TOPICS['scan_map'], self.map_payload, qos=0)
            self.last_map_sent = now

    def publish_pose(self):
        if not self.mqttc.is_connected():
            return
        try:
            transform = self.tf_buffer.lookup_transform(MAP_FRAME, BASE_FRAME, Time())
        except TransformException:
            return  # SLAM has not published map -> odom yet
        t = transform.transform.translation
        q = transform.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        payload = {'x': round(t.x, 3), 'y': round(t.y, 3), 'theta': round(math.degrees(yaw), 1)}
        self.mqttc.publish(MQTT_TOPICS['scan_pose'], json.dumps(payload), qos=0)

    def destroy_node(self):
        self.mqttc.loop_stop()
        self.mqttc.disconnect()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MapStream()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
