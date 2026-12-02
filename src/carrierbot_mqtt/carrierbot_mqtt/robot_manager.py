#!/usr/bin/env python3
"""Start and stop the robot launch from the GUI over MQTT.

Run it once on the Jetson in a terminal where ROS 2 and the workspace are sourced:

    ros2 run carrierbot_mqtt robot_manager

The GUI then sends JSON commands on robot/cmd:
    {"cmd": "start_nav", "map": "new_map2"}   start real_robot.launch.py with that map
    {"cmd": "stop"}                           stop the running launch
    {"cmd": "status"}                         publish robot/state again

and reads robot/state (retained JSON):
    {"state": "offline|idle|starting|running|stopping|error", "map": ..., "maps": [...],
     "message": ..., "log": ..., "stamp": ...}

Only these fixed commands are accepted; nothing from MQTT is run as a shell command.
"""

import argparse
import glob
import json
import os
import signal
import subprocess
import threading
import time
from collections import deque

import paho.mqtt.client as mqtt

from .mqtt_config import (
    MQTT_HOST,
    MQTT_KEEPALIVE_INTERVAL,
    MQTT_PASSWORD,
    MQTT_PORT,
    MQTT_TOPICS,
    MQTT_USERNAME,
)

DEFAULT_WORKSPACE = os.path.expanduser('~/Documents/carrierbot_ws')
# Maps are read straight from src (not install), so a git pull adds a map without a build
MAPS_SUBDIR = os.path.join('src', 'carrierbot_bringup', 'maps')
LOG_DIR = os.path.expanduser('~/.ros/robot_manager')
LIDAR_GLOB = '/dev/serial/by-id/*CP2102N*'
# real_robot.launch.py starts the waypoint bridge at 14 s; until then the robot cannot take a route
STARTUP_SECONDS = 15.0
STOP_SIGINT_TIMEOUT = 20.0
STOP_SIGTERM_TIMEOUT = 5.0
COMMAND_QOS = 1


def log(text):
    print(f'[robot_manager {time.strftime("%H:%M:%S")}] {text}', flush=True)


class RobotManager:
    def __init__(self, workspace):
        self.maps_dir = os.path.join(workspace, MAPS_SUBDIR)
        self.lock = threading.Lock()
        self.process = None
        self.log_file = None
        self.log_path = ''
        self.stop_requested = False
        self.state = 'idle'
        self.current_map = ''
        self.message = ''
        self.started_at = 0.0

        self.client = mqtt.Client()
        self.client.username_pw_set(MQTT_USERNAME, MQTT_PASSWORD)
        # Broker clears the retained state to offline if this program dies or loses the link
        self.client.will_set(MQTT_TOPICS['state'], json.dumps({'state': 'offline'}),
                             qos=COMMAND_QOS, retain=True)
        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message
        self.client.reconnect_delay_set(min_delay=1, max_delay=5)

    # ---------------- maps ----------------
    def list_maps(self):
        names = []
        for path in sorted(glob.glob(os.path.join(self.maps_dir, '*.yaml'))):
            names.append(os.path.splitext(os.path.basename(path))[0])
        return names

    # ---------------- MQTT ----------------
    def run(self):
        os.makedirs(LOG_DIR, exist_ok=True)
        log(f'Maps folder: {self.maps_dir} ({len(self.list_maps())} maps)')
        self.client.connect_async(MQTT_HOST, MQTT_PORT, MQTT_KEEPALIVE_INTERVAL)
        self.client.loop_start()
        try:
            while True:
                time.sleep(0.5)
                self.watch_process()
        except KeyboardInterrupt:
            log('Ctrl+C: stopping the launch and exiting')
        finally:
            self.stop_launch(wait=True)
            self.client.publish(MQTT_TOPICS['state'], json.dumps({'state': 'offline'}),
                                qos=COMMAND_QOS, retain=True).wait_for_publish(timeout=2.0)
            self.client.loop_stop()
            self.client.disconnect()

    def on_connect(self, client, _userdata, _flags, result_code):
        log(f'Connected to MQTT broker (rc={result_code})')
        client.subscribe(MQTT_TOPICS['cmd'], COMMAND_QOS)
        self.publish_state()

    def on_message(self, _client, _userdata, message):
        try:
            command = json.loads(message.payload.decode('utf-8'))
        except (UnicodeDecodeError, json.JSONDecodeError):
            log('robot/cmd must be JSON, ignored')
            return
        if not isinstance(command, dict):
            log('robot/cmd must be a JSON object, ignored')
            return
        name = command.get('cmd')
        log(f'Command: {command}')
        if name == 'start_nav':
            self.start_nav(command.get('map'))
        elif name == 'stop':
            # Stopping waits up to ~25 s, so do it off the MQTT thread
            threading.Thread(target=self.stop_launch, daemon=True).start()
        elif name == 'status':
            self.publish_state()
        else:
            log(f'Unknown command {name!r}, ignored')
            self.publish_state(message=f'Unknown command {name!r}')

    def publish_state(self, message=None):
        with self.lock:
            if message is not None:
                self.message = message
            payload = {
                'state': self.state,
                'map': self.current_map,
                'maps': self.list_maps(),
                'message': self.message,
                'log': self.log_path,
                'stamp': time.time(),
            }
        self.client.publish(MQTT_TOPICS['state'], json.dumps(payload), qos=COMMAND_QOS, retain=True)

    def set_state(self, state, message=''):
        with self.lock:
            self.state = state
            self.message = message
        log(f'State: {state} {message}'.rstrip())
        self.publish_state()

    # ---------------- launch ----------------
    def start_nav(self, map_name):
        with self.lock:
            busy = self.process is not None
        if busy:
            self.publish_state(message='Robot is already running; stop it first')
            return
        maps = self.list_maps()
        # Only a name from the maps folder is accepted, never a path from MQTT
        if map_name not in maps:
            self.set_state('error', f'Unknown map {map_name!r}')
            return

        lidar_ports = sorted(glob.glob(LIDAR_GLOB))
        if not lidar_ports:
            self.set_state('error', 'LiDAR not found (/dev/serial/by-id/*CP2102N*)')
            return

        command = [
            'ros2', 'launch', 'carrierbot_bringup', 'real_robot.launch.py',
            'drive_mode:=2',
            'guidance_mode:=fablab_los_pd',
            f'serial_port:={os.path.realpath(lidar_ports[0])}',
            f'map:={os.path.join(self.maps_dir, map_name + ".yaml")}',
        ]
        log_path = os.path.join(LOG_DIR, f'launch_{time.strftime("%Y%m%d_%H%M%S")}.log')
        log(f'Starting: {" ".join(command)}')
        log(f'Launch output: {log_path}')
        try:
            log_file = open(log_path, 'w', buffering=1)
            # Own process group, so stop can signal ros2 launch and every node it started
            process = subprocess.Popen(command, stdout=log_file, stderr=subprocess.STDOUT,
                                       stdin=subprocess.DEVNULL, start_new_session=True)
        except OSError as error:
            self.set_state('error', f'Could not start the launch: {error}')
            return

        with self.lock:
            self.process = process
            self.log_file = log_file
            self.log_path = log_path
            self.current_map = map_name
            self.stop_requested = False
            self.started_at = time.time()
        self.set_state('starting', f'Starting with map {map_name}')

    def watch_process(self):
        with self.lock:
            process = self.process
            state = self.state
            started_at = self.started_at
            stop_requested = self.stop_requested
        if process is None:
            return
        return_code = process.poll()
        if return_code is None:
            if state == 'starting' and time.time() - started_at >= STARTUP_SECONDS:
                self.set_state('running', f'Running with map {self.current_map}')
            return
        if stop_requested:
            return  # stop_launch reports idle itself
        tail = self.log_tail()
        self.clear_process()
        self.set_state('error', f'Launch exited (code {return_code}): {tail}')

    def stop_launch(self, wait=False):
        with self.lock:
            process = self.process
            if process is not None:
                self.stop_requested = True
        if process is None:
            self.publish_state(message='Robot is not running')
            return
        self.set_state('stopping', 'Stopping the robot launch')
        try:
            group = os.getpgid(process.pid)
        except ProcessLookupError:
            group = None
        for sig, timeout in ((signal.SIGINT, STOP_SIGINT_TIMEOUT),
                             (signal.SIGTERM, STOP_SIGTERM_TIMEOUT),
                             (signal.SIGKILL, 5.0)):
            if group is not None:
                try:
                    os.killpg(group, sig)
                except ProcessLookupError:
                    break
            try:
                process.wait(timeout=timeout)
                break
            except subprocess.TimeoutExpired:
                log(f'Launch still running after {sig.name}')
        self.clear_process()
        self.set_state('idle', 'Robot stopped')

    def clear_process(self):
        with self.lock:
            self.process = None
            self.stop_requested = False
            if self.log_file is not None:
                self.log_file.close()
                self.log_file = None

    def log_tail(self, lines=3):
        try:
            with open(self.log_path, 'r', errors='replace') as file:
                tail = deque(file, maxlen=lines)
            return ' | '.join(line.strip() for line in tail)
        except OSError:
            return ''


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--workspace', default=DEFAULT_WORKSPACE,
                        help=f'carrierbot workspace (default {DEFAULT_WORKSPACE})')
    # ros2 run may append --ros-args; ignore anything unknown
    parsed, _unknown = parser.parse_known_args(args)

    def exit_on_signal(_signum, _frame):
        raise KeyboardInterrupt

    # Closing the terminal or kill: still stop the launch instead of leaving it running alone
    signal.signal(signal.SIGTERM, exit_on_signal)
    signal.signal(signal.SIGHUP, exit_on_signal)
    RobotManager(parsed.workspace).run()


if __name__ == '__main__':
    main()
