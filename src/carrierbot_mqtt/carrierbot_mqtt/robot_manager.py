#!/usr/bin/env python3
"""Start and stop the robot launch from the GUI over MQTT.

Run it once on the Jetson in a terminal where ROS 2 and the workspace are sourced:

    ros2 run carrierbot_mqtt robot_manager

The GUI then sends JSON commands on robot/cmd:
    {"cmd": "start_nav", "map": "new_map2"}   start real_robot.launch.py with that map
    {"cmd": "start_mapping"}                  start slam_toolbox.launch.py to scan a new map
                                              (drive with the gamepad, drive_mode 1)
    {"cmd": "save_map", "name": "lab_2"}      save the map being scanned to maps/lab_2.yaml
    {"cmd": "get_map", "map": "lab_2"}        send that map's image on robot/map_image
    {"cmd": "stop"}                           stop the running launch
    {"cmd": "status"}                         publish robot/state again

and reads robot/state (retained JSON):
    {"state": "offline|idle|starting|running|stopping|error|busy", "mode": "nav|mapping|",
     "map": ..., "maps": [...], "message": ..., "log": ..., "saving": bool,
     "save_result": {"name", "ok", "message", "stamp"} or null, "stamp": ...}

robot/map_image (retained JSON) holds the last map asked for, and the map of every start_nav:
    {"name", "resolution", "origin_x", "origin_y", "encoding": "zlib",
     "image": base64 of the zlib-compressed image file (.pgm as saved), "stamp"}

While scanning, map_stream (started by the SLAM launch) sends the map image on
robot/scan_map and the robot pose on robot/scan_pose.

"busy" means a robot launch was started by hand on the Jetson (not by this program): Start is
refused until it is stopped there, so two launches never share the LiDAR and the board.
Maps saved by hand into the maps folder are listed within a few seconds.

Only these fixed commands are accepted; nothing from MQTT is run as a shell command.
"""

import argparse
import base64
import glob
import json
import os
import re
import signal
import subprocess
import threading
import time
import zlib
from collections import deque

import paho.mqtt.client as mqtt
import yaml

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
# slam_toolbox.launch.py starts SLAM at 5 s and the map stream at 7 s
MAPPING_STARTUP_SECONDS = 8.0
# New map names: letters, digits, _ and -, so the name is always a plain file name
MAP_NAME_PATTERN = re.compile(r'^[A-Za-z0-9_-]{1,40}$')
SAVE_TIMEOUT = 30.0
# map_saver_cli waits this long for a /map message (Foxy parameter, milliseconds)
SAVE_MAP_TIMEOUT_MS = 10000
SAVE_ATTEMPTS = 3
STOP_SIGINT_TIMEOUT = 20.0
STOP_SIGTERM_TIMEOUT = 5.0
COMMAND_QOS = 1
# A process matching this is a robot launch (nav or scan). Checked while this program runs none.
ROBOT_PROCESS_PATTERN = re.compile(
    r'ros2 launch carrierbot_|\b(rplidar_node|ros2_control_node|sync_slam_toolbox_node|'
    r'async_slam_toolbox_node|fablab_guidance_node|cartographer_node)\b')
# How often the maps folder and hand-started launches are checked
FOLDER_CHECK_SECONDS = 2.0
# A map image larger than this is not sent (the saved maps are 0.1-2 MB)
MAP_IMAGE_MAX_BYTES = 8 * 1024 * 1024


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
        self.mode = ''
        self.current_map = ''
        self.message = ''
        self.started_at = 0.0
        self.startup_seconds = STARTUP_SECONDS
        self.saving = False
        self.save_result = None
        self.published_maps = None
        self.last_check = 0.0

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

    def map_image_payload(self, map_name):
        """The map's .yaml values and image file, ready for robot/map_image (or an error text)."""
        yaml_path = os.path.join(self.maps_dir, map_name + '.yaml')
        try:
            with open(yaml_path, 'r') as file:
                config = yaml.safe_load(file)
            resolution = float(config['resolution'])
            origin_x, origin_y = float(config['origin'][0]), float(config['origin'][1])
            image_name = str(config['image'])
        except (OSError, yaml.YAMLError, KeyError, IndexError, TypeError, ValueError) as error:
            return None, f'Cannot read {map_name}.yaml: {error}'
        image_path = image_name if os.path.isabs(image_name) else os.path.join(self.maps_dir, image_name)
        if not os.path.isfile(image_path):
            # Some yaml files keep an absolute path from another computer; use the file next to it
            image_path = os.path.join(self.maps_dir, os.path.basename(image_name))
        try:
            if os.path.getsize(image_path) > MAP_IMAGE_MAX_BYTES:
                return None, f'Map image {image_path} is too large to send'
            with open(image_path, 'rb') as file:
                image = file.read()
        except OSError as error:
            return None, f'Cannot read the map image: {error}'
        return {
            'name': map_name,
            'resolution': resolution,
            'origin_x': origin_x,
            'origin_y': origin_y,
            'encoding': 'zlib',
            'image': base64.b64encode(zlib.compress(image, 6)).decode('ascii'),
            'stamp': time.time(),
        }, ''

    def publish_map_image(self, map_name):
        # Only a name from the maps folder is accepted, never a path from MQTT
        if map_name not in self.list_maps():
            self.publish_state(message=f'Unknown map {map_name!r}')
            return
        payload, error = self.map_image_payload(map_name)
        if payload is None:
            log(error)
            self.publish_state(message=error)
            return
        text = json.dumps(payload)
        log(f'Map image {map_name}: {len(text) // 1024} kB on {MQTT_TOPICS["map_image"]}')
        self.client.publish(MQTT_TOPICS['map_image'], text, qos=COMMAND_QOS, retain=True)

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
                if time.time() - self.last_check >= FOLDER_CHECK_SECONDS:
                    self.last_check = time.time()
                    self.watch_outside()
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
        elif name == 'start_mapping':
            self.start_mapping()
        elif name == 'save_map':
            self.save_map(command.get('name'))
        elif name == 'get_map':
            self.publish_map_image(command.get('map'))
        elif name == 'stop':
            # Stopping waits up to ~25 s, so do it off the MQTT thread
            threading.Thread(target=self.stop_launch, daemon=True).start()
        elif name == 'status':
            self.publish_state()
        else:
            log(f'Unknown command {name!r}, ignored')
            self.publish_state(message=f'Unknown command {name!r}')

    def publish_state(self, message=None):
        maps = self.list_maps()
        with self.lock:
            self.published_maps = maps
            if message is not None:
                self.message = message
            payload = {
                'state': self.state,
                'mode': self.mode,
                'map': self.current_map,
                'maps': maps,
                'message': self.message,
                'log': self.log_path,
                'saving': self.saving,
                'save_result': self.save_result,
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
    def busy(self):
        with self.lock:
            return self.process is not None

    def hand_started_launch(self):
        """Command line of a robot launch not started by this program, else ''."""
        with self.lock:
            own_group = self.process.pid if self.process is not None else None
        try:
            output = subprocess.run(['ps', '-eo', 'pgid=,args='], capture_output=True, text=True,
                                    timeout=5).stdout
        except (OSError, subprocess.SubprocessError):
            return ''
        for line in output.splitlines():
            group, _, args = line.strip().partition(' ')
            if own_group is not None and group == str(own_group):
                continue
            if ROBOT_PROCESS_PATTERN.search(args):
                return args.strip()
        return ''

    def refuse_if_hand_started(self):
        """True (and state busy) when a hand-started launch is running."""
        other = self.hand_started_launch()
        if other:
            self.set_state('busy', f'Started by hand on the Jetson, stop it there first: {other[:120]}')
        return bool(other)

    def watch_outside(self):
        """Show a launch started by hand as busy, and list maps saved by hand."""
        if not self.busy():
            other = self.hand_started_launch()
            with self.lock:
                state = self.state
            if other and state != 'busy':
                log(f'Launch started by hand: {other}')
                self.set_state('busy', f'Started by hand on the Jetson, stop it there first: {other[:120]}')
                return
            if not other and state == 'busy':
                self.set_state('idle', 'Robot stopped')
                return
        with self.lock:
            published = self.published_maps
        if published is not None and self.list_maps() != published:
            log('Maps folder changed')
            self.publish_state()

    def lidar_port(self):
        lidar_ports = sorted(glob.glob(LIDAR_GLOB))
        if not lidar_ports:
            self.set_state('error', 'LiDAR not found (/dev/serial/by-id/*CP2102N*)')
            return None
        return os.path.realpath(lidar_ports[0])

    def start_nav(self, map_name):
        if self.busy():
            self.publish_state(message='Robot is already running; stop it first')
            return
        if self.refuse_if_hand_started():
            return
        # Only a name from the maps folder is accepted, never a path from MQTT
        if map_name not in self.list_maps():
            self.set_state('error', f'Unknown map {map_name!r}')
            return
        port = self.lidar_port()
        if port is None:
            return
        command = [
            'ros2', 'launch', 'carrierbot_bringup', 'real_robot.launch.py',
            'drive_mode:=2',
            'guidance_mode:=fablab_los_pd',
            f'serial_port:={port}',
            f'map:={os.path.join(self.maps_dir, map_name + ".yaml")}',
        ]
        self.start_launch(command, 'nav', map_name, STARTUP_SECONDS, f'Starting with map {map_name}')
        # Every GUI then shows the map the robot runs on
        self.publish_map_image(map_name)

    def start_mapping(self):
        if self.busy():
            self.publish_state(message='Robot is already running; stop it first')
            return
        if self.refuse_if_hand_started():
            return
        port = self.lidar_port()
        if port is None:
            return
        # drive_mode 1: the board takes the gamepad, so the operator drives while it scans
        command = [
            'ros2', 'launch', 'carrierbot_slam', 'slam_toolbox.launch.py',
            'drive_mode:=1',
            f'serial_port:={port}',
            'use_rviz:=false',
            'stream_map:=true',
        ]
        self.start_launch(command, 'mapping', '', MAPPING_STARTUP_SECONDS,
                          'Starting the map scan (drive with the gamepad)')

    def start_launch(self, command, mode, map_name, startup_seconds, message):
        log_path = os.path.join(LOG_DIR, f'{mode}_{time.strftime("%Y%m%d_%H%M%S")}.log')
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
            self.mode = mode
            self.current_map = map_name
            self.startup_seconds = startup_seconds
            self.stop_requested = False
            self.started_at = time.time()
            self.save_result = None
        self.set_state('starting', message)

    def watch_process(self):
        with self.lock:
            process = self.process
            state = self.state
            mode = self.mode
            started_at = self.started_at
            startup_seconds = self.startup_seconds
            stop_requested = self.stop_requested
        if process is None:
            return
        return_code = process.poll()
        if return_code is None:
            if state == 'starting' and time.time() - started_at >= startup_seconds:
                if mode == 'mapping':
                    self.set_state('running', 'Scanning: drive the robot with the gamepad')
                else:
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
            self.mode = ''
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

    # ---------------- saving a scanned map ----------------
    def save_map(self, name):
        with self.lock:
            scanning = (self.process is not None and self.mode == 'mapping'
                        and self.state == 'running')
            saving = self.saving
        if not scanning:
            self.finish_save(name, False, 'No map scan is running')
            return
        if saving:
            self.publish_state(message='Already saving a map')
            return
        if not isinstance(name, str) or not MAP_NAME_PATTERN.match(name):
            self.finish_save(name, False, 'Map name: use 1-40 letters, digits, _ or -')
            return
        if name in self.list_maps():
            self.finish_save(name, False, f'A map named {name} already exists')
            return
        with self.lock:
            self.saving = True
        self.publish_state(message=f'Saving map {name}...')
        threading.Thread(target=self.run_map_saver, args=(name,), daemon=True).start()

    def run_map_saver(self, name):
        path = os.path.join(self.maps_dir, name)
        # Foxy map_saver defaults: volatile /map subscription and a 2 s timeout. slam_toolbox
        # publishes /map only every 5 s (transient local), so take the latched map and wait longer.
        command = ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', path,
                   '--ros-args', '-p', 'map_subscribe_transient_local:=true',
                   '-p', f'save_map_timeout:={SAVE_MAP_TIMEOUT_MS}']
        reason = ''
        for attempt in range(1, SAVE_ATTEMPTS + 1):
            log(f'Saving map (attempt {attempt}): {" ".join(command)}')
            try:
                result = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                        stdin=subprocess.DEVNULL, timeout=SAVE_TIMEOUT,
                                        universal_newlines=True)
                output = (result.stdout or '').strip()
                if output:
                    log(f'map_saver_cli output:\n{output}')
                lines = output.splitlines()
                # The last line is always "Destroying"; report the line that says what failed
                errors = [line for line in lines if 'ERROR' in line or 'Failed' in line]
                reason = (errors or lines or [f'exit code {result.returncode}'])[-1]
                if result.returncode == 0 and os.path.isfile(path + '.yaml'):
                    self.finish_save(name, True, f'Saved map {name}')
                    return
            except (OSError, subprocess.TimeoutExpired) as error:
                reason = str(error)
            log(f'map_saver_cli failed: {reason}')
        self.finish_save(name, False, f'Could not save map {name}: {reason}')

    def finish_save(self, name, ok, message):
        log(message)
        with self.lock:
            self.saving = False
            self.save_result = {'name': name, 'ok': ok, 'message': message, 'stamp': time.time()}
        # The maps list in the state now includes the new map
        self.publish_state(message=message)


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
