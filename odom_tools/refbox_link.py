#!/usr/bin/env python3
"""No motion. The robot's own RefBox connection (competition day: the referee hosts the RefBox, the robot
joins with its own IP). Uses mqtt_mini.py, nothing to install.

  - publishes the robot's FIELD pose {"x","y","yaw"} (m, rad) to <ip>/pose at 5 Hz (RefBox beacons)
  - keeps ~/odom_tools/refbox_state.json up to date: phase, game_state, team, route/remaining/reached,
    machines (only from PRODUCTION, the RefBox ground truth), link status
  - sends every report file dropped in ~/odom_tools/refbox_outbox/ (a JSON list of
    {"machine","x","y","yaw"}) to <ip>/machine_report, then moves it to refbox_outbox/sent/

Settings: ~/odom_tools/refbox_config.json {"broker": "<referee IP>", "port": 1883, "topic_ip": "auto"}
("auto" = this robot's IP on the route to the broker, which is what the bridge's TEAM_MAPPING uses).
  refbox_link.py [--broker IP] [--port 1883] [--topic-ip IP]
"""
import argparse
import glob
import json
import math
import os
import shutil
import signal
import socket
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mqtt_mini import MiniMQTT                                  # noqa: E402

HOME = os.path.expanduser('~/odom_tools')
CONFIG = os.path.join(HOME, 'refbox_config.json')
STATE = os.path.join(HOME, 'refbox_state.json')
OUTBOX = os.path.join(HOME, 'refbox_outbox')


def my_ip_towards(host):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((host, 1))
        return s.getsockname()[0]
    finally:
        s.close()


class Link:
    def __init__(self, broker, port, topic_ip):
        self.broker, self.port, self.ip = broker, port, topic_ip
        self.st = {'phase': None, 'game_state': None, 'team': None, 'route': [], 'remaining': [], 'reached': [],
                   'machines': [], 'updated': None,
                   'link': {'connected': False, 'broker': f'{broker}:{port}', 'topic_ip': topic_ip,
                            'beacons_sent': 0, 'last_rx': None, 'reports_sent': 0, 'error': None}}
        self.lock = threading.Lock()
        self.client = None
        self.write()

    def write(self):
        with self.lock:
            self.st['updated'] = time.time()
            tmp = STATE + '.tmp'
            with open(tmp, 'w') as f:
                json.dump(self.st, f)
            os.replace(tmp, STATE)

    def on_message(self, topic, payload):
        key = topic[len(self.ip) + 1:] if topic.startswith(self.ip + '/') else topic
        with self.lock:
            self.st['link']['last_rx'] = time.time()
            if key == 'phase':
                if payload != self.st['phase'] and payload != 'PRODUCTION':
                    self.st['machines'] = []
                if payload != self.st['phase'] and payload in ('PRE_GAME', 'SETUP'):
                    self.st['route'], self.st['remaining'], self.st['reached'] = [], [], []   # new game
                self.st['phase'] = payload
            elif key == 'game_state':
                self.st['game_state'] = payload
            elif key == 'teamColor':
                self.st['team'] = payload
            elif key == 'private/navigation_routes':
                try:
                    rt = json.loads(payload)['routes'][0]
                    self.st['route'] = rt.get('route', [])
                    self.st['remaining'] = rt.get('remaining', [])
                    self.st['reached'] = rt.get('reached', [])
                except Exception:
                    return
            elif key == 'private/machine_info':
                if self.st['phase'] != 'PRODUCTION':       # SETUP machine_info is not the ground truth
                    return
                try:
                    team = self.st['team'] or 'CYAN'
                    self.st['machines'] = [{'name': m['name'], 'zone': m['zone'], 'rotation': m.get('rotation', 0)}
                                           for m in json.loads(payload).get('machines', [])
                                           if m.get('teamColor', team) == team and m.get('zone', '').startswith(('C_Z', 'M_Z'))]
                except Exception:
                    return
            else:
                return
        self.write()

    def connect(self):
        c = MiniMQTT(self.broker, self.port, client_id=f'ired-{self.ip}', on_message=self.on_message)
        c.connect()
        c.subscribe([f'{self.ip}/{t}' for t in ('phase', 'game_state', 'teamColor', 'private/navigation_routes',
                                                 'private/machine_info')])
        self.client = c
        with self.lock:
            self.st['link'].update(connected=True, error=None)
        self.write()

    def send_outbox(self):
        os.makedirs(os.path.join(OUTBOX, 'sent'), exist_ok=True)
        for f in sorted(glob.glob(os.path.join(OUTBOX, '*.json'))):
            try:
                reports = json.load(open(f))
                for rep in reports:
                    self.client.publish(f'{self.ip}/machine_report', json.dumps(rep))
                    print(f'report sent: {rep}', flush=True)
                    time.sleep(0.5)
                with self.lock:
                    self.st['link']['reports_sent'] += len(reports)
                shutil.move(f, os.path.join(OUTBOX, 'sent', os.path.basename(f)))
                self.write()
            except Exception as e:
                print(f'outbox {f}: {e}', flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--broker')
    p.add_argument('--port', type=int)
    p.add_argument('--topic-ip')
    p.add_argument('--rate', type=float, default=5.0)
    a = p.parse_args()
    cfg = json.load(open(CONFIG)) if os.path.exists(CONFIG) else {}
    broker = a.broker or cfg.get('broker')
    port = a.port or cfg.get('port', 1883)
    if not broker:
        sys.exit(f'no broker: set it in {CONFIG} or pass --broker')
    tip = a.topic_ip or cfg.get('topic_ip', 'auto')
    if tip == 'auto':
        tip = my_ip_towards(broker)
    print(f'RefBox broker {broker}:{port}, robot topic prefix {tip}/', flush=True)
    os.makedirs(OUTBOX, exist_ok=True)

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener
    from zone_runner import load_frame
    fr, _ = load_frame()
    rclpy.init()
    node = rclpy.create_node('refbox_link')
    buf = Buffer()
    TransformListener(buf, node)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()

    link = Link(broker, port, tip)
    stop = {'flag': False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(flag=True))
    signal.signal(signal.SIGTERM, lambda *_: stop.update(flag=True))
    next_try = 0.0
    while not stop['flag']:
        if link.client is None or not link.client.connected:
            if link.st['link']['connected']:
                print('disconnected from the broker', flush=True)
                with link.lock:
                    link.st['link']['connected'] = False
                link.write()
            if time.time() >= next_try:
                try:
                    link.connect()
                    print('connected', flush=True)
                except Exception as e:
                    with link.lock:
                        link.st['link']['error'] = str(e)
                    link.write()
                    next_try = time.time() + 3.0
            time.sleep(0.2)
            continue
        try:
            t = buf.lookup_transform('map', 'base_footprint', Time()).transform
            q = t.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            fx, fy, fyaw = fr.to_field(t.translation.x, t.translation.y, yaw)
            link.client.publish(f'{tip}/pose', json.dumps({'x': round(fx, 3), 'y': round(fy, 3),
                                                            'yaw': round(math.atan2(math.sin(fyaw), math.cos(fyaw)), 3)}))
            link.st['link']['beacons_sent'] += 1
        except Exception:
            pass
        link.send_outbox()
        if time.time() - link.st['updated'] > 2.0:     # keep the file fresh: missions only trust a live link
            link.write()
        time.sleep(1.0 / a.rate)
    if link.client:
        link.client.close()
    with link.lock:
        link.st['link']['connected'] = False
    link.write()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
