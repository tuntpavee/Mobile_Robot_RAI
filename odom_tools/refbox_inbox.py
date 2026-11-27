#!/usr/bin/env python3
"""No motion. Read RefBox MQTT lines "<topic> <payload>" (mosquitto_sub -v) from stdin and keep
~/odom_tools/refbox_state.json up to date: phase, game_state, team colour, route, remaining, reached, time.
Used by refbox_relay.sh on the Mac: mosquitto_sub -v -t <ip>/... | ssh robot 'python3 -u refbox_inbox.py'."""
import json
import os
import sys
import time

OUT = os.path.expanduser('~/odom_tools/refbox_state.json')


def main():
    st = {'phase': None, 'game_state': None, 'team': None, 'route': [], 'remaining': [], 'reached': [],
          'updated': None}
    for line in sys.stdin:
        line = line.strip()
        if ' ' not in line:
            continue
        topic, payload = line.split(' ', 1)
        key = topic.split('/', 1)[1] if '/' in topic else topic
        changed = True
        if key == 'phase':
            st['phase'] = payload
        elif key == 'game_state':
            st['game_state'] = payload
        elif key == 'teamColor':
            st['team'] = payload
        elif key == 'private/navigation_routes':
            try:
                d = json.loads(payload)
                rt = d['routes'][0]
                st['route'] = rt.get('route', [])
                st['remaining'] = rt.get('remaining', [])
                st['reached'] = rt.get('reached', [])
            except Exception:
                changed = False
        else:
            changed = False
        if changed:
            st['updated'] = time.time()
            tmp = OUT + '.tmp'
            with open(tmp, 'w') as f:
                json.dump(st, f)
            os.replace(tmp, OUT)


if __name__ == '__main__':
    main()
