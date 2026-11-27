#!/usr/bin/env python3
"""Minimal MQTT 3.1.1 client (QoS 0 only, no TLS), standard library only, so nothing has to be installed on
the robot. Enough for the RefBox bridge: publish beacons/reports, subscribe to game state and routes.

    c = MiniMQTT('192.168.0.10', 1883, 'ired', on_message=lambda topic, payload: ...)
    c.connect(); c.subscribe(['a/b', 'c/#']); c.publish('x/pose', '{"x": 1}'); c.close()
"""
import socket
import struct
import threading
import time


def _enc_len(n):
    out = bytearray()
    while True:
        b, n = n % 128, n // 128
        out.append(b | (0x80 if n else 0))
        if not n:
            return bytes(out)


def _str(s):
    b = s.encode() if isinstance(s, str) else s
    return struct.pack('!H', len(b)) + b


class MiniMQTT:
    def __init__(self, host, port=1883, client_id='ired', keepalive=20, on_message=None):
        self.host, self.port, self.client_id, self.keepalive = host, port, client_id, keepalive
        self.on_message = on_message
        self.sock = None
        self.lock = threading.Lock()
        self.connected = False
        self.last_rx = 0.0
        self._pid = 0
        self._stop = False

    # ---- low level
    def _send(self, ptype_flags, body):
        with self.lock:
            self.sock.sendall(bytes([ptype_flags]) + _enc_len(len(body)) + body)

    def _recv_exact(self, n):
        buf = b''
        while len(buf) < n:
            chunk = self.sock.recv(n - len(buf))
            if not chunk:
                raise ConnectionError('socket closed')
            buf += chunk
        return buf

    def _read_packet(self):
        h = self._recv_exact(1)[0]
        mult, length = 1, 0
        while True:
            b = self._recv_exact(1)[0]
            length += (b & 0x7F) * mult
            if not b & 0x80:
                break
            mult *= 128
        return h, self._recv_exact(length) if length else b''

    # ---- API
    def connect(self, timeout=5.0):
        self.sock = socket.create_connection((self.host, self.port), timeout=timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        body = _str('MQTT') + bytes([4, 0x02]) + struct.pack('!H', self.keepalive) + _str(self.client_id)
        self._send(0x10, body)
        h, b = self._read_packet()
        if h >> 4 != 2 or len(b) < 2 or b[1] != 0:
            raise ConnectionError(f'CONNACK refused ({b[1] if len(b) > 1 else "?"})')
        self.sock.settimeout(None)
        self.connected = True
        self.last_rx = time.time()
        threading.Thread(target=self._rx_loop, daemon=True).start()
        threading.Thread(target=self._ping_loop, daemon=True).start()

    def subscribe(self, topics):
        self._pid = (self._pid % 65535) + 1
        body = struct.pack('!H', self._pid) + b''.join(_str(t) + b'\x00' for t in topics)
        self._send(0x82, body)

    def publish(self, topic, payload):
        if isinstance(payload, str):
            payload = payload.encode()
        self._send(0x30, _str(topic) + payload)

    def close(self):
        self._stop = True
        try:
            self._send(0xE0, b'')
        except Exception:
            pass
        try:
            self.sock.close()
        except Exception:
            pass
        self.connected = False

    # ---- threads
    def _rx_loop(self):
        try:
            while not self._stop:
                h, b = self._read_packet()
                self.last_rx = time.time()
                if h >> 4 == 3:                                # PUBLISH
                    qos = (h >> 1) & 3
                    tl = struct.unpack('!H', b[:2])[0]
                    topic = b[2:2 + tl].decode(errors='replace')
                    payload = b[2 + tl + (2 if qos else 0):]
                    if self.on_message:
                        try:
                            self.on_message(topic, payload.decode(errors='replace'))
                        except Exception:
                            pass
        except Exception:
            pass
        self.connected = False

    def _ping_loop(self):
        while not self._stop and self.connected:
            time.sleep(self.keepalive / 2)
            try:
                self._send(0xC0, b'')
            except Exception:
                self.connected = False
                return
            if time.time() - self.last_rx > self.keepalive * 1.5:
                self.connected = False
                try:
                    self.sock.close()
                except Exception:
                    pass
                return
