"""Kunwei TCP acquisition. Values retain device units and sensor axes.

No conversion, zeroing or gravity compensation is inferred. Only start() opens
a connection. Missing samples are None; disconnects never refresh timestamps.
"""
import socket
import struct
import threading
import time

import numpy as np


class KunweiForceSensor:
    START = b'\x48\xaa\x0d\x0a'
    STOP = b'\x43\xaa\x0d\x0a'
    QUERY = b'\x49\xaa\x0d\x0a'
    QUERY_PERIOD_S = 0.008

    def __init__(self, ip='192.168.50.25', port=5152, *, connect_timeout_s=3.,
                 read_timeout_s=.1, mode='stream'):
        if not all(np.isfinite(t) and t > 0 for t in (connect_timeout_s, read_timeout_s)):
            raise ValueError('Socket timeouts must be positive and finite')
        if mode not in ('stream', 'query'):
            raise ValueError('Kunwei mode must be stream or query')
        self.ip, self.port = ip, port
        self.connect_timeout_s = connect_timeout_s
        self.read_timeout_s = read_timeout_s
        self.mode = mode
        self._lock = threading.Lock()
        self._lifecycle_lock = threading.Lock()
        self._send_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._sock = None
        self._thread = None
        self._sample = None
        self._last_error = None

    @property
    def last_error(self):
        with self._lock:
            return self._last_error

    @property
    def running(self):
        return self._thread is not None and self._thread.is_alive() and not self._stop_event.is_set()

    def start(self):
        """Start once; stop() is required before restarting a disconnected run."""
        with self._lifecycle_lock:
            if self._sock is not None:
                raise RuntimeError('Sensor already started; call stop() before restarting')
            with self._lock:
                self._sample = None
                self._last_error = None
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            try:
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sock.settimeout(self.connect_timeout_s)
                sock.connect((self.ip, self.port))
                sock.settimeout(self.read_timeout_s)
                self._stop_event.clear()
                if self.mode == 'query':
                    self._prepare_query(sock)
                    loop = self._query_loop
                else:
                    sock.sendall(self.START)
                    loop = self._recv_loop
                self._sock = sock
                self._thread = threading.Thread(target=loop, args=(sock,),
                                                name='kunwei-force', daemon=True)
                self._thread.start()
            except Exception as exc:
                sock.close()
                self._sock = None
                with self._lock:
                    self._last_error = str(exc)
                raise

    def _recv_loop(self, sock):
        buffer = b''
        try:
            while not self._stop_event.is_set():
                try:
                    chunk = sock.recv(4096)
                except socket.timeout:
                    continue
                if not chunk:
                    raise ConnectionError('Kunwei sensor stream disconnected')
                buffer += chunk
                while buffer:
                    index = buffer.find(b'\x48\xaa')
                    if index < 0:
                        # Retain a possible split header across recv boundaries.
                        buffer = buffer[-1:] if buffer.endswith(b'\x48') else b''
                        break
                    buffer = buffer[index:]
                    if len(buffer) < 28:
                        break
                    if buffer[26:28] != b'\x0d\x0a':
                        buffer = buffer[2:]
                        continue
                    wrench = np.array(struct.unpack('<ffffff', buffer[2:26]))
                    with self._lock:
                        # Publish NaN/Inf as received so the safety guard stops;
                        # silently retaining a previous finite frame is unsafe.
                        self._sample = {'wrench': wrench,
                                        'timestamp_monotonic_s': time.monotonic()}
                    buffer = buffer[28:]
        except Exception as exc:
            if not self._stop_event.is_set():
                with self._lock:
                    self._last_error = str(exc)
        finally:
            self._stop_event.set()

    def _prepare_query(self, sock):
        """Stop a continuous stream, then warm up the single-frame query."""
        with self._send_lock:
            sock.sendall(self.STOP)
        self._drain(sock)
        for attempt in range(2):
            with self._send_lock:
                sock.sendall(self.QUERY)
            try:
                frame = self._read_exact(sock, 28)
            except socket.timeout:
                # The first query after power-up only starts the 1000 Hz refresh.
                if attempt == 0:
                    continue
                raise TimeoutError('Kunwei query warmup did not return a frame') from None
            self._publish(self._validated_query_frame(frame))

    def _drain(self, sock):
        deadline = time.monotonic()+self.connect_timeout_s
        while time.monotonic() < deadline:
            try:
                chunk = sock.recv(4096)
            except socket.timeout:
                return
            if not chunk:
                raise ConnectionError('Kunwei sensor stream disconnected')
        raise TimeoutError('Kunwei query drain did not go quiet')

    def _read_exact(self, sock, size):
        buffer = b''
        while len(buffer) < size:
            chunk = sock.recv(size-len(buffer))
            if not chunk:
                raise ConnectionError('Kunwei sensor stream disconnected')
            buffer += chunk
        return buffer

    def _validated_query_frame(self, frame):
        if len(frame) != 28 or frame[:2] != self.QUERY[:2] or frame[26:28] != b'\x0d\x0a':
            raise ValueError('Invalid Kunwei query frame')
        return frame

    def _publish(self, frame):
        wrench = np.array(struct.unpack('<ffffff', frame[2:26]))
        with self._lock:
            self._sample = {'wrench': wrench, 'timestamp_monotonic_s': time.monotonic()}

    def _query_loop(self, sock):
        """Send a query every 8 ms without waiting, while the reader validates replies."""
        reader = threading.Thread(target=self._query_read_loop, args=(sock,),
                                  name='kunwei-query-read', daemon=True)
        reader.start()
        try:
            next_send = time.monotonic()
            while not self._stop_event.is_set():
                delay = next_send-time.monotonic()
                if delay > 0 and self._stop_event.wait(delay):
                    break
                with self._send_lock:
                    if self._stop_event.is_set():
                        break
                    sock.sendall(self.QUERY)
                now = time.monotonic()
                next_send += self.QUERY_PERIOD_S
                if next_send < now:
                    next_send = now+self.QUERY_PERIOD_S
        except Exception as exc:
            self._note_query_error(exc)
        finally:
            self._stop_event.set()
            reader.join(timeout=self.read_timeout_s+1.)

    def _query_read_loop(self, sock):
        try:
            while not self._stop_event.is_set():
                try:
                    frame = self._read_exact(sock, 28)
                except socket.timeout:
                    continue
                self._publish(self._validated_query_frame(frame))
        except Exception as exc:
            self._note_query_error(exc)
        finally:
            self._stop_event.set()

    def _note_query_error(self, exc):
        if self._stop_event.is_set():
            return
        with self._lock:
            if self._last_error is None:
                self._last_error = str(exc)
        self._stop_event.set()

    def get_latest_sample(self):
        """Return None or a copied {wrench, timestamp_monotonic_s} record."""
        with self._lock:
            if self._sample is None:
                return None
            return {'wrench': self._sample['wrench'].copy(),
                    'timestamp_monotonic_s': self._sample['timestamp_monotonic_s']}

    def get_latest_force(self):
        """Return all six raw device channels, or None before the first frame."""
        sample = self.get_latest_sample()
        return None if sample is None else sample['wrench']

    def stop(self):
        """Idempotent bounded shutdown; no sample survives stop/restart."""
        with self._lifecycle_lock:
            self._stop_event.set()
            sock = self._sock
            if sock is not None:
                try:
                    with self._send_lock:
                        sock.sendall(self.STOP)
                except OSError:
                    pass
                try:
                    sock.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                sock.close()
            if self._thread is not None:
                self._thread.join(timeout=self.read_timeout_s + 1.)
                if self._thread.is_alive():
                    raise RuntimeError('Kunwei receiver did not stop')
            self._sock = self._thread = None
            with self._lock:
                self._sample = None
