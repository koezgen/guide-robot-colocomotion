"""Bounded queues. Slow subscribers do not hold up serial acquisition."""
import csv
import queue
import socket
import threading
import time
from pathlib import Path

class AsyncCSV:
    def __init__(self, path, columns, capacity=8192):
        Path(path).parent.mkdir(parents=True,exist_ok=True)
        self.file = open(path,'x',newline='',encoding='utf-8')
        self.writer = csv.writer(self.file)
        self.writer.writerow(columns)
        self.q = queue.Queue(capacity)
        self.error = None
        self.done = threading.Event()
        self.thread = threading.Thread(target=self._run,daemon=True)
        self.thread.start()
    def _run(self):
        try:
            last_flush = time.monotonic()
            while not self.done.is_set() or not self.q.empty():
                try: self.writer.writerow(self.q.get(timeout=.1))
                except queue.Empty: pass
                if time.monotonic()-last_flush >= 1:
                    self.file.flush()
                    last_flush = time.monotonic()
            self.file.flush()
        except Exception as exc: self.error = exc
        finally: self.file.close()
    def check(self):
        if self.error: raise RuntimeError('CSV writer failed') from self.error
    def write(self, row):
        self.check()
        try: self.q.put_nowait(row)
        except queue.Full: raise RuntimeError('CSV queue full; recording cannot keep up') from None
    def close(self):
        self.done.set()
        self.thread.join(timeout=5)
        if self.thread.is_alive(): raise RuntimeError('CSV flush timed out')
        self.check()
    def __enter__(self): return self
    def __exit__(self,*args): self.close()

class LineFramer:
    def __init__(self,max_bytes=4096):
        self.pending = b''
        self.max_bytes = max_bytes
    def feed(self,chunk):
        self.pending += chunk
        lines = self.pending.split(b'\n')
        self.pending = lines.pop()
        if len(self.pending) > self.max_bytes or any(len(x)>self.max_bytes for x in lines):
            raise ValueError('Oversized line')
        return lines

class Subscriber:
    def __init__(self, sock, capacity=64):
        self.sock = sock
        sock.settimeout(.2)
        sock.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
        self.q = queue.Queue(capacity)
        self.dead = threading.Event()
        self.thread = threading.Thread(target=self._run,daemon=True)
        self.thread.start()
    def _run(self):
        try:
            while not self.dead.is_set():
                try: line = self.q.get(timeout=.1)
                except queue.Empty: continue
                self.sock.sendall(line)
        except OSError: pass
        finally: self.close()
    def publish(self,line):
        if self.dead.is_set(): return
        try: self.q.put_nowait(line)
        except queue.Full: self.close()
    def close(self):
        self.dead.set()
        try: self.sock.shutdown(socket.SHUT_RDWR)
        except OSError: pass
        self.sock.close()

class Fanout:
    """Loopback only, at most max_clients per port; new clients get future samples."""
    def __init__(self,port,max_clients=4):
        self.sock = socket.socket()
        # Do not enable SO_REUSEADDR on Windows: fail if another broker owns port.
        self.sock.bind(('127.0.0.1',port))
        self.sock.listen(max_clients)
        self.sock.settimeout(.2)
        self.max_clients = max_clients
        self.clients = []
        self.lock = threading.Lock()
        self.done = threading.Event()
        self.thread = threading.Thread(target=self._accept,daemon=True)
        self.thread.start()
    def _accept(self):
        while not self.done.is_set():
            try: sock,_ = self.sock.accept()
            except socket.timeout: continue
            except OSError: break
            with self.lock:
                self.clients = [c for c in self.clients if not c.dead.is_set()]
                if len(self.clients) >= self.max_clients: sock.close()
                else: self.clients.append(Subscriber(sock))
    def publish(self,line):
        with self.lock:
            self.clients = [c for c in self.clients if not c.dead.is_set()]
            clients = tuple(self.clients)
        for client in clients: client.publish(line)
    def close(self):
        self.done.set()
        self.sock.close()
        self.thread.join(timeout=1)
        with self.lock:
            for client in self.clients: client.close()
    def __enter__(self): return self
    def __exit__(self,*args): self.close()

class TCPSource:
    def __init__(self,port=7102,capacity=512):
        self.sock = socket.create_connection(('127.0.0.1',port),timeout=3)
        self.sock.settimeout(.1)
        self.q = queue.Queue(capacity)
        self.error = None
        self.done = threading.Event()
        self.thread = threading.Thread(target=self._run,daemon=True)
        self.thread.start()
    def _run(self):
        framer = LineFramer()
        try:
            while not self.done.is_set():
                try: data = self.sock.recv(8192)
                except socket.timeout: continue
                if not data: raise ConnectionError('Broker disconnected')
                for line in framer.feed(data):
                    try: self.q.put_nowait(line.decode('ascii'))
                    except queue.Full: raise RuntimeError('Controller input overflow; restart required') from None
        except Exception as exc:
            if not self.done.is_set(): self.error = exc
    def drain(self):
        if self.error: raise self.error
        rows = []
        for _ in range(self.q.maxsize):
            try: rows.append(self.q.get_nowait())
            except queue.Empty: break
        return rows
    def close(self):
        self.done.set()
        try: self.sock.shutdown(socket.SHUT_RDWR)
        except OSError: pass
        self.sock.close()
        self.thread.join(timeout=1)
    def __enter__(self): return self
    def __exit__(self,*args): self.close()
