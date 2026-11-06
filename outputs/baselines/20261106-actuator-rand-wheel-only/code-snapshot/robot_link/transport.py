"""A byte-stream adapter shared by TCP and optional UART tests."""
from contextlib import contextmanager
import socket
import sys


@contextmanager
def precise_waits():
    """Scope Windows' 1 ms timer request to this test; always undo on exit."""
    timer = None
    if sys.platform == "win32":
        import ctypes
        candidate = ctypes.WinDLL("winmm")
        if candidate.timeBeginPeriod(1) == 0:
            timer = candidate
    try:
        yield
    finally:
        if timer is not None:
            timer.timeEndPeriod(1)


class Channel:
    def __init__(self, *, sock=None, serial_port=None):
        self.sock, self.serial = sock, serial_port
        if sock:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    @classmethod
    def uart(cls, port, baud):
        import serial
        options={'exclusive':True} if sys.platform!='win32' else {}
        return cls(serial_port=serial.Serial(port, baud, timeout=.002, write_timeout=.1,**options))

    def receive(self, timeout=.002):
        if self.sock:
            self.sock.settimeout(max(timeout, 0.))
            try:
                data = self.sock.recv(4096)
            except (socket.timeout, BlockingIOError):
                return b""
            if not data:
                raise EOFError("Peer closed connection")
            return data
        self.serial.timeout = max(0., timeout)
        return self.serial.read(min(4096, max(1, self.serial.in_waiting)))

    def send(self, data):
        if self.sock:
            self.sock.settimeout(.1)
            self.sock.sendall(data)
        elif self.serial.write(data) != len(data):
            raise OSError("Partial UART write")

    def close(self):
        (self.sock if self.sock is not None else self.serial).close()
