import math
import threading
import time


class Scanner(threading.Thread):
    def __init__(self, port):
        super().__init__(daemon=True)
        self.port = port
        self.done = threading.Event()
        self.frame = (0, [])
        self.error = ""

    def run(self):
        from pyrplidar import PyRPlidar
        lidar = PyRPlidar()
        try:
            lidar.connect(self.port, 460800, timeout=0.5)
            lidar.stop()
            time.sleep(0.1)
            stream = lidar.start_scan()
            points = []
            start = None
            for node in stream():
                if self.done.is_set():
                    break
                if node.start_flag:
                    now = time.monotonic()
                    if start and now-start < 0.35 and len(points) >= 30:
                        self.frame = start, points
                    else:
                        self.frame = 0, []
                    start, points = now, []
                if node.quality and node.distance > 0 and len(points) < 8192:
                    points.append((math.radians(node.angle), node.distance))
        except Exception as exc:
            self.error = str(exc)
        finally:
            self.frame = 0, []
            try:
                lidar.stop()
            finally:
                lidar.disconnect()


class Controller:
    def __init__(self, port):
        import serial
        self.serial = serial.Serial(port, 115200, timeout=0, write_timeout=0.08)
        self.buffer = b''
        self.last = 0
        self.state = None
        self.seq = 0
        self.send("STOP")

    def poll(self):
        self.buffer += self.serial.read(self.serial.in_waiting)
        lines = self.buffer.split(b'\n')
        self.buffer = lines.pop()
        if len(self.buffer) > 100 or len(lines) > 4:
            raise ValueError("Telemetry backlog")
        for line in lines:
            fields = line.split()
            if len(fields) != 7 or fields[0] != b'T':
                continue
            state = tuple(map(int, fields[1:]))
            if self.state and state[0] < self.state[0]:
                raise ValueError("Controller restarted; restore reference")
            self.state = state
            self.last = time.monotonic()

    def send(self, line):
        self.serial.write((line + '\n').encode('ascii'))

    def move(self, x, y):
        self.seq += 1
        self.send(f"V {self.seq} {x} {y}")
