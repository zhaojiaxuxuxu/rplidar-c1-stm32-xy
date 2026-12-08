"""Launch the tabletop XY controller. Without arguments, all motion is simulated."""
import argparse
import json
import math
import time
import tkinter as tk
from pathlib import Path
from types import SimpleNamespace

from devices import Controller, Scanner
from planner import velocity


def calibration(path):
    template = json.loads(Path(__file__).with_name("bench.example.json").read_text())
    values = json.loads(Path(path).read_text())
    for key in template:
        if type(values.get(key)) not in (int, float) or not math.isfinite(values[key]):
            raise ValueError(f"Measure and set {key}")
    c = SimpleNamespace(**values)
    if min(c.width_mm, c.height_mm, c.x_steps_mm, c.y_steps_mm, c.speed_mm_s, c.clearance_mm) <= 0:
        raise ValueError("Dimensions, scale, speed and clearance must be positive")
    if c.angle_sign not in (-1, 1) or c.speed_mm_s * max(c.x_steps_mm, c.y_steps_mm) > 1000:
        raise ValueError("Check scan handedness and firmware pulse-rate cap")
    if not (0 <= c.origin_x_mm <= c.width_mm and 0 <= c.origin_y_mm <= c.height_mm):
        raise ValueError("Reference outside travel")
    return c


class Window:
    def __init__(self, root, args):
        self.root = root
        self.controller = self.scanner = None
        self.goal = None
        self.running = False
        self.pos = (50, 150)
        self.bounds = (600, 300)
        self.radius, self.speed = 22, 60
        self.box = (300, 150)
        self.frame_id = 0
        self.points = []
        if args.config:
            self.c = c = calibration(args.config)
            self.bounds = c.width_mm, c.height_mm
            self.radius, self.speed = c.clearance_mm, c.speed_mm_s
            self.controller = Controller(args.mcu)
            self.scanner = Scanner(args.lidar)
            self.scanner.start()
        self.scale = min(800/self.bounds[0], 500/self.bounds[1])
        self.height = self.bounds[1] * self.scale
        self.canvas = tk.Canvas(root, width=self.bounds[0]*self.scale, height=self.height, bg="#162833")
        self.canvas.pack()
        self.canvas.bind("<Button-1>", self.target)
        self.canvas.bind("<B3-Motion>", self.obstacle)
        self.status = tk.StringVar()
        tk.Label(root, textvariable=self.status).pack()
        tk.Button(root, text="Start toward selected target", command=self.start).pack(side="left")
        tk.Button(root, text="Stop", command=self.stop).pack(side="right")
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.bind("<Escape>", lambda _: self.stop())
        self.ready = False
        self.await_arm = 0
        self.tick()

    def coords(self, event):
        return event.x/self.scale, (self.height-event.y)/self.scale

    def target(self, event):
        x, y = self.coords(event)
        if 0 <= x <= self.bounds[0] and 0 <= y <= self.bounds[1]:
            self.goal = x, y

    def obstacle(self, event):
        self.box = self.coords(event)

    def start(self):
        if self.ready and self.goal and not self.running:
            if self.controller:
                self.controller.send("ARM")
                self.await_arm = time.monotonic() + 0.18
            self.running = True

    def stop(self):
        self.running = False
        self.await_arm = 0
        if self.controller:
            self.controller.send("STOP")

    def close(self):
        try:
            self.stop()
        finally:
            if self.scanner:
                self.scanner.done.set()
                self.scanner.join(0.8)
                self.controller.serial.close()
            self.root.destroy()

    def observe(self):
        if not self.controller:
            bx, by = self.box
            self.points = [(bx+24*math.cos(i/10), by+24*math.sin(i/10)) for i in range(63)]
            self.ready = True
            return "Simulation | Right-drag obstacle"
        board, c = self.controller, self.c
        board.poll()
        stamp, scan = self.scanner.frame
        now = time.monotonic()
        self.ready = False
        if not board.state or now-board.last > 0.2:
            return "Waiting for telemetry"
        _, x, y, mask, active, _ = board.state
        self.pos = c.origin_x_mm + x/c.x_steps_mm, c.origin_y_mm + y/c.y_steps_mm
        if stamp != self.frame_id:
            self.frame_id = stamp
            self.points = []
            for angle, distance in scan:
                yaw = math.radians(c.lidar_yaw_deg) + c.angle_sign*angle
                self.points.append((self.pos[0]+c.lidar_x_mm+distance*math.cos(yaw),
                                    self.pos[1]+c.lidar_y_mm+distance*math.sin(yaw)))
        if mask:
            return f"Limit inputs active: {mask:04b}"
        if now-stamp > 0.35 or not scan:
            return self.scanner.error or "Waiting for complete scan"
        if self.running and not active and now >= self.await_arm:
            self.stop()
            return "Controller disarmed"
        self.ready = True
        return "Live"

    def dot(self, point, radius, color):
        x = point[0]*self.scale
        y = self.height-point[1]*self.scale
        self.canvas.create_oval(x-radius, y-radius, x+radius, y+radius, fill=color, outline="")

    def tick(self):
        try:
            message = self.observe()
            if self.running and not self.ready:
                self.stop()
            if self.running and self.goal:
                vx, vy = velocity(self.pos, self.goal, self.points, self.bounds, self.radius, self.speed)
                if math.dist(self.pos, self.goal) < 1:
                    self.stop()
                    message += " | Arrived"
                elif self.controller:
                    if self.controller.state[4]:
                        self.await_arm = 0
                        self.controller.move(round(vx*self.c.x_steps_mm), round(vy*self.c.y_steps_mm))
                else:
                    self.pos = self.pos[0]+vx*0.05, self.pos[1]+vy*0.05
                if vx == vy == 0 and self.running:
                    message += " | Path blocked"
            self.canvas.delete("all")
            for p in self.points:
                self.dot(p, 2, "#f5ae62")
            self.dot(self.pos, 6, "#65dec5")
            if self.goal:
                self.dot(self.goal, 5, "#fafafa")
            self.status.set(f"{message} | XY {self.pos[0]:.1f}, {self.pos[1]:.1f} mm")
        except Exception as exc:
            self.running = self.ready = False
            self.status.set(f"Controller fault: {exc}. Restart and verify reference.")
            if self.controller:
                try:
                    self.controller.send("STOP")
                except OSError:
                    pass
            return
        self.root.after(50, self.tick)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("config", "lidar", "mcu"):
        parser.add_argument("--"+name)
    args = parser.parse_args()
    if any(vars(args).values()) and not all(vars(args).values()):
        parser.error("Supply --config, --lidar and --mcu together")
    root = tk.Tk()
    root.title("XY obstacle avoidance | " + ("Hardware" if args.config else "Simulation"))
    Window(root, args)
    root.mainloop()
