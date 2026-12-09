"""Launch the tabletop XY controller. Without arguments, all motion is simulated."""
import argparse
from collections import deque
import json
import math
import time
import tkinter as tk
from pathlib import Path
from types import SimpleNamespace

from console_view import Console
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
        self.ready = False
        self.await_arm = 0
        self.have_position = not self.controller
        self.trace = deque(maxlen=1500)
        self.motion = "待命"
        self.command_speed = 0.0
        self.view = Console(self)
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.bind("<Escape>", lambda _: self.stop())
        self.tick()

    def set_target(self, point):
        self.goal = point
        self.view.event(f"设置目标   X {point[0]:.2f}   Y {point[1]:.2f} mm")
        if not self.running and self.ready:
            self.set_state("待启动")

    def clear_trace(self):
        self.trace.clear()
        self.view.event("已清除显示轨迹")

    def set_state(self, state):
        if self.motion != state:
            self.motion = state
            self.view.event(state)

    def start(self):
        if self.ready and self.goal and not self.running:
            if self.controller:
                self.controller.send("ARM")
                self.await_arm = time.monotonic() + 0.18
            self.running = True
            self.set_state("等待使能" if self.controller else "运行中")

    def stop(self, reason="已停车"):
        self.running = False
        self.await_arm = 0
        self.command_speed = 0
        if self.controller:
            self.controller.send("STOP")
        self.set_state(reason)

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
            return "障碍物与位移来自桌面仿真"
        board, c = self.controller, self.c
        board.poll()
        stamp, scan = self.scanner.frame
        now = time.monotonic()
        self.ready = False
        if not board.state or now-board.last > 0.2:
            return "等待控制板遥测"
        self.have_position = True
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
            return f"限位触发 · {mask:04b}"
        if now-stamp > 0.35 or not scan:
            return self.scanner.error or "等待有效雷达扫描"
        if self.running and not active and now >= self.await_arm:
            self.stop("控制板已解除使能")
            return "等待重新启动"
        self.ready = True
        return f"扫描距今 {(now-stamp)*1000:.0f} ms · 遥测距今 {(now-board.last)*1000:.0f} ms"

    def refresh(self, detail):
        view = self.view
        view.state.config(text=self.motion)
        view.hint.config(text=detail)
        view.start.config(state="normal" if self.ready and self.goal and not self.running else "disabled")
        fresh = not self.controller or (self.have_position and time.monotonic()-self.controller.last <= 0.2)
        if fresh and (not self.trace or math.dist(self.pos, self.trace[-1]) >= 0.25):
            self.trace.append(self.pos)
        mask = "—"
        if self.controller and fresh:
            mask = f"{self.controller.state[3]:04b}"
        have_scan = not self.controller or (self.frame_id and time.monotonic()-self.frame_id <= 0.35)
        values = {
            "X 位置": f"{self.pos[0]:.1f} mm" if fresh else "—",
            "Y 位置": f"{self.pos[1]:.1f} mm" if fresh else "—",
            "距目标": f"{math.dist(self.pos, self.goal):.1f} mm" if fresh and self.goal else "—",
            "指令速度": f"{self.command_speed:.1f} mm/s",
            "回波点数": str(len(self.points)) if have_scan else "—",
            "限位输入": mask,
        }
        for key, value in values.items():
            view.values[key].config(text=value)
        view.plot()

    def tick(self):
        try:
            message = self.observe()
            if self.running and not self.ready:
                self.stop("保护停车")
            if self.running and self.goal:
                vx, vy = velocity(self.pos, self.goal, self.points, self.bounds, self.radius, self.speed)
                if math.dist(self.pos, self.goal) < 1:
                    self.stop("已到达")
                elif self.controller:
                    if self.controller.state[4]:
                        self.await_arm = 0
                        sx = round(vx*self.c.x_steps_mm)
                        sy = round(vy*self.c.y_steps_mm)
                        self.controller.move(sx, sy)
                        self.command_speed = math.hypot(sx/self.c.x_steps_mm, sy/self.c.y_steps_mm)
                else:
                    self.command_speed = math.hypot(vx, vy)
                    self.pos = self.pos[0]+vx*0.05, self.pos[1]+vy*0.05
                if self.running and not self.await_arm:
                    self.set_state("运行中" if self.command_speed else "路径受阻")
            self.refresh(message)
        except Exception as exc:
            self.running = self.ready = False
            self.command_speed = 0
            self.set_state("控制故障")
            if self.controller:
                try:
                    self.controller.send("STOP")
                except OSError:
                    pass
            self.refresh(f"{exc} · 请重启并核对基准")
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
    Window(root, args)
    root.mainloop()
