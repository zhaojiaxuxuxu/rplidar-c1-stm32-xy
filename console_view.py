"""Tk presentation for the XY experiment, in table coordinates (millimetres)."""
import math
import time
import tkinter as tk
from tkinter import ttk


INK = "#172e45"
MUTED = "#53687a"
TEAL = "#087b75"
AMBER = "#af580e"
LINE = "#cfdae0"
PAPER = "#ffffff"
FONT = "Microsoft YaHei UI"
MONO = "Consolas"


def label(parent, text="", size=10, color=INK, font=FONT, bold=False, **kw):
    return tk.Label(parent, text=text, bg=parent["bg"], fg=color,
                    font=(font, size, "bold" if bold else "normal"), **kw)


class Console:
    def __init__(self, app):
        self.app = app
        root = app.root
        root.title("XY 动态避障实验台")
        root.configure(bg="#edf1f3")
        root.geometry("1080x700")
        header = tk.Frame(root, bg=INK, padx=22, pady=12)
        header.pack(fill="x")
        label(header, "XY 动态避障实验台", 19, PAPER, bold=True).pack(side="left")
        label(header, "RPLIDAR C1   /   STM32F407", 11, "#bbccd9", MONO).pack(side="left", padx=18)
        label(header, "硬件模式" if app.controller else "桌面仿真", 10, "#9ce2d9").pack(side="right")

        body = tk.Frame(root, bg=root["bg"], padx=14, pady=12)
        body.pack(fill="both", expand=True)
        body.columnconfigure(0, weight=1)
        body.rowconfigure(0, weight=1)
        chart = tk.Frame(body, bg=PAPER, padx=12, pady=10)
        chart.grid(row=0, column=0, sticky="nsew", padx=(0, 10))
        title = tk.Frame(chart, bg=PAPER)
        title.pack(fill="x")
        label(title, "工作台平面图", 14, bold=True).pack(side="left")
        self.grid_visible = tk.BooleanVar(value=True)
        ttk.Checkbutton(title, text="网格", variable=self.grid_visible).pack(side="right")
        self.canvas = tk.Canvas(chart, bg=PAPER, highlightthickness=0, width=400, height=250)
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Button-1>", self.pick)
        if not app.controller:
            self.canvas.bind("<B3-Motion>", self.drag)
        legend = tk.Frame(chart, bg=PAPER)
        legend.pack(fill="x")
        for text, color in (("●  滑台", TEAL), ("◇  目标", INK), ("•  回波", AMBER), ("━  位置轨迹", TEAL)):
            label(legend, text, 9, color).pack(side="left", padx=(0, 12))
        ttk.Button(legend, text="清除轨迹", command=app.clear_trace).pack(side="right")

        panel = tk.Frame(body, bg=PAPER, padx=14, pady=10)
        panel.grid(row=0, column=1, sticky="ns")
        label(panel, "运动控制", 14, bold=True).pack(anchor="w")
        self.state = label(panel, "", 12, TEAL, bold=True)
        self.state.pack(anchor="w", pady=(4, 6))
        self.hint = label(panel, "", 9, MUTED, wraplength=230, justify="left")
        self.hint.pack(anchor="w")
        ttk.Separator(panel).pack(fill="x", pady=9)
        label(panel, "目标坐标  /  mm", 10, bold=True).pack(anchor="w")
        fields = tk.Frame(panel, bg=PAPER)
        fields.pack(fill="x", pady=5)
        self.entries = []
        for axis in "XY":
            label(fields, axis, 10, MUTED, MONO).pack(side="left")
            entry = ttk.Entry(fields, width=8, font=(MONO, 11))
            entry.pack(side="left", padx=(4, 9))
            entry.bind("<Return>", lambda event: self.apply_target())
            self.entries.append(entry)
        ttk.Button(panel, text="设置目标", command=self.apply_target).pack(fill="x")
        controls = tk.Frame(panel, bg=PAPER)
        controls.pack(fill="x", pady=(7, 0))
        self.start = tk.Button(controls, text="开始运动", bg=TEAL, fg=PAPER, relief="flat",
                               disabledforeground="#cbe4e0", font=(FONT, 10, "bold"), command=app.start)
        self.start.pack(side="left", fill="x", expand=True, padx=(0, 5))
        ttk.Button(controls, text="停车  Esc", command=app.stop).pack(side="left", fill="x", expand=True)
        ttk.Separator(panel).pack(fill="x", pady=9)
        label(panel, "观测反馈", 11, bold=True).pack(anchor="w")
        self.values = {}
        for key in ("X 位置", "Y 位置", "距目标", "指令速度", "回波点数", "限位输入"):
            row = tk.Frame(panel, bg=PAPER)
            row.pack(fill="x", pady=1)
            label(row, key, 9, MUTED).pack(side="left")
            self.values[key] = label(row, "—", 10, INK, MONO)
            self.values[key].pack(side="right")

        journal = tk.Frame(body, bg=PAPER, padx=12, pady=8)
        journal.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(10, 0))
        label(journal, "实验记录", 11, bold=True).pack(anchor="w")
        self.events = tk.Listbox(journal, height=3, relief="flat", highlightthickness=0,
                                 font=(FONT, 9), bg=PAPER, fg=MUTED, activestyle="none")
        self.events.pack(fill="x")
        self.event("左键点选目标，或输入坐标。" + ("" if app.controller else "右键拖动模拟障碍物。"))
        self.geometry = None
        root.update_idletasks()
        root.minsize(max(840, root.winfo_reqwidth()), root.winfo_reqheight())

    def event(self, message):
        self.events.insert("end", time.strftime("%H:%M:%S") + "     " + message)
        if self.events.size() > 150:
            self.events.delete(0)
        self.events.see("end")

    def world(self, event):
        if self.geometry:
            left, bottom, scale = self.geometry
            x, y = (event.x-left)/scale, (bottom-event.y)/scale
            if 0 <= x <= self.app.bounds[0] and 0 <= y <= self.app.bounds[1]:
                return x, y

    def pick(self, event):
        p = self.world(event)
        if p:
            self.app.set_target(p)
            for entry, v in zip(self.entries, p):
                entry.delete(0, "end")
                entry.insert(0, f"{v:.2f}")

    def drag(self, event):
        p = self.world(event)
        if p:
            self.app.box = p

    def apply_target(self):
        try:
            point = tuple(float(entry.get()) for entry in self.entries)
            if not all(0 <= v <= limit for v, limit in zip(point, self.app.bounds)):
                raise ValueError
        except ValueError:
            self.event("目标无效，请输入工作台范围内的 X、Y 数值。")
            return
        self.app.set_target(point)

    def plot(self):
        c, app = self.canvas, self.app
        w, h = c.winfo_width(), c.winfo_height()
        if w < 100 or h < 80:
            return
        bw, bh = app.bounds
        scale = min((w-82)/bw, (h-68)/bh)
        left = 51 + (w-82-bw*scale)/2
        bottom = (h-68+bh*scale)/2 + 26
        geometry = left, bottom, scale
        def xy(p):
            return left+p[0]*scale, bottom-p[1]*scale
        key = geometry, self.grid_visible.get(), w, h
        if key != getattr(self, "grid_key", None):
            self.grid_key, self.geometry = key, geometry
            c.delete("grid")
            right, top = xy((bw,bh))
            c.create_rectangle(left, top, right, bottom, fill="#f7fafb", outline=LINE, tags="grid")
            raw = 76 / scale
            power = 10**math.floor(math.log10(raw))
            step = next(i*power for i in (1,2,5,10) if i*power >= raw)
            for axis, limit in enumerate((bw,bh)):
                for i in range(math.floor(limit/step)+1):
                    v = i*step
                    x, y = xy((v,v))
                    if axis == 0:
                        segment, label_pos = (x,top,x,bottom), (x,bottom+12)
                    else:
                        segment, label_pos = (left,y,right,y), (left-22,y)
                    if self.grid_visible.get():
                        c.create_line(*segment, fill=LINE, dash=(2,4), tags="grid")
                    c.create_text(*label_pos, text=f"{v:g}", fill=MUTED, font=(MONO,9), tags="grid")
            c.create_text(left, top-13, text="Y / mm", anchor="w", fill=MUTED, font=(MONO,9), tags="grid")
            c.create_text(right, bottom+29, text="X / mm", anchor="e", fill=MUTED, font=(MONO,9), tags="grid")
        c.delete("data")
        if len(app.trace)>1:
            c.create_line(*[coord for p in app.trace for coord in xy(p)], fill=TEAL, width=2, tags="data")
        for p in app.points:
            if 0 <= p[0] <= bw and 0 <= p[1] <= bh:
                x,y = xy(p)
                c.create_oval(x-2,y-2,x+2,y+2,fill=AMBER,outline="",tags="data")
        if app.goal:
            x,y = xy(app.goal)
            c.create_polygon(x,y-7,x+7,y,x,y+7,x-7,y,outline=INK,fill=PAPER,width=2,tags="data")
        if app.have_position:
            x,y = xy(app.pos)
            r = app.radius * scale
            c.create_oval(x-r,y-r,x+r,y+r,outline=TEAL,dash=(3,4),tags="data")
            c.create_oval(x-5,y-5,x+5,y+5,fill=TEAL,outline=PAPER,width=2,tags="data")
