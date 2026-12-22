#!/usr/bin/env python3
"""Arctos go-to panel: type x, y, z (inches, base frame) and press Go.

Every move runs goto_xyz.py (all joints together, arm_safety's checks); the panel
adds no way around them. STOP sends 0xF7 to every joint first, then ends the move.
The live readout polls positions twice a second (position queries only).

    python3 gui/goto_panel.py
"""
import os
import queue
import signal
import subprocess
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk

PKG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ros2_package",
                   "arctos_can_control", "arctos_can_control")
PKG = os.path.abspath(PKG)
sys.path.insert(0, PKG)

import can  # noqa: E402
import arm_safety as s  # noqa: E402
import goto_xyz as g  # noqa: E402
import motion  # noqa: E402

IN = 0.0254


class Panel:
    def __init__(self, root):
        self.root = root
        root.title("Arctos go-to")
        self.proc = None
        self.lines = queue.Queue()
        self.bus = can.interface.Bus(channel="can0", interface="socketcan")
        self.model = s.model()
        self.tip = g.Tip(self.model)

        f = ttk.Frame(root, padding=10)
        f.grid(sticky="nsew")
        root.columnconfigure(0, weight=1)
        root.rowconfigure(0, weight=1)

        # target
        tgt = ttk.LabelFrame(f, text="Target (inches, base frame)", padding=8)
        tgt.grid(row=0, column=0, sticky="ew")
        self.vars = {}
        for i, k in enumerate(("x", "y", "z")):
            ttk.Label(tgt, text=k.upper(), font=("TkDefaultFont", 12, "bold")).grid(row=0, column=2 * i, padx=(0 if i == 0 else 12, 4))
            v = tk.StringVar(value={"x": "-18.75", "y": "0", "z": "-1.25"}[k])
            e = ttk.Entry(tgt, textvariable=v, width=8, font=("TkDefaultFont", 12))
            e.grid(row=0, column=2 * i + 1)
            e.bind("<Return>", lambda _e: self.go())
            self.vars[k] = v
        self.down = tk.BooleanVar(value=True)
        self.touch = tk.BooleanVar(value=False)
        ttk.Checkbutton(tgt, text="Point down", variable=self.down).grid(row=1, column=0, columnspan=3, sticky="w", pady=(6, 0))
        ttk.Checkbutton(tgt, text="Touch paper (pen may reach the surface)", variable=self.touch).grid(row=1, column=3, columnspan=4, sticky="w", pady=(6, 0))
        ttk.Button(tgt, text="Use current position", command=self.fill_current).grid(row=2, column=0, columnspan=3, sticky="w", pady=(6, 0))

        # buttons
        b = ttk.Frame(f, padding=(0, 8))
        b.grid(row=1, column=0, sticky="ew")
        self.go_btn = ttk.Button(b, text="Go", command=self.go, width=10)
        self.go_btn.grid(row=0, column=0, padx=(0, 6))
        self.dry_btn = ttk.Button(b, text="Dry run", command=lambda: self.go(dry=True), width=10)
        self.dry_btn.grid(row=0, column=1, padx=6)
        self.home_btn = ttk.Button(b, text="Home (zeros)", command=self.home, width=12)
        self.home_btn.grid(row=0, column=2, padx=6)
        stop = tk.Button(b, text="STOP", command=self.stop, bg="#c62828", fg="white",
                         activebackground="#8e0000", activeforeground="white",
                         font=("TkDefaultFont", 14, "bold"), width=10, height=1)
        stop.grid(row=0, column=3, padx=(18, 0))
        root.bind("<Escape>", lambda _e: self.stop())

        # live readout
        live = ttk.LabelFrame(f, text="Now", padding=8)
        live.grid(row=2, column=0, sticky="ew")
        self.tip_lbl = ttk.Label(live, text="tip: -", font=("TkFixedFont", 11))
        self.tip_lbl.grid(row=0, column=0, sticky="w")
        self.q_lbl = ttk.Label(live, text="joints: -", font=("TkFixedFont", 10))
        self.q_lbl.grid(row=1, column=0, sticky="w")
        self.trust_lbl = ttk.Label(live, text="", font=("TkDefaultFont", 10))
        self.trust_lbl.grid(row=2, column=0, sticky="w")

        # log
        lg = ttk.LabelFrame(f, text="Log", padding=4)
        lg.grid(row=3, column=0, sticky="nsew")
        f.rowconfigure(3, weight=1)
        f.columnconfigure(0, weight=1)
        self.log = tk.Text(lg, height=14, width=96, font=("TkFixedFont", 9), state="disabled")
        self.log.grid(sticky="nsew")
        lg.rowconfigure(0, weight=1)
        lg.columnconfigure(0, weight=1)

        self.status = ttk.Label(f, text="idle")
        self.status.grid(row=4, column=0, sticky="w", pady=(6, 0))

        root.after(200, self.poll)
        root.after(100, self.drain)
        root.protocol("WM_DELETE_WINDOW", self.close)

    # --- helpers ------------------------------------------------------------
    def write(self, text):
        self.log.configure(state="normal")
        self.log.insert("end", text.rstrip() + "\n")
        self.log.see("end")
        self.log.configure(state="disabled")

    def busy(self, on, what=""):
        for w in (self.go_btn, self.dry_btn, self.home_btn):
            w.state(["disabled"] if on else ["!disabled"])
        self.status.configure(text=what if on else "idle")

    def read_raw(self):
        try:
            return s.read_all(self.bus, motion.query)
        except s.Unsafe:
            return None

    def fill_current(self):
        raw = self.read_raw()
        if raw:
            p = self.tip(s.raw_to_q(raw)) / IN
            for k, v in zip(("x", "y", "z"), p):
                self.vars[k].set(f"{v:.2f}")

    # --- actions --------------------------------------------------------------
    def run(self, cmd, what):
        if self.proc is not None:
            return
        self.write("$ " + " ".join(os.path.basename(c) if c.endswith(".py") else c for c in cmd[1:]))
        self.proc = subprocess.Popen(cmd, cwd=PKG, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     text=True, bufsize=1, start_new_session=True)
        self.busy(True, what)

        def reader(p):
            for line in p.stdout:
                self.lines.put(line)
            p.wait()
            self.lines.put(None)

        threading.Thread(target=reader, args=(self.proc,), daemon=True).start()

    def go(self, dry=False):
        try:
            x, y, z = (float(self.vars[k].get()) for k in ("x", "y", "z"))
        except ValueError:
            self.write("x, y and z must be numbers (inches)")
            return
        cmd = [sys.executable, "-u", os.path.join(PKG, "goto_xyz.py"), str(x), str(y), str(z)]
        if self.down.get():
            cmd.append("--down")
        if self.touch.get():
            cmd.append("--touch")
        cmd.append("--dry-run" if dry else "--yes")
        self.run(cmd, ("planning" if dry else "moving") + f" to ({x}, {y}, {z})")

    def home(self):
        code = ("import can, arm_safety as s, motion\n"
                "bus = can.interface.Bus(channel='can0', interface='socketcan')\n"
                "try:\n"
                "    q0 = s.raw_to_q(s.read_all(bus, motion.query))\n"
                "    q1 = {k: 0.0 for k in q0}; q1['roll'] = q0['roll']\n"
                "    motion.move_together(bus, motion.deltas_for(q0, q1), label='home: ')\n"
                "except (s.Unsafe, motion.MoveError) as e:\n"
                "    raise SystemExit(f'STOPPED: {e}')\n"
                "finally:\n"
                "    bus.shutdown()\n")
        self.run([sys.executable, "-u", "-c", code], "moving home")

    def stop(self):
        for _ in range(2):
            for i in range(1, 7):
                self.bus.send(can.Message(arbitration_id=i, data=[0xF7, (i + 0xF7) & 0xFF], is_extended_id=False))
            time.sleep(0.02)
        if self.proc is not None and self.proc.poll() is None:
            try:
                os.killpg(self.proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
        self.write("*** STOP: 0xF7 sent to every joint")

    def close(self):
        if self.proc is not None and self.proc.poll() is None:
            self.stop()
        self.bus.shutdown()
        self.root.destroy()

    # --- loops ----------------------------------------------------------------
    def drain(self):
        try:
            while True:
                line = self.lines.get_nowait()
                if line is None:
                    rc = self.proc.returncode if self.proc else 0
                    self.write(f"(finished, exit {rc})\n")
                    self.proc = None
                    self.busy(False)
                else:
                    self.write(line)
        except queue.Empty:
            pass
        self.root.after(100, self.drain)

    def poll(self):
        raw = self.read_raw()
        if raw:
            q = s.raw_to_q(raw)
            p = self.tip(q) / IN
            self.tip_lbl.configure(text=f"tip:  x {p[0]:+7.2f}   y {p[1]:+7.2f}   z {p[2]:+7.2f} in")
            self.q_lbl.configure(text="joints: " + "  ".join(f"{k} {v:+.1f}" for k, v in q.items()))
            why = s.trust_problem(raw)
            self.trust_lbl.configure(text="positions trusted" if why is None else "NOT trusted: re-home or accept",
                                     foreground="#2e7d32" if why is None else "#c62828")
        else:
            self.tip_lbl.configure(text="tip: no reply from the drivers")
        self.root.after(500, self.poll)


if __name__ == "__main__":
    root = tk.Tk()
    Panel(root)
    root.mainloop()
