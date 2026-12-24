#!/usr/bin/env python3
"""Arctos go-to panel: type x, y (inches from the base) and z (inches above
the table) and press Go. pick_place.py itself takes z from the base; this converts.

Every arm move runs pick_place.py (planned whole, all joints together, arm_safety's
checks); the panel adds no way around them. One copy is kept loaded and waiting, so a
button starts at once. Picks start and end at the Ready pose, not at the zeros.
 STOP sends 0xF7 to every joint first, then ends the move.
The live readout polls positions twice a second (position queries only), and pauses
while a move runs.

    python3 gui/goto_panel.py
"""
import json
import math
import os
import queue
import signal
import subprocess
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox

PKG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ros2_package",
                   "arctos_can_control", "arctos_can_control")
PKG = os.path.abspath(PKG)
sys.path.insert(0, PKG)

import can  # noqa: E402
import arctos_can_control_panel as look  # noqa: E402  (shared colors, photo, leaf buttons)
import arm_safety as s  # noqa: E402
import goto_xyz as g  # noqa: E402
import motion  # noqa: E402

IN = 0.0254
LOG_FILE = os.path.expanduser("~/.arctos_goto.log")     # everything the log shows, with times
ROW_COLUMNS = 8                 # slots in one tray row, along +y
ROW_PITCH_IN = 30.7 / 25.4      # from slot to slot (Medic Alert Tray.3mf)
# Corrections by eye (owner, 2026-12-24). Column: (inches farther in +y, degrees clockwise).
# The twists needed before that day's roll direction fix (arm_safety.SIGN) are gone with it.
# 7 and 8 were seen right at the end of that day; 5 and 6 only follow the tray's spacing from them.
# TODO 1-4 are from before the arm shifted about 3/4 in (cause not found): 4 and 5 now land on nearly
# the same spot. Check 1-6 by eye before running the row.
ROW_FIX = {1: (-0.25, 0.0), 5: (-1.25, 0.0), 6: (-1.25, 0.0), 7: (-1.25, 0.0), 8: (-1.25, 0.0)}
MOVER = [sys.executable, "-u", os.path.join(PKG, "pick_place.py")]
TABLE_Z = s.SURFACE_BELOW_BASE_M / IN      # table height in the base frame, inches (-1.75)


class Panel:
    def __init__(self, root):
        self.root = root
        root.title("Arctos Go-To")
        self.proc = self.spare = None
        self.trusted_start = False
        self.row = None              # Practice Row: {"col", "pick", "place", "done"} while it runs
        self.homed_run = False
        self.then = None             # (command, what): run next if this one succeeds
        self.lines = queue.Queue()
        self.bus = can.interface.Bus(channel="can0", interface="socketcan")
        self.model = s.model()
        self.tip = g.Tip(self.model)

        # Same look as the CAN Control Panel: photo and leaf buttons on the left 3/8,
        # beige side with a black rounded log on the right.
        root.minsize(1140, 770)
        root.geometry("1160x800")
        self.canvas = tk.Canvas(root, highlightthickness=0, bg=look.BEIGE_BG)
        self.canvas.pack(fill="both", expand=True)
        self._bg_photo = self._bg_id = self._resize_job = None
        self._last_size = (0, 0)
        self._bg_source = (look.Image.open(look.BACKGROUND_PATH)
                           if look.Image is not None and os.path.exists(look.BACKGROUND_PATH) else None)
        self.canvas.create_text(20, 22, anchor="w", text="Arctos Go-To", fill=look.TITLE_BROWN,
                                font=("sans-serif", 15, "bold"))
        self.canvas.create_text(20, 46, anchor="w", text="Inches. X, Y from the base; Z above the table",
                                fill=look.TITLE_BROWN, font=("sans-serif", 9))

        def leaf(text, command):
            return look.LeafButton(self.canvas, 145, 106, length=190, width=60, stem_len=14, text=text,
                                   command=command, angle_deg=90, font=look.BUTTON_FONT)

        self.go_btn = leaf("Go", self.go)
        self.dry_btn = leaf("Dry Run", lambda: self.go(dry=True))
        self.cur_btn = leaf("Use Current", self.fill_current)
        self.ready_btn = leaf("Ready", self.ready)
        self.home_btn = leaf("Home (zeros)", self.home)
        self.rehome_btn = leaf("Re-Home (sensors)", self.rehome)
        self.open_btn = leaf("Open Gripper", lambda: self.grip("open"))
        self.close_btn = leaf("Close Gripper", lambda: self.grip("close"))
        self.both_btn = leaf("Pick + Place", self.pick_place)
        self.row_btn = leaf("Practice Row", self.practice_row)
        self.leaves = [self.go_btn, self.dry_btn, self.cur_btn, self.ready_btn, self.home_btn, self.rehome_btn, self.both_btn, self.row_btn, self.open_btn, self.close_btn]
        self.credit = self.canvas.create_text(0, 0, anchor="se", text="Photo by Annie Spratt on Unsplash",
                                              fill=look.TEXT_CREAM, font=("sans-serif", 8))

        # target, STOP and live readout, above the log
        self.top = tk.Frame(self.canvas, bg=look.BEIGE_BG)
        self.top.columnconfigure(0, weight=1)
        tgt = tk.Frame(self.top, bg=look.BEIGE_BG)
        tgt.grid(row=0, column=0, sticky="w")
        # Two spots: the target (Go, and where a piece is picked) and where a piece is set
        # down. The gripper always points straight down; the axis is the fingers' line.
        self.vars, self.align = self.spot_row(tgt, 0, "Target / pick")
        self.place_vars, self.place_align = self.spot_row(tgt, 1, "Place at")
        # STOP stays red and always active: it must not blend in with the leaves.
        tk.Button(self.top, text="STOP", command=self.stop, bg="#c62828", fg="white",
                  activebackground="#8e0000", activeforeground="white", relief="flat",
                  font=("sans-serif", 18, "bold"), width=7, height=2).grid(row=0, column=1, sticky="ne")
        root.bind("<Escape>", lambda _e: self.stop())

        def line(row, font, color=look.TITLE_BROWN):
            w = tk.Label(self.top, text="", bg=look.BEIGE_BG, fg=color, font=font, anchor="w")
            w.grid(row=row, column=0, columnspan=2, sticky="w", pady=(8 if row == 1 else 0, 0))
            return w

        self.tip_lbl = line(1, ("monospace", 12, "bold"))
        self.q_lbl = line(2, ("monospace", 9))
        self.trust_lbl = line(3, look.SMALL_BUTTON_FONT)
        # Only shown while the positions are not trusted.
        self.trust_btn = tk.Button(self.top, text="Trust Position", command=self.trust_position,
                                   bg=look.LEAF_GREEN, fg="white", activebackground=look.LEAF_GREEN_LIGHT,
                                   activeforeground="white", relief="flat", font=look.SMALL_BUTTON_FONT)
        self.trust_btn.grid(row=3, column=1, sticky="e")
        self.trust_btn.grid_remove()
        self.status = line(4, look.SMALL_BUTTON_FONT, look.LEAF_GREEN_DARK)
        self.status.configure(text="Ready.")
        self.top_win = self.canvas.create_window(0, 0, anchor="nw", window=self.top)

        self.log = tk.Text(self.canvas, bg="#000000", fg=look.LEAF_GREEN_LIGHT, font=look.LOG_FONT, wrap="word",
                           bd=0, highlightthickness=0, state="disabled")
        self.log_win = self.canvas.create_window(0, 0, anchor="nw", window=self.log)
        self.canvas.bind("<Configure>", self._on_resize)

        self.load_spare()
        root.after(200, self.poll)
        root.after(100, self.drain)
        root.protocol("WM_DELETE_WINDOW", self.close)

    def spot_row(self, parent, row, title):
        tk.Label(parent, text=title, bg=look.BEIGE_BG, fg=look.TITLE_BROWN, font=look.SMALL_BUTTON_FONT,
                 anchor="w", width=12).grid(row=row, column=0, sticky="w", pady=3)
        cells = {}
        for i, k in enumerate(("x", "y", "z")):
            tk.Label(parent, text=k.upper(), bg=look.BEIGE_BG, fg=look.TITLE_BROWN,
                     font=("sans-serif", 13, "bold")).grid(row=row, column=2 * i + 1, padx=(0 if i == 0 else 8, 4))
            v = tk.StringVar()      # blank: no move until a target is typed
            e = tk.Entry(parent, textvariable=v, width=5, font=("sans-serif", 13), justify="center",
                         bg="white", fg=look.TITLE_BROWN, insertbackground=look.TITLE_BROWN, relief="flat",
                         highlightthickness=2, highlightbackground=look.LEAF_GREEN_LIGHT,
                         highlightcolor=look.LEAF_GREEN)
            e.grid(row=row, column=2 * i + 2, ipady=3)
            if row == 0:
                e.bind("<Return>", lambda _e: self.go())
            cells[k] = v
        align = tk.StringVar(value="x")
        for i, k in enumerate(("x", "y")):
            tk.Radiobutton(parent, text=f"{k.upper()} axis", variable=align, value=k, indicatoron=False,
                           width=6, font=look.SMALL_BUTTON_FONT, bg=look.LEAF_GREEN_DISABLED, fg="white",
                           selectcolor=look.LEAF_GREEN, activebackground=look.LEAF_GREEN_LIGHT,
                           activeforeground="white", relief="flat", offrelief="flat", bd=0,
                           highlightthickness=0, pady=4).grid(row=row, column=7 + i, padx=(8 if i == 0 else 3, 0))
        return cells, align

    # --- layout ---------------------------------------------------------------
    def _on_resize(self, event):
        if self._resize_job is not None:
            self.root.after_cancel(self._resize_job)
        self._resize_job = self.root.after(60, lambda: self._layout(event.width, event.height))

    def _layout(self, w, h):
        self._resize_job = None
        if (w, h) == self._last_size:
            return
        self._last_size = (w, h)
        c = self.canvas
        side = round(w * 3 / 8)
        c.delete("panel")
        c.create_rectangle(side, 0, w, h, fill=look.BEIGE_BG, width=0, tags="panel")
        x1, x2, y1, y2 = side + 20, w - 10, 208, h - 10
        c.create_polygon(look.rounded_rect_points(x1, y1, x2, y2, 20), smooth=True, fill="#000000",
                         outline=look.LEAF_GREEN_DARK, width=2, tags="panel")
        c.tag_lower("panel")
        if self._bg_source is not None:
            self._bg_photo = look.ImageTk.PhotoImage(look.ImageOps.fit(
                self._bg_source, (side, h), method=look.Image.LANCZOS, centering=(0.65, 0.6)))
            if self._bg_id is None:
                self._bg_id = c.create_image(0, 0, anchor="nw")
            c.itemconfigure(self._bg_id, image=self._bg_photo)
            c.tag_lower(self._bg_id)
        step = min(look.BUTTON_MAX_SPACING, (h - 76 - 106) / (len(self.leaves) - 1))
        for i, b in enumerate(self.leaves):
            b.reposition(side / 2, 106 + i * step)
        c.coords(self.credit, side - 12, h - 12)
        c.coords(self.top_win, x1, 14)
        c.itemconfigure(self.top_win, width=x2 - x1)
        c.coords(self.log_win, x1 + 20, y1 + 20)
        c.itemconfigure(self.log_win, width=x2 - x1 - 40, height=y2 - y1 - 40)

    # --- helpers ------------------------------------------------------------
    def write(self, text):
        try:
            if os.path.exists(LOG_FILE) and os.path.getsize(LOG_FILE) > 2_000_000:
                os.replace(LOG_FILE, LOG_FILE + ".old")
            with open(LOG_FILE, "a") as f:
                f.write(f"{time.strftime('%m-%d %H:%M:%S')}  {text.rstrip()}\n")
        except OSError:
            pass                     # a full disk must not stop the app
        self.log.configure(state="normal")
        self.log.insert("end", text.rstrip() + "\n")
        self.log.see("end")
        self.log.configure(state="disabled")

    def busy(self, on, what=""):
        for b in self.leaves:
            b.set_enabled(not on)
        self.status.configure(text=what.capitalize() + "..." if on else "Ready.")

    def read_raw(self):
        try:
            return s.read_all(self.bus, motion.query)
        except s.Unsafe:
            return None

    def fill_current(self):
        raw = self.read_raw()
        if raw:
            p = self.tip(s.raw_to_q(raw)) / IN
            p[2] -= TABLE_Z
            for k, v in zip(("x", "y", "z"), p):
                self.vars[k].set(f"{v:.2f}")

    # --- actions --------------------------------------------------------------
    def load_spare(self):
        """Keep one pick_place.py loaded and waiting for its arguments."""
        if self.spare is None or self.spare.poll() is not None:
            self.spare = subprocess.Popen([*MOVER, "--standby"], cwd=PKG, stdin=subprocess.PIPE,
                                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                          bufsize=1, start_new_session=True)

    def move(self, args, what):
        self.run([*MOVER, *args], what, args)

    def run(self, cmd, what, move_args=None, homing=False):
        if self.proc is not None:
            return
        self.write("$ " + (" ".join(os.path.basename(c) if c.endswith(".py") else c for c in cmd[2:])
                           if "-c" not in cmd else what))
        raw = self.read_raw()
        # Homing changes the zeros part-way, so a STOP then must not keep the position.
        self.trusted_start = not homing and raw is not None and s.trust_problem(raw) is None
        if move_args is not None and self.spare is not None and self.spare.poll() is None:
            try:
                self.spare.stdin.write(json.dumps(move_args) + "\n")
                self.spare.stdin.flush()
                self.proc = self.spare
            except OSError:              # it died just now: start a fresh one below
                pass
            self.spare = None
        if self.proc is None:
            self.proc = subprocess.Popen(cmd, cwd=PKG, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                         text=True, bufsize=1, start_new_session=True)
        self.homed_run = homing
        self.busy(True, what)

        def reader(p):
            for line in p.stdout:
                self.lines.put(line)
            p.wait()
            self.lines.put(None)

        threading.Thread(target=reader, args=(self.proc,), daemon=True).start()

    def spot(self, cells, align, name):
        """A typed spot -> ["x", "y", "z from the base", axis], or None (and says why)."""
        try:
            x, y, z = (float(cells[k].get()) for k in ("x", "y", "z"))
            if not all(math.isfinite(v) for v in (x, y, z)):
                raise ValueError
        except ValueError:
            self.write(f"{name}: x, y and z must be numbers (inches)")
            return None
        if math.hypot(x, y) < 6:
            self.write("Note: X 0, Y 0 is the middle of the arm's own base; the gripper cannot reach that close in.")
        base_z = round(z + TABLE_Z, 4)
        self.write(f"{name}: ({x:g}, {y:g}), {z:g} in above the table (z {base_z:g} from the base, as the lines "
                   f"below show it), fingers along {align.get()}")
        return [str(x), str(y), str(base_z), align.get()]

    def go(self, dry=False):
        t = self.spot(self.vars, self.align, "Target")
        if t:
            self.move(["--go", *t] + (["--dry-run"] if dry else []), "planning" if dry else "moving to the target")

    def pick_place(self):
        """Pick at the target, set down at "Place at", back to Ready."""
        pick = self.spot(self.vars, self.align, "Pick")
        place = self.spot(self.place_vars, self.place_align, "Place")
        if pick and place:
            self.move(["--pick", *pick, "--place", *place], "picking and placing")

    def practice_row(self):
        """Pick each slot of a tray row and set it down at "Place at", one at a time, asking
        before each. "Target / pick" is column 1; the others follow along +y."""
        if self.proc is not None or self.row is not None:
            return
        pick = self.spot(self.vars, self.align, "Column 1")
        place = self.spot(self.place_vars, self.place_align, "Place")
        if pick and place:
            self.row = {"col": 0, "pick": pick, "place": place, "done": []}
            self.next_column()

    def next_column(self):
        while self.row is not None and self.proc is None:
            row = self.row
            row["col"] += 1
            n = row["col"]
            if n > ROW_COLUMNS:
                self.end_row("Row finished")
                return
            x, y, z, axis = row["pick"]
            more_y, twist = ROW_FIX.get(n, (0.0, 0.0))
            y = f"{float(y) + (n - 1) * ROW_PITCH_IN + more_y:.3f}"
            px, py, pz, paxis = row["place"]
            go = messagebox.askyesnocancel(
                "Practice Row", f"Column {n} of {ROW_COLUMNS}\n\nPick at X {float(x):.2f}  Y {float(y):.2f}, "
                f"{float(z) - TABLE_Z:.2f} in above the table"
                + (f", fingers turned {abs(twist):g} deg {'counter-' if twist < 0 else ''}clockwise" if twist else "") +
                f".\nThen place at X {float(px):.2f}  Y {float(py):.2f}, "
                f"{float(pz) - TABLE_Z:.2f} in above the table, where the GRIPPER OPENS and lets go.\n\n"
                "Is the place spot clear, with something there to take the piece?\n\n"
                f"Yes: do column {n}      No: skip it      Cancel: stop the row", default="cancel")
            if self.row is not row:          # STOP was pressed meanwhile
                return
            if go is None:
                self.end_row("Row stopped")
                return
            if go:
                self.write(f"Practice Row: column {n} of {ROW_COLUMNS}")
                self.move(["--pick", x, y, z, axis, "--place", *row["place"], *(["--twist", f"{twist:g}"] if twist else [])],
                          f"column {n}: picking and placing")
                return
            self.write(f"Practice Row: column {n} skipped")

    def end_row(self, why):
        done = ", ".join(map(str, self.row["done"])) or "none"
        self.write(f"{why}. Columns run: {done}.")
        self.row = None

    def ready(self):
        self.move(["--ready"], "moving to Ready")

    def home(self):
        self.move(["--home"], "moving home")

    def rehome(self):
        """Find every joint's zero again with its sensor."""
        if self.proc is not None:
            return
        raw = self.read_raw()
        if raw is None:
            messagebox.showerror("Re-Home", "Not every joint answers. Check the 24 V power.")
            return
        script = lambda name: [sys.executable, "-u", os.path.join(PKG, name), "--yes"]
        if s.trust_problem(raw) is None:
            if messagebox.askokcancel(
                    "Re-Home", "The arm goes to its zeros, OPENS THE GRIPPER, and then all joints find their sensors "
                    "at once (about 3 to 4 minutes).\n\nTake any piece out of the gripper first, keep clear, and "
                    "stay by the 24 V switch: homing has no collision checks.", icon="warning", default="cancel"):
                self.move(["--home"], "moving home, then re-homing")
                self.then = (script("home_fast.py"), "re-homing with the sensors")
        elif messagebox.askokcancel(
                "Re-Home", "The position is not trusted, so the joints find their sensors one at a time "
                "(about 10 minutes), with NO collision checks.\n\nOnly continue if the arm is roughly at its home "
                "pose: upper arm upright, forearm level, facing forward, wrist level, nothing in the way. If it is "
                "not, press Cancel. If the arm really is where the app shows it, use Trust Position and then "
                "Home (zeros) instead.\n\nStay by the 24 V switch.", icon="warning", default="cancel"):
            self.run(script("home_all.py"), "re-homing with the sensors", homing=True)

    def grip(self, what):
        code = ("import sys, pick\n"
                "a = pick.gripper(pick.OPEN if sys.argv[1] == 'open' else pick.CLOSE)\n"
                "sys.exit('the gripper did not answer') if a is None else print(f'gripper {sys.argv[1]}: {a} deg')\n")
        self.run([sys.executable, "-u", "-c", code, what],
                 "opening the gripper" if what == "open" else "closing the gripper")

    def stop_joints(self):
        for _ in range(2):
            for i in range(1, 7):
                self.bus.send(can.Message(arbitration_id=i, data=[0xF7, (i + 0xF7) & 0xFF], is_extended_id=False))
            time.sleep(0.02)

    def stop(self):
        self.then = self.row = None
        self.stop_joints()
        if self.proc is not None and self.proc.poll() is None:
            try:
                os.killpg(self.proc.pid, signal.SIGKILL)     # the whole sequence, at once
            except ProcessLookupError:
                pass
            time.sleep(0.05)
            self.stop_joints()       # in case it had just sent its next move
            if self.trusted_start:
                self.root.after(700, self.keep_position)
        self.write("*** STOP: 0xF7 sent to every joint")

    def keep_position(self):
        """After STOP: the killed move could not record where it ended. The drivers kept
        counting, so if the positions were trusted when it began and every joint now sits
        still (C may hunt a little), they still are."""
        a = self.read_raw()
        time.sleep(0.3)
        b = self.read_raw()
        if a and b and all(abs(a[k] - b[k]) < 0.3 * s.cpd(k) for k in a):
            s.record(b, "stopped from the go-to app")
            self.write("Position kept: you can move again from here.")
        else:
            self.write("Position not kept (a joint is still moving or not answering): press STOP again, or re-home.")

    def trust_position(self):
        """Accept the live positions, after the person at the arm confirms them."""
        if self.proc is not None:
            return
        raw = self.read_raw()
        time.sleep(0.3)
        again = self.read_raw()
        if raw is None or again is None:
            messagebox.showerror("Trust Position", "Not every joint answers. Check the 24 V power.")
            return
        if any(abs(raw[k] - again[k]) >= 0.3 * s.cpd(k) for k in raw):
            messagebox.showerror("Trust Position", "A joint is still moving. Press STOP, then try again.")
            return
        # A driver that lost power counts from 0 again: its position means nothing now.
        old = (s.load_state() or {}).get("raw", {})
        fresh = s.homed_since_record()       # these read zero because they were just homed
        reset = [k.upper() for k in raw if k not in fresh and abs(raw[k]) < 0.1 * s.cpd(k)
                 and (k not in old or abs(old[k]) > 1.0 * s.cpd(k))]
        if reset:
            messagebox.showerror("Trust Position", f"{', '.join(reset)} reads zero, so it has probably lost power "
                                 "since the last move. Use Re-Home.")
            self.write(f"Not trusted: {', '.join(reset)} probably lost power. Use Re-Home.")
            return
        q = s.raw_to_q(again)
        p = self.tip(q) / IN
        if messagebox.askyesno(
                "Trust Position", "The app believes the arm is here:\n\n"
                f"Fingertips:  X {p[0]:.1f}   Y {p[1]:.1f}   {p[2] - TABLE_Z:.1f} in above the table\n"
                f"Base turned:  {q['x']:.0f} deg\nUpper arm:  {q['y']:.0f} deg from upright\n\n"
                "Does the real arm match, and has nobody moved it by hand?\n\n"
                "If you say Yes and it does not match, the arm can hit the table or itself.",
                icon="warning", default="no"):
            s.record(again, "trusted by hand in the go-to app")
            self.write("Position trusted: you can move again from here.")
        else:
            self.write("Position not trusted. If it does not match, use Re-Home.")

    def close(self):
        if self.proc is not None and self.proc.poll() is None:
            self.stop()
            if self.trusted_start:       # stop() saves it later, but this window is about to go
                time.sleep(0.7)
                self.keep_position()
        if self.spare is not None and self.spare.poll() is None:
            self.spare.kill()            # it is only waiting: nothing is moving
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
                    then, self.then = self.then, None
                    if then and rc == 0:
                        self.run(*then, homing=True)
                        continue         # no spare now: loading one would slow the homing
                    if then:
                        self.write("Re-homing was not started, because the move home did not finish.")
                    if self.homed_run and rc == 0:
                        self.write("Homed. Check by eye that the upper arm is upright and the wrist level: "
                                   "a slipped joint can be wrong with no error.")
                    self.load_spare()
                    if self.row is not None:
                        if rc == 0:
                            self.row["done"].append(self.row["col"])
                            self.root.after(300, self.next_column)
                        else:
                            self.end_row(f"Row stopped: column {self.row['col']} did not finish")
                else:
                    self.write(line)
        except queue.Empty:
            pass
        self.root.after(100, self.drain)

    def poll(self):
        if self.proc is not None:       # keep the bus to the move (polling may cost it replies)
            self.root.after(500, self.poll)
            return
        raw = self.read_raw()
        if raw:
            q = s.raw_to_q(raw)
            p = self.tip(q) / IN
            self.tip_lbl.configure(text=f"tip:  x {p[0]:+7.2f}   y {p[1]:+7.2f}   z {p[2] - TABLE_Z:+7.2f} in above table")
            self.q_lbl.configure(text="joints: " + "  ".join(f"{k} {v:+.1f}" for k, v in q.items()))
            why = s.trust_problem(raw)
            self.trust_lbl.configure(text="positions trusted" if why is None else "NOT trusted: press Trust Position, or re-home",
                                     fg="#2e7d32" if why is None else "#c62828")
            (self.trust_btn.grid_remove if why is None else self.trust_btn.grid)()
        else:
            self.tip_lbl.configure(text="tip: no reply from the drivers")
            self.q_lbl.configure(text="")
            self.trust_lbl.configure(text="position unknown", fg="#c62828")
            self.trust_btn.grid_remove()
        self.root.after(500, self.poll)


if __name__ == "__main__":
    root = tk.Tk()
    try:
        Panel(root)
    except Exception as e:      # started from an icon there is no terminal to show this
        root.withdraw()
        messagebox.showerror("Arctos go-to", f"Could not start: {e}\n\nIs the CAN adapter "
                             "plugged in and can0 up? (CAN Control Panel sets it up.)")
        sys.exit(1)
    root.mainloop()
