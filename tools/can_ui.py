"""Motor control UI for The Apple over the Nucleo-F042K6 CAN node (tools/nucleo-can).

The Nucleo is put in raw mode ("R 1"): every CAN frame it receives arrives as "F <id> <hex>".
  0x101  status, 10 Hz: int16 rpm, int16 target rpm, int16 iq (0.01 A), uint8 flags, uint8 counter
  0x103  capture header: uint16 N, uint8 decimation, 0, int16 rpm at the start
  0x400+ capture sample i: int16 ia, ic, id, iq (ADC counts, 48.8 mA)
Commands go to the Nucleo as text lines: "s <rpm> <ramp rpm/s>" (repeated every 100 ms),
"x" (stop repeating: the motor stops itself after 500 ms), "c <n>" (capture request).

The status is graphed live (speed, target and iq over the last SPEED_WINDOW_S seconds).
Captures are plotted; "Save CSV" writes the last one (default folder tools/captures) plus
<name>-speed.csv: the speed graph's data (rpm, target, iq command) as it was when the capture
finished, with the capture request time marked.

Usage: python tools/can_ui.py [COM port]
Needs pyserial and matplotlib.
"""
import csv
import os
import queue
import sys
import threading
import time
import tkinter as tk
from collections import deque
from tkinter import filedialog, ttk

import numpy as np
import serial
import serial.tools.list_ports
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure
from matplotlib.ticker import MultipleLocator

AMPS_PER_COUNT = 5.0 / 1024.0 / (200.0 * 0.0005)  # INA240A4, 0.5 mOhm, 10-bit ADC on 5 V
ADC_RATE_HZ = 10000.0
STATUS_ID, CAP_HEADER_ID, CAP_DATA_ID = 0x101, 0x103, 0x400
FLAG_NAMES = ["OVERCURRENT", "TIMEOUT", "NO_HALL", "ISR_OVERRUN", "LEARNING"]
FLAG_BAD = 0x01 | 0x04 | 0x08
SPEED_WINDOW_S = 60.0
CAPTURE_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "captures")


def s16(lo, hi):
    v = lo | (hi << 8)
    return v - 0x10000 if v & 0x8000 else v


class Link:
    """Serial port to the Nucleo; a reader thread queues the received lines."""

    def __init__(self):
        self.ser = None
        self.lines = queue.Queue()
        self.thread = None

    def open(self, port):
        self.ser = serial.Serial(port, 115200, timeout=0.1)
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()
        self.send("")
        self.send("R 1")

    def close(self):
        if self.ser:
            try:
                self.send("x")
                self.send("R 0")
                time.sleep(0.05)
                self.ser.close()
            except serial.SerialException:
                pass
        self.ser = None

    def send(self, line):
        if self.ser:
            self.ser.write((line + "\r").encode("ascii"))

    def _reader(self):
        buf = b""
        ser = self.ser
        while ser is self.ser and ser is not None:
            try:
                buf += ser.read(256)
            except (serial.SerialException, TypeError, AttributeError):
                if ser is self.ser:  # not a deliberate close
                    self.lines.put(("error", "serial port lost"))
                return
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self.lines.put(("line", line.decode("ascii", "replace").strip()))


class App:
    def __init__(self, root, port=None):
        self.root = root
        self.link = Link()
        self.status_t = 0.0
        self.cap = None  # dict while a capture is being received
        self.cap_requested = 0.0
        self.last_cap = None  # (file name, rows, speed rows, request time on the speed graph)
        self.trend = deque()  # (t, rpm, target, iq) from the status frames
        self.trend_t0 = None
        self.trend_dirty = False
        self.trend_paused = False
        root.title("The Apple - CAN motor UI")
        root.protocol("WM_DELETE_WINDOW", self.quit)

        top = ttk.Frame(root, padding=6)
        top.pack(side=tk.TOP, fill=tk.X)

        # Connection
        conn = ttk.LabelFrame(top, text="Nucleo", padding=6)
        conn.pack(side=tk.LEFT, fill=tk.Y)
        self.port_var = tk.StringVar(value=port or "")
        self.port_box = ttk.Combobox(conn, textvariable=self.port_var, width=10, values=self.ports())
        self.port_box.grid(row=0, column=0, padx=2)
        if not port and self.port_box["values"]:
            self.port_var.set(self.port_box["values"][0])
        self.conn_btn = ttk.Button(conn, text="Connect", command=self.toggle_connect)
        self.conn_btn.grid(row=0, column=1, padx=2)
        ttk.Button(conn, text="↻", width=3, command=lambda: self.port_box.configure(values=self.ports())).grid(row=0, column=2)

        # Speed
        spd = ttk.LabelFrame(top, text="Speed (real rpm)", padding=6)
        spd.pack(side=tk.LEFT, fill=tk.Y, padx=6)
        self.rpm_var = tk.StringVar(value="640")
        e = ttk.Entry(spd, textvariable=self.rpm_var, width=7)
        e.grid(row=0, column=0, padx=2)
        e.bind("<Return>", lambda _: self.set_speed())
        ttk.Button(spd, text="Set", command=self.set_speed).grid(row=0, column=1, padx=2)
        ttk.Button(spd, text="Stop (0)", command=lambda: self.set_speed(0)).grid(row=0, column=2, padx=2)
        ttk.Button(spd, text="Release (x)", command=self.release).grid(row=0, column=3, padx=2)
        ttk.Label(spd, text="ramp rpm/s").grid(row=0, column=4, padx=(8, 2))
        self.ramp_var = tk.StringVar(value="4000")  # the dsPIC start-up ramp
        r = ttk.Spinbox(spd, from_=100, to=10000, increment=500, textvariable=self.ramp_var, width=6)
        r.grid(row=0, column=5, padx=2)
        r.bind("<Return>", lambda _: self.set_speed())
        quick = ttk.Frame(spd)
        quick.grid(row=1, column=0, columnspan=6, pady=(4, 0))
        for r in (640, 1930, 2680, 3110, 3320):
            ttk.Button(quick, text=str(r), width=5, command=lambda r=r: self.set_speed(r)).pack(side=tk.LEFT, padx=1)

        # Status
        st = ttk.LabelFrame(top, text="Status (0x101)", padding=6)
        st.pack(side=tk.LEFT, fill=tk.Y)
        self.st_rpm = ttk.Label(st, text="--- rpm", font=("Consolas", 16, "bold"), width=10)
        self.st_rpm.grid(row=0, column=0, rowspan=2, padx=4)
        self.st_tgt = ttk.Label(st, text="target ---", font=("Consolas", 10), width=14)
        self.st_tgt.grid(row=0, column=1, sticky="w")
        self.st_iq = ttk.Label(st, text="iq ---", font=("Consolas", 10), width=14)
        self.st_iq.grid(row=1, column=1, sticky="w")
        self.st_flags = tk.Label(st, text="no status", font=("Consolas", 10), width=26, anchor="w")
        self.st_flags.grid(row=0, column=2, sticky="w")
        self.st_age = ttk.Label(st, text="", font=("Consolas", 9))
        self.st_age.grid(row=1, column=2, sticky="w")

        # Speed graph
        gr = ttk.LabelFrame(top, text="Speed graph", padding=6)
        gr.pack(side=tk.LEFT, fill=tk.Y, padx=(6, 0))
        self.pause_btn = ttk.Button(gr, text="Pause", width=8, command=self.toggle_pause)
        self.pause_btn.grid(row=0, column=0)

        # Capture
        cp = ttk.LabelFrame(top, text="Capture", padding=6)
        cp.pack(side=tk.LEFT, fill=tk.Y, padx=6)
        ttk.Label(cp, text="every n-th sample").grid(row=0, column=0)
        self.dec_var = tk.IntVar(value=1)
        ttk.Spinbox(cp, from_=1, to=255, textvariable=self.dec_var, width=4).grid(row=0, column=1, padx=2)
        ttk.Button(cp, text="Capture", command=self.capture).grid(row=0, column=2, padx=2)
        self.save_btn = ttk.Button(cp, text="Save CSV", command=self.save_capture, state=tk.DISABLED)
        self.save_btn.grid(row=0, column=3, padx=2)
        self.cap_prog = ttk.Progressbar(cp, length=160, maximum=256)
        self.cap_prog.grid(row=1, column=0, columnspan=2, pady=(4, 0), sticky="w")
        self.cap_lbl = ttk.Label(cp, text="", width=22)
        self.cap_lbl.grid(row=1, column=2, sticky="w")

        # Plot
        self.fig = Figure(figsize=(10, 8), dpi=96)
        gs = self.fig.add_gridspec(3, 1, height_ratios=[1, 1.3, 1])
        self.ax_sp = self.fig.add_subplot(gs[0])
        self.ax_iq = self.ax_sp.twinx()
        self.ax_ph = self.fig.add_subplot(gs[1])
        self.ax_dq = self.fig.add_subplot(gs[2], sharex=self.ax_ph)
        (self.ln_rpm,) = self.ax_sp.plot([], [], lw=1.5, label="rpm")
        (self.ln_tgt,) = self.ax_sp.plot([], [], lw=1, ls="--", label="target")
        (self.ln_iq,) = self.ax_iq.plot([], [], lw=0.8, color="tab:red", alpha=0.6, label="iq cmd")
        self.ax_sp.set_ylabel("speed (rpm)")
        self.ax_iq.set_ylabel("iq command (A)", color="tab:red")
        self.ax_sp.set_xlabel("time since connect (s)")
        self.ax_sp.set_xlim(0, 10)
        self.ax_sp.xaxis.set_minor_locator(MultipleLocator(1.0))  # 1 s subticks
        self.ax_sp.grid(True, alpha=0.3)
        self.ax_sp.grid(True, which="minor", axis="x", alpha=0.12)
        self.ax_sp.legend(handles=[self.ln_rpm, self.ln_tgt, self.ln_iq], loc="upper left", fontsize=8)
        self.ax_ph.set_ylabel("phase current (A)")
        self.ax_dq.set_ylabel("rotor frame (A)")
        self.ax_dq.set_xlabel("capture time (ms)")
        self.fig.tight_layout()
        self.canvas = FigureCanvasTkAgg(self.fig, master=root)
        NavigationToolbar2Tk(self.canvas, root).update()
        self.canvas.get_tk_widget().pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        # Log
        self.log = tk.Text(root, height=6, font=("Consolas", 9))
        self.log.pack(side=tk.BOTTOM, fill=tk.X)

        root.after(50, self.poll)
        root.after(200, self.redraw_trend)
        if port:
            self.toggle_connect()

    # ---------- helpers ----------
    @staticmethod
    def ports():
        return [p.device for p in serial.tools.list_ports.comports()]

    def say(self, text):
        self.log.insert(tk.END, time.strftime("%H:%M:%S ") + text + "\n")
        self.log.see(tk.END)

    # ---------- actions ----------
    def toggle_connect(self):
        if self.link.ser:
            self.link.close()
            self.conn_btn.configure(text="Connect")
            self.say("disconnected")
            return
        try:
            self.link.open(self.port_var.get())
        except serial.SerialException as ex:
            self.say(f"cannot open {self.port_var.get()}: {ex}")
            return
        self.conn_btn.configure(text="Disconnect")
        self.trend.clear()
        self.trend_t0 = None
        self.say(f"connected to {self.port_var.get()}")

    def set_speed(self, rpm=None):
        if rpm is None:
            try:
                rpm = int(self.rpm_var.get())
            except ValueError:
                self.say("speed must be a whole number")
                return
        try:
            ramp = int(self.ramp_var.get())
        except ValueError:
            self.say("ramp must be a whole number")
            return
        ramp = max(100, min(10000, ramp))  # the dsPIC clamps to the same range
        self.ramp_var.set(str(ramp))
        self.rpm_var.set(str(rpm))
        self.link.send(f"s {rpm} {ramp}")

    def release(self):
        self.link.send("x")

    def capture(self):
        dec = max(1, min(255, int(self.dec_var.get())))
        self.cap = {"n": 256, "dec": dec, "rpm": None, "data": {}, "t": time.time()}
        self.cap_requested = time.time()
        self.cap_prog["value"] = 0
        self.cap_lbl.configure(text="requested")
        self.link.send(f"c {dec}")

    def quit(self):
        self.link.close()
        self.root.destroy()

    # ---------- receive ----------
    def poll(self):
        try:
            while True:
                kind, line = self.link.lines.get_nowait()
                if kind == "error":
                    self.say(line)
                    self.link.ser = None
                    self.conn_btn.configure(text="Connect")
                elif line.startswith("F "):
                    self.frame(line)
                elif line:
                    self.say(line)
        except queue.Empty:
            pass
        if self.status_t:
            age = time.time() - self.status_t
            self.st_age.configure(text=f"last status {age:4.1f} s ago" if age > 0.5 else "")
            if age > 1.0:
                self.st_flags.configure(text="no status", bg="#e8e8e8")
        if self.cap and self.cap["data"] and time.time() - self.cap["t"] > 1.5:
            self.finish_capture()  # stalled: plot what arrived
        elif self.cap and not self.cap["data"] and time.time() - self.cap_requested > 6:
            self.cap_lbl.configure(text="no response")
            self.cap = None
        self.root.after(50, self.poll)

    def frame(self, line):
        parts = line.split()
        try:
            fid = int(parts[1], 16)
            data = bytes.fromhex(parts[2]) if len(parts) > 2 else b""
        except (IndexError, ValueError):
            return
        if fid == STATUS_ID and len(data) == 8:
            self.status(data)
        elif fid == CAP_HEADER_ID and len(data) == 8:
            n = data[0] | (data[1] << 8)
            if not self.cap:
                self.cap = {"data": {}}
            trig = data[6] | (data[7] << 8)
            self.cap.update(n=n, dec=data[2], rpm=s16(data[4], data[5]), t=time.time(), data={},
                            fault=bool(data[3]), trig=trig if data[3] else None)
            if data[3]:
                self.say("OVERCURRENT TRIP: receiving the fault capture (samples around the trip)")
                self.cap_requested = time.time()
            self.cap_prog.configure(maximum=n)
            self.cap_lbl.configure(text=f"receiving 0/{n}")
        elif CAP_DATA_ID <= fid < CAP_DATA_ID + 0x400 and len(data) == 8:
            if not self.cap:
                return
            i = fid - CAP_DATA_ID
            self.cap["data"][i] = [s16(data[2 * k], data[2 * k + 1]) for k in range(4)]
            self.cap["t"] = time.time()
            k = len(self.cap["data"])
            self.cap_prog["value"] = k
            self.cap_lbl.configure(text=f"receiving {k}/{self.cap['n']}")
            if k >= self.cap["n"] or i == self.cap["n"] - 1:
                self.finish_capture()
        elif fid == 0x100:
            self.say("dsPIC start-up banner: " + data.decode("ascii", "replace"))
        else:
            self.say(line)

    def status(self, d):
        rpm, tgt, iq, flags = s16(d[0], d[1]), s16(d[2], d[3]), s16(d[4], d[5]), d[6]
        self.status_t = time.time()
        self.st_rpm.configure(text=f"{rpm:5d} rpm")
        self.st_tgt.configure(text=f"target {tgt:5d}")
        self.st_iq.configure(text=f"iq {iq / 100:+6.2f} A")
        if self.trend_t0 is None:
            self.trend_t0 = self.status_t
        t = self.status_t - self.trend_t0
        self.trend.append((t, rpm, tgt, iq / 100))
        while self.trend and self.trend[0][0] < t - SPEED_WINDOW_S:
            self.trend.popleft()
        self.trend_dirty = True
        names = [n for b, n in enumerate(FLAG_NAMES) if flags & (1 << b)]
        color = "#f4a0a0" if flags & FLAG_BAD else "#f8e08e" if flags else "#a8e0a8"
        self.st_flags.configure(text=" ".join(names) or "OK", bg=color)

    def toggle_pause(self):
        """Freezes the speed graph (data keeps being recorded) so it can be zoomed and read."""
        self.trend_paused = not self.trend_paused
        self.pause_btn.configure(text="Resume" if self.trend_paused else "Pause")
        self.ax_sp.set_title("paused" if self.trend_paused else "", fontsize=9, color="tab:red")
        self.trend_dirty = True
        self.canvas.draw_idle()

    def redraw_trend(self):
        if self.trend_dirty and self.trend and not self.trend_paused:
            self.trend_dirty = False
            t, rpm, tgt, iq = (np.array(c) for c in zip(*self.trend))
            self.ln_rpm.set_data(t, rpm)
            self.ln_tgt.set_data(t, tgt)
            self.ln_iq.set_data(t, iq)
            right = max(t[-1], 10.0)
            self.ax_sp.set_xlim(max(0.0, right - SPEED_WINDOW_S), right)
            hi = max(rpm.max(), tgt.max(), 100)
            self.ax_sp.set_ylim(min(0, rpm.min()), hi * 1.1)
            lo_i, hi_i = min(iq.min(), 0), max(iq.max(), 1)
            pad = (hi_i - lo_i) * 0.1
            self.ax_iq.set_ylim(lo_i - pad, hi_i + pad)
            self.canvas.draw_idle()
        self.root.after(200, self.redraw_trend)

    def save_capture(self):
        if not self.last_cap:
            return
        os.makedirs(CAPTURE_DIR, exist_ok=True)
        path = filedialog.asksaveasfilename(
            initialdir=CAPTURE_DIR, initialfile=self.last_cap[0], defaultextension=".csv",
            filetypes=[("CSV", "*.csv"), ("All files", "*.*")])
        if not path:
            return
        name, rows, speed, t_req = self.last_cap
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_ms", "ia_A", "ib_A", "ic_A", "id_A", "iq_A", "rpm", "decimation"])
            w.writerows(rows)
        speed_path = os.path.splitext(path)[0] + "-speed.csv"
        with open(speed_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "rpm", "target_rpm", "iq_cmd_A", "capture_requested"])
            out = [(t, [f"{t:.2f}", rpm, tgt, f"{iq:.2f}", 0]) for t, rpm, tgt, iq in speed]
            if t_req is not None:  # a marker row, in time order
                out.append((t_req, [f"{t_req:.2f}", "", "", "", 1]))
            w.writerows(r for _, r in sorted(out, key=lambda x: x[0]))
        self.say(f"capture saved: {path} (+ {os.path.basename(speed_path)})")

    def finish_capture(self):
        cap, self.cap = self.cap, None
        n = cap["n"]
        arr = np.full((n, 4), np.nan)
        for i, v in cap["data"].items():
            if i < n:
                arr[i] = v
        missing = int(np.isnan(arr[:, 0]).sum())
        arr *= AMPS_PER_COUNT
        ia, ic, idd, iq = arr.T
        ib = -(ia + ic)
        dt = cap["dec"] / ADC_RATE_HZ
        t = np.arange(n) * dt * 1000.0
        trig = cap.get("trig")
        if trig is not None:
            t = t - trig * dt * 1000.0  # 0 = the trip

        self.ax_ph.clear()
        self.ax_dq.clear()
        for y, name in ((ia, "ia"), (ib, "ib = -(ia+ic)"), (ic, "ic")):
            self.ax_ph.plot(t, y, label=name, lw=1)
        self.ax_dq.plot(t, idd, label="id", lw=1)
        self.ax_dq.plot(t, iq, label="iq", lw=1)
        rpm = cap.get("rpm")
        title = f"{time.strftime('%H:%M:%S')}  {rpm if rpm is not None else '?'} rpm, {1 / dt:.0f} Hz"
        if trig is not None:
            title = "OVERCURRENT TRIP  " + title
        if missing:
            title += f", {missing} samples missing"
        peak = np.nanmax(np.abs(np.stack([ia, ib, ic])))
        title += f"  |  phase peak {peak:.1f} A, id sd {np.nanstd(idd):.2f} A, iq sd {np.nanstd(iq):.2f} A"
        self.ax_ph.set_title(title, fontsize=9)
        self.ax_ph.set_ylabel("phase current (A)")
        self.ax_dq.set_ylabel("rotor frame (A)")
        self.ax_dq.set_xlabel("time (ms)")
        for ax in (self.ax_ph, self.ax_dq):
            ax.grid(True, alpha=0.3)
            ax.legend(loc="upper right", fontsize=8)
        if trig is not None:
            for ax in (self.ax_ph, self.ax_dq):
                ax.axvline(0, color="red", lw=1, ls="--")
            self.ax_ph.axhline(23.4, color="red", lw=0.8, alpha=0.5)
            self.ax_ph.axhline(-23.4, color="red", lw=0.8, alpha=0.5)
            self.ax_dq.set_xlabel("time from the trip (ms)")
        self.ax_dq.set_xlim(t[0], t[-1])  # shared with ax_ph; starts at 0 except for a trip
        self.fig.tight_layout()
        self.canvas.draw_idle()
        self.cap_prog["value"] = n - missing
        self.cap_lbl.configure(text=f"done, {missing} missing" if missing else "done")

        rows = [[f"{t[k]:.1f}"] + [("" if np.isnan(x) else f"{x:.3f}") for x in (ia[k], ib[k], ic[k], idd[k], iq[k])] + [rpm, cap["dec"]]
                for k in range(n)]
        t_req = self.cap_requested - self.trend_t0 if self.trend_t0 and self.cap_requested else None
        self.last_cap = (time.strftime("cap-%Y%m%d-%H%M%S.csv"), rows, list(self.trend), t_req)
        self.save_btn.configure(state=tk.NORMAL)


def main():
    root = tk.Tk()
    App(root, sys.argv[1] if len(sys.argv) > 1 else None)
    root.mainloop()


if __name__ == "__main__":
    main()
