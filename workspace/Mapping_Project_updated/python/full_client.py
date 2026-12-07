import socket
import struct
import sys
import select
import threading
import queue
import time
import math
import csv
from collections import deque
import tkinter as tk
from tkinter import ttk
from tkinter import messagebox
import numpy as np
from matplotlib.figure import Figure
from matplotlib.colors import ListedColormap
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import matplotlib.animation as animation

HOST = '192.168.1.52'
PORT = 10001

# Packet from the C code (8 floats):
# x (m), y (m), yaw (rad), FrontDistance (mm), RightDistance (mm),
# RobotState, Vref, turn
MAX_RANGE_MM = 1300   # C code sends 1400 for "no valid reading"; ignore anything this far
STATE_NAMES = {5: "CRUISE", 10: "SETTLE", 12: "TURN", 14: "PEEK", 16: "STEP", 20: "BACKUP"}
# Don't add to the map while rotating or reversing (readings smear walls).
# SETTLE and PEEK are stationary, so their readings are the cleanest and are kept.
NO_MAP_STATES = {12, 20}

# ---- Sensor geometry (MEASURE THESE ON YOUR ROBOT) ----
# Offsets are in the robot frame, meters: (forward, left) from the point the
# odometry tracks (middle of the axle)
FRONT_SENSOR_OFFSET = (0.10, 0.00)
FRONT_SENSOR_ANGLE_DEG = 0.0      # relative to heading, + = counterclockwise (left)
RIGHT_SENSOR_OFFSET = (0.08, -0.06)
RIGHT_SENSOR_ANGLE_DEG = -40.0    # angled right, so negative

# ---- Occupancy grid ----
MAP_LIMIT = 3.0       # map covers -MAP_LIMIT to +MAP_LIMIT meters
CELL = 0.05           # meters per grid cell
LOG_HIT = 0.9         # evidence added to the cell the beam hits
LOG_FREE = 0.3        # evidence removed from cells the beam passed through
LOG_MIN, LOG_MAX = -4.0, 4.0
OCCUPIED_THRESHOLD = 1.0    # needs a couple of hits to show up as an obstacle
FREE_THRESHOLD = -0.5


class FloatClientApp:
    def __init__(self, master):
        self.master = master
        self.closing = threading.Event()
        self.received_values = queue.Queue()
        self.last_send_time = None
        master.protocol("WM_DELETE_WINDOW", self.close)
        master.title("TCP Float Client GUI")

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            self.sock.connect((HOST, PORT))
        except Exception as e:
            messagebox.showerror("Connection Error", f"Failed to connect: {e}")
            self.close()
            return

        # Input Fields
        # SendValue1 = Vref (manual), SendValue2 = turn (manual),
        # SendValue3 = mode (1 = autonomous, anything else = manual)
        self.send_entries = []
        for i in range(8):
            label = ttk.Label(master, text=f"SendValue{i+1}")
            label.grid(row=i, column=0)
            entry = ttk.Entry(master, width=10)
            entry.insert(0, "0")
            entry.grid(row=i, column=1)
            self.send_entries.append(entry)

        self.send_button = ttk.Button(master, text="Send", command=self.send_floats)
        self.send_button.grid(row=8, column=0, columnspan=2, pady=5)
        self.keyboard_dialog = None
        self.keyboard_button = ttk.Button(
            master, text="Keyboard Control", command=self.open_keyboard_dialog)
        self.keyboard_button.grid(row=8, column=2, padx=5, pady=5)

        # Map buttons
        self.clear_button = ttk.Button(master, text="Clear Map", command=self.clear_map)
        self.clear_button.grid(row=9, column=0, columnspan=2, pady=5)
        self.save_button = ttk.Button(master, text="Save Map (CSV)", command=self.save_map)
        self.save_button.grid(row=9, column=2, columnspan=2, pady=5)

        # Autonomous / STOP buttons
        self.auto_button = ttk.Button(master, text="Autonomous", command=self.start_auto)
        self.auto_button.grid(row=10, column=0, columnspan=2, pady=5)
        self.stop_button = ttk.Button(master, text="STOP", command=self.stop_robot)
        self.stop_button.grid(row=10, column=2, columnspan=2, pady=5)

        # Received Values
        self.recv_vars = []
        for i in range(8):
            label = ttk.Label(master, text=f"RecvValue{i+1}")
            label.grid(row=i, column=3)
            var = tk.StringVar(value="0")
            entry = ttk.Entry(master, textvariable=var, width=10, state='readonly')
            entry.grid(row=i, column=4)
            self.recv_vars.append(var)

        # Map data
        self.n_cells = int(round(2 * MAP_LIMIT / CELL))
        self.logodds = np.zeros((self.n_cells, self.n_cells))  # [row=y, col=x]
        self.path_points = deque(maxlen=3000)
        self.state_name = "?"
        self.last_pose = None

        # Plot Area (artists are created once and updated, not redrawn from scratch)
        self.fig = Figure(figsize=(6, 6))
        self.ax = self.fig.add_subplot(111)
        self.setup_axes()
        self.canvas = FigureCanvasTkAgg(self.fig, master)
        self.canvas.get_tk_widget().grid(row=0, column=5, rowspan=11, padx=10, pady=10)

        cmap = ListedColormap(['#f2f2f2', '#d8ecd8', '#d62728'])  # unknown, free, obstacle
        self.img = self.ax.imshow(
            np.zeros((self.n_cells, self.n_cells)), cmap=cmap, vmin=0, vmax=2,
            origin='lower', extent=[-MAP_LIMIT, MAP_LIMIT, -MAP_LIMIT, MAP_LIMIT],
            interpolation='nearest', zorder=1)
        self.path_line, = self.ax.plot([], [], color='blue', linewidth=1, zorder=2)
        self.robot_dot, = self.ax.plot([], [], marker='o', color='green',
                                       markersize=8, zorder=3)
        self.heading_line, = self.ax.plot([], [], color='green', linewidth=2, zorder=3)

        self.ani = animation.FuncAnimation(self.fig, self.update_plot, interval=100,
                                           cache_frame_data=False)

        # Threaded Receiver
        self.recv_thread = threading.Thread(target=self.receive_loop, daemon=True)
        self.recv_thread.start()

    def close(self):
        if self.closing.is_set():
            return
        self.closing.set()
        if hasattr(self, 'ani') and self.ani.event_source is not None:
            self.ani.event_source.stop()
        # The receiver checks the closing flag every 0.2 seconds.
        if hasattr(self, 'recv_thread'):
            self.recv_thread.join(timeout=1)
        # Reset the connection immediately to avoid a lingering graceful close
        # on the ESP32. Pending outgoing data may be discarded.
        try:
            if sys.platform == 'win32':
                linger_format = 'HH'
            else:
                linger_format = 'ii'
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER,
                                 struct.pack(linger_format, 1, 0))
        except OSError as e:
            print(f"Could not enable immediate socket close: {e}")
        self.sock.close()
        self.master.destroy()

    def ready_to_send(self):
        # While Keyboard Control is open, allow at most one send every 50 ms.
        if self.keyboard_dialog is not None:
            if self.last_send_time is not None:
                elapsed_seconds = time.monotonic() - self.last_send_time
                if elapsed_seconds < 0.050:
                    return False
        return True

    def send_floats(self):
        if not self.ready_to_send():
            return
        try:
            message = ""
            for i in range(8):
                entry_text = self.send_entries[i].get()
                value = float(entry_text)
                if i > 0:
                    message = message + " "
                message = message + f"{value:.3f}"

            # The ESP32 expects a start byte, the text, and an end byte.
            message_bytes = message.encode('ascii')
            data_str = b'\xFD' + message_bytes + b'\xFF'
            self.sock.sendall(data_str)
            self.last_send_time = time.monotonic()

        except Exception as e:
            messagebox.showerror("Send Error", str(e))

    def set_entry(self, index, text):
        self.send_entries[index].delete(0, tk.END)
        self.send_entries[index].insert(0, text)

    def start_auto(self):
        # SendValue3 = 1 turns on the autonomous state machine
        self.set_entry(2, "1")
        self.send_floats()

    def stop_robot(self):
        # Mode 0 = manual, with zero speed and zero steering
        self.set_entry(0, "0")
        self.set_entry(1, "0")
        self.set_entry(2, "0")
        # Bypass the keyboard rate limit so STOP always goes out
        self.last_send_time = None
        self.send_floats()

    def open_keyboard_dialog(self):
        if self.keyboard_dialog is not None and self.keyboard_dialog.winfo_exists():
            self.keyboard_dialog.deiconify()
            self.keyboard_dialog.lift()
            self.keyboard_dialog.focus_set()
            return

        dialog = tk.Toplevel(self.master)
        self.keyboard_dialog = dialog
        dialog.title("Keyboard Control")
        dialog.transient(self.master)
        dialog.geometry("380x320")
        instructions_label = ttk.Label(
            dialog,
            text=("Manual mode only: SendValue3 must be 0.\n"
                  "In autonomous mode (SendValue3 = 1) these keys are\n"
                  "ignored. Use the STOP button to take control back.\n\n"
                  "Press keys:\n"
                  "Press a for Left\n"
                  "Press f for Right\n"
                  "Press s to Speed Up\n"
                  "Press d to Slow Down\n"
                  "Press x to Stop\n"
                  "Press w to Go Straight\n"
                  "Press q to Quit"),
            justify="left", anchor="nw"
        )
        instructions_label.pack(expand=True, fill="both", padx=20, pady=20)
        dialog.protocol("WM_DELETE_WINDOW", self.close_keyboard_dialog)
        dialog.bind("<Button-1>", self.focus_keyboard_dialog)
        dialog.bind("<KeyPress>", self.handle_control_key)
        dialog.after_idle(dialog.focus_set)

    def focus_keyboard_dialog(self, event):
        self.keyboard_dialog.focus_set()

    def close_keyboard_dialog(self):
        if self.keyboard_dialog is not None:
            self.keyboard_dialog.destroy()
            self.keyboard_dialog = None

    def handle_control_key(self, event):
        key = event.keysym.lower()
        if key == 'q':
            self.close_keyboard_dialog()
            return "break"
        if not self.ready_to_send():
            return "break"
        try:
            if key == 'a':
                value = float(self.send_entries[1].get()) + 0.1
                self.set_entry(1, f"{value:.12g}")
                self.send_floats()
                return "break"

            if key == 'f':
                value = float(self.send_entries[1].get()) - 0.1
                self.set_entry(1, f"{value:.12g}")
                self.send_floats()
                return "break"

            if key == 's':
                value = float(self.send_entries[0].get()) + 0.1
                self.set_entry(0, f"{value:.12g}")
                self.send_floats()
                return "break"

            if key == 'd':
                value = float(self.send_entries[0].get()) - 0.1
                self.set_entry(0, f"{value:.12g}")
                self.send_floats()
                return "break"

            if key == 'x':
                self.set_entry(0, "0.0")
                self.set_entry(1, "0.0")
                self.send_floats()
                return "break"

            if key == 'w':
                self.set_entry(0, "0.2")
                self.set_entry(1, "0.0")
                self.send_floats()
                return "break"

        except ValueError:
            messagebox.showerror(
                "Send Error", "The SendValue being changed must be a number.",
                parent=self.keyboard_dialog)
            return "break"

    def receive_loop(self):
        try:
            buffer = b''
            while not self.closing.is_set():
                readable, _, _ = select.select([self.sock], [], [], 0.2)
                if self.closing.is_set():
                    break
                if not readable:
                    continue
                data = self.sock.recv(1024)
                if not data:
                    break
                buffer += data
                while b'\r\n' in buffer and not self.closing.is_set():
                    line, buffer = buffer.split(b'\r\n', 1)
                    try:
                        line_text = line.decode()
                        values = [float(s) for s in line_text.split()]
                        if len(values) == 8:
                            self.received_values.put(values)
                    except (ValueError, UnicodeDecodeError):
                        continue
        except Exception as e:
            if not self.closing.is_set():
                print(f"Receive loop error: {e}")

    # ---------------- Mapping ----------------

    def setup_axes(self):
        self.ax.set_title(f"Map  (state: {self.state_name})")
        self.ax.set_xlabel("X (m)")
        self.ax.set_ylabel("Y (m)")
        self.ax.set_xlim(-MAP_LIMIT, MAP_LIMIT)
        self.ax.set_ylim(-MAP_LIMIT, MAP_LIMIT)
        self.ax.set_aspect('equal')
        self.ax.set_autoscale_on(False)
        self.ax.grid(True, alpha=0.3)

    def clear_map(self):
        self.logodds[:] = 0
        self.path_points.clear()
        self.last_pose = None

    def save_map(self):
        try:
            with open("map_points.csv", "w", newline="") as f:
                writer = csv.writer(f)
                writer.writerow(["type", "x_m", "y_m"])
                for p in self.path_points:
                    writer.writerow(["path", p[0], p[1]])
                rows, cols = np.where(self.logodds > OCCUPIED_THRESHOLD)
                for r, c in zip(rows, cols):
                    writer.writerow(["obstacle",
                                     -MAP_LIMIT + (c + 0.5) * CELL,
                                     -MAP_LIMIT + (r + 0.5) * CELL])
            messagebox.showinfo("Saved", "Map saved to map_points.csv")
        except Exception as e:
            messagebox.showerror("Save Error", str(e))

    def world_to_cell(self, x, y):
        col = int((x + MAP_LIMIT) / CELL)
        row = int((y + MAP_LIMIT) / CELL)
        if 0 <= col < self.n_cells and 0 <= row < self.n_cells:
            return row, col
        return None

    def add_reading(self, x, y, yaw, offset, sensor_angle_deg, dist_mm):
        """Update the grid with one range reading."""
        if dist_mm >= MAX_RANGE_MM or dist_mm <= 0:
            return
        d = dist_mm / 1000.0
        # Sensor position in the world frame
        sx = x + offset[0] * math.cos(yaw) - offset[1] * math.sin(yaw)
        sy = y + offset[0] * math.sin(yaw) + offset[1] * math.cos(yaw)
        beam = yaw + math.radians(sensor_angle_deg)
        ux, uy = math.cos(beam), math.sin(beam)

        # Cells the beam passed through are probably free
        free_cells = set()
        step = CELL * 0.5
        for k in range(int(max(d - CELL, 0) / step)):
            cell = self.world_to_cell(sx + ux * k * step, sy + uy * k * step)
            if cell is not None:
                free_cells.add(cell)
        for r, c in free_cells:
            self.logodds[r, c] = max(self.logodds[r, c] - LOG_FREE, LOG_MIN)

        # The cell at the end of the beam is probably an obstacle
        hit = self.world_to_cell(sx + ux * d, sy + uy * d)
        if hit is not None:
            r, c = hit
            self.logodds[r, c] = min(self.logodds[r, c] + LOG_HIT, LOG_MAX)

    def update_display(self, values):
        for i in range(len(values)):
            self.recv_vars[i].set(f"{values[i]:.2f}")

        x, y, yaw = values[0], values[1], values[2]
        front, right = values[3], values[4]   # mm
        state = int(round(values[5]))

        self.state_name = STATE_NAMES.get(state, "?")
        self.last_pose = (x, y, yaw)
        self.path_points.append((x, y))

        # No mapping while rotating or reversing
        if state in NO_MAP_STATES:
            return

        self.add_reading(x, y, yaw, FRONT_SENSOR_OFFSET, FRONT_SENSOR_ANGLE_DEG, front)
        self.add_reading(x, y, yaw, RIGHT_SENSOR_OFFSET, RIGHT_SENSOR_ANGLE_DEG, right)

    def update_plot(self, frame):
        if self.closing.is_set():
            return
        while True:
            try:
                values = self.received_values.get_nowait()
            except queue.Empty:
                break
            self.update_display(values)

        # 0 = unknown, 1 = free, 2 = obstacle
        shown = np.zeros_like(self.logodds)
        shown[self.logodds < FREE_THRESHOLD] = 1
        shown[self.logodds > OCCUPIED_THRESHOLD] = 2
        self.img.set_data(shown)

        if self.path_points:
            px, py = zip(*self.path_points)
            self.path_line.set_data(px, py)

        if self.last_pose is not None:
            x, y, yaw = self.last_pose
            self.robot_dot.set_data([x], [y])
            self.heading_line.set_data([x, x + 0.15 * math.cos(yaw)],
                                       [y, y + 0.15 * math.sin(yaw)])

        self.ax.set_title(f"Map  (state: {self.state_name})")


if __name__ == "__main__":
    root = tk.Tk()
    app = FloatClientApp(root)
    try:
        root.mainloop()
    finally:
        app.close()