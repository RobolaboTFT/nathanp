import tkinter as tk
from tkinter import ttk  # Import ttk for the Notebook (tabs)
from tkinter import messagebox
import platform
import queue
from PIL import Image, ImageTk
import numpy as np
import math
from typing import Dict, Callable, Optional, Tuple

from core.robot import RobotState, ControlState

# Typography: one family, three sizes. Values use the platform monospace font so digits stay aligned.
FONT_TITLE = ("Helvetica", 18, "bold")
FONT_SECTION = ("Helvetica", 13, "bold")
FONT_LABEL = ("Helvetica", 11, "bold")
FONT_TEXT = ("Helvetica", 11)
FONT_VALUE = "TkFixedFont"

class DashboardUI:
    """
    Tkinter interface. Does not handle any logic.
    Purely displays and captures user input.
    """
    def __init__(self, root: tk.Tk, swarm_states: Dict[int, RobotState], frame_size: Tuple[int, int] = (640, 360)):
        self.root = root
        self.root.title("NEMO Project Dashboard")
        self.swarm_states = swarm_states
        
        # macOS adaptation
        if platform.system() == 'Darwin':
            self.root.tk.call('tk', 'scaling', 2.0)
        
        self.selected_robot_id = tk.IntVar(value=1)
        self.dragged_shape_id = None  # Replaces selected_shape_id for drag-and-drop
        self.pic_on = False
        self.photo = None  
        self.connected = False
        self._shown_connected: Optional[bool] = None  # Last state painted on the connection labels
        self.broker_label = "localhost:1883"
        self.video_queue = queue.Queue(maxsize=2)
        
        # Dimensions
        # Shared coordinate frame (16:9 like the camera): video, target canvases and robot positions
        self.CANVAS_W, self.CANVAS_H = frame_size
        self.CIRC_SIZE = 200
        self.CIRC_CENTER = self.CIRC_SIZE // 2
        self.CIRC_RADIUS = 70
        
        # Creating callbacks for the main to plug into
        self.on_command: Optional[Callable[[int, str, float], None]] = None
        self.on_connect_request: Optional[Callable[[str, int], None]] = None
        self.on_picture_toggle: Optional[Callable[[bool], None]] = None
        self.on_snapshot_request: Optional[Callable[[], None]] = None
        self.on_window_close: Optional[Callable[[], None]] = None

        # --- Hungarian shape assignment ---
        self.on_optimized_shape_request: Optional[Callable[[list], None]] = None
        self.hungarian_targets: list[Tuple[float, float]] = []
        self.hungarian_ui_elements: list[int] = []       
        
        self._build_ui()
        self._load_pid_values()
        self._start_refresh_loop()

    # ==========================================
    # INTERFACE BUILDING
    # ==========================================
    
    def _build_ui(self):
        """Builds the entire main grid along with the tab system."""
        # Header, visible from every tab: robot selection and swarm-wide emergency stop
        frame_header = tk.Frame(self.root, padx=10, pady=6)
        frame_header.pack(side=tk.TOP, fill=tk.X)
        tk.Label(frame_header, text="Selected robot:", font=FONT_SECTION).pack(side=tk.LEFT, padx=(0, 5))
        for i in range(1, 6):
            tk.Radiobutton(frame_header, text=f"Nemo {i}", font=FONT_TEXT, variable=self.selected_robot_id, value=i,
                           command=self._on_robot_switch).pack(side=tk.LEFT, padx=8)
        # A Label rather than a Button: macOS ignores background colors on tk.Button
        btn_stop_all = tk.Label(frame_header, text="STOP ALL  (Space)", font=FONT_SECTION, bg="#c62828", fg="white",
                                padx=18, pady=8, cursor="hand2")
        btn_stop_all.pack(side=tk.RIGHT)
        btn_stop_all.bind("<Button-1>", lambda e: self._trigger_stop_all())
        self.root.bind_all("<space>", self._on_space_key)
        # Clicking anywhere outside a text field gives the keyboard back to the window, so Space stops again
        self.root.bind_all("<Button-1>", self._release_text_focus, add="+")

        # Status bar, packed before the notebook so it keeps its place when the window shrinks
        self.lbl_status = tk.Label(self.root, text="Ready", font=FONT_TEXT, anchor="w", padx=10, pady=4,
                                   relief=tk.SUNKEN, borderwidth=1)
        self.lbl_status.pack(side=tk.BOTTOM, fill=tk.X)

        # Tab system creation
        self.notebook = ttk.Notebook(self.root)
        self.notebook.pack(expand=True, fill='both')

        # --- TAB 1: Main Dashboard ---
        self.tab_main = tk.Frame(self.notebook)
        self.notebook.add(self.tab_main, text="Main Dashboard")

        # Robot panel and video side by side at the top, Swarm panel below on the left, sized to its content
        self.tab_main.grid_rowconfigure(0, weight=1)
        self.tab_main.grid_columnconfigure(0, weight=1)
        self.tab_main.grid_columnconfigure(1, weight=1)

        self.frame_robot = tk.LabelFrame(self.tab_main, text="Robot Nemo 1", borderwidth=2, relief=tk.GROOVE, font=FONT_TITLE)
        self.frame_robot.grid(row=0, column=0, sticky="nw", padx=10, pady=10)

        self.frame_vis = tk.LabelFrame(self.tab_main, text="Video & Targeting", borderwidth=2, relief=tk.GROOVE, font=FONT_TITLE)
        self.frame_vis.grid(row=0, column=1, sticky="nw", padx=(0, 10), pady=10)

        self.frame_comm = tk.LabelFrame(self.tab_main, text="Swarm", borderwidth=2, relief=tk.GROOVE, font=FONT_TITLE)
        self.frame_comm.grid(row=1, column=0, columnspan=2, sticky="w", padx=10, pady=(0, 10))

        self._build_comm_panel()
        self._build_robot_control_panel()
        self._build_visualization_panel()

        # --- TAB 2: Formation ---
        self.tab_extra = tk.Frame(self.notebook)
        self.notebook.add(self.tab_extra, text="Formation")
        
        # Build panels in extra tab
        self._build_extra_panels()

        self.root.protocol("WM_DELETE_WINDOW", self._handle_close)

    def _build_comm_panel(self):
        """Builds the MQTT connection area."""
        # MQTT Panel
        frame_mqtt = tk.LabelFrame(self.frame_comm, text="MQTT Connection", font=FONT_SECTION)
        frame_mqtt.pack(side=tk.LEFT, padx=10, pady=10)
        
        # Everything on one line so the panel stays short and the Connect button is never squeezed out
        self.val_ip = tk.StringVar(value="localhost")
        self.val_port = tk.StringVar(value="1883")
        tk.Label(frame_mqtt, text="Broker IP:", font=FONT_TEXT).pack(side=tk.LEFT, padx=(5, 2), pady=8)
        tk.Entry(frame_mqtt, textvariable=self.val_ip, width=16).pack(side=tk.LEFT)
        tk.Label(frame_mqtt, text="Port:", font=FONT_TEXT).pack(side=tk.LEFT, padx=(10, 2))
        tk.Entry(frame_mqtt, textvariable=self.val_port, width=6).pack(side=tk.LEFT)

        tk.Button(frame_mqtt, text="Connect", command=self._trigger_connect).pack(side=tk.LEFT, padx=10)
        self.lbl_conn = tk.Label(frame_mqtt, text="", font=FONT_LABEL, anchor="w", width=30)
        self.lbl_conn.pack(side=tk.LEFT, padx=(0, 5))

    def _build_extra_panels(self):
        """Builds the Shape panels inside the Formation tab."""
        # Swarm Shape
        frame_swarm = tk.LabelFrame(self.tab_extra, text="Manual Shape (drag robots)", font=FONT_SECTION)
        frame_swarm.pack(side=tk.LEFT, anchor="nw", padx=20, pady=20)
        
        # Same dimensiosn as main canvas
        self.canvas_shape = tk.Canvas(frame_swarm, width=self.CANVAS_W, height=self.CANVAS_H, background='LightSkyBlue1', cursor="hand2")
        self.canvas_shape.pack(side=tk.TOP)
        
        # Drag & Drop bindings
        self.canvas_shape.bind("<ButtonPress-1>", self._on_shape_press)
        self.canvas_shape.bind("<B1-Motion>", self._on_shape_drag)
        self.canvas_shape.bind("<ButtonRelease-1>", self._on_shape_release)
        
        self.shapes_ui = {}
        colors = ["yellow", "tan2", "red", "blue", "gray35"]
        r = 12 # Radius
        
        for i in range(1, 6):
            # Initial positioning
            x_offset = self.CANVAS_W * (2 * i - 1) / 10
            y_offset = self.CANVAS_H // 2
            
            # Adaptive text color for readability
            text_color = "white" if colors[i-1] in ["blue", "gray35", "red"] else "black"

            # Circle creation (oval)
            oval_id = self.canvas_shape.create_oval(
                x_offset - r, y_offset - r, 
                x_offset + r, y_offset + r, 
                fill=colors[i-1], outline="black"
            )
            # Number creation
            text_id = self.canvas_shape.create_text(
                x_offset, y_offset, 
                text=str(i), font=FONT_LABEL, fill=text_color
            )
            
            # Store IDs
            self.shapes_ui[i] = {"oval": oval_id, "text": text_id}

        tk.Button(frame_swarm, text="Send Shape", command=self._send_swarm_shape).pack(side=tk.TOP, pady=10)

        # Shape Hungarian Panel
        frame_hungarian = tk.LabelFrame(self.tab_extra, text="Optimized Shape (click 5 targets, right-click to move)", font=FONT_SECTION)
        frame_hungarian.pack(side=tk.LEFT, anchor="nw", padx=20, pady=20)
        
        self.canvas_hungarian = tk.Canvas(frame_hungarian, width=self.CANVAS_W, height=self.CANVAS_H, background='LightSkyBlue1', cursor="tcross")
        self.canvas_hungarian.pack(side=tk.TOP)
        
        # Bind left click to add targets and right click to move whole formation
        self.canvas_hungarian.bind("<Button-1>", self._on_hungarian_click)
        self.canvas_hungarian.bind("<Button-3>", self._on_hungarian_right_click)
        self.canvas_hungarian.bind("<Button-2>", self._on_hungarian_right_click)
        
        # Buttons container for Clear and Send
        frame_h_btns = tk.Frame(frame_hungarian)
        frame_h_btns.pack(side=tk.TOP, pady=10)
        
        self.lbl_hungarian_count = tk.Label(frame_h_btns, text="", font=FONT_LABEL, width=12)
        self.lbl_hungarian_count.pack(side=tk.LEFT, padx=5)
        tk.Button(frame_h_btns, text="Clear Targets", command=self._clear_hungarian_targets).pack(side=tk.LEFT, padx=5)
        self.btn_send_hungarian = tk.Button(frame_h_btns, text="Send Optimized Shape", command=self._send_hungarian_shape)
        self.btn_send_hungarian.pack(side=tk.LEFT, padx=5)
        self._update_hungarian_count()

    def _build_robot_control_panel(self):
        frame_ctrl = tk.LabelFrame(self.frame_robot, text="Robot Control", font=FONT_SECTION)
        frame_ctrl.pack(side=tk.LEFT, fill=tk.Y, padx=10)

        # Current control mode of the selected robot (some controls switch it implicitly)
        frame_mode = tk.Frame(frame_ctrl)
        frame_mode.pack(side=tk.TOP, pady=(5, 0))
        tk.Label(frame_mode, text="Mode:", font=FONT_LABEL).pack(side=tk.LEFT)
        self.lbl_mode = tk.Label(frame_mode, text="", font=FONT_LABEL, fg="white", padx=8, pady=2, width=11)
        self.lbl_mode.pack(side=tk.LEFT, padx=5)

        # Layout container for Compass (Left) and Level Slider (Right)
        frame_compass_level = tk.Frame(frame_ctrl)
        frame_compass_level.pack(side=tk.TOP, pady=5, fill=tk.X)

        # Level slider
        frame_level = tk.Frame(frame_compass_level)
        frame_level.pack(side=tk.RIGHT, padx=10)
        tk.Label(frame_level, text="Level value:", font=FONT_LABEL).pack(side=tk.TOP)
        self.level_var = tk.IntVar()
        self.scale_level = tk.Scale(frame_level, from_=100, to=0, resolution=1, orient=tk.VERTICAL, 
                                    length=self.CIRC_SIZE, variable=self.level_var, command=self._on_level_change)
        self.scale_level.pack(side=tk.TOP)
        self.scale_level.bind("<Button-1>", self._on_level_click)

        # Compass (direction control)
        frame_compass = tk.Frame(frame_compass_level)
        frame_compass.pack(side=tk.LEFT, padx=10)
        tk.Label(frame_compass, text="Direction control:", font=FONT_LABEL).pack(side=tk.TOP)
        self.canvas_circ = tk.Canvas(frame_compass, width=self.CIRC_SIZE, height=self.CIRC_SIZE, bg="white")
        self.canvas_circ.pack(pady=5)
        self.canvas_circ.create_oval(self.CIRC_CENTER - self.CIRC_RADIUS, self.CIRC_CENTER - self.CIRC_RADIUS, 
                                     self.CIRC_CENTER + self.CIRC_RADIUS, self.CIRC_CENTER + self.CIRC_RADIUS, outline="black")
        self.needle = self.canvas_circ.create_line(self.CIRC_CENTER, self.CIRC_CENTER, self.CIRC_CENTER + self.CIRC_RADIUS, self.CIRC_CENTER, width=3, fill="red")
        self.needle_text = self.canvas_circ.create_text(self.CIRC_CENTER, self.CIRC_CENTER, text="0°", font=FONT_VALUE, fill="black")
        self.canvas_circ.bind("<B1-Motion>", self._on_circular_drag)
        self.canvas_circ.bind("<Button-1>", self._on_circular_drag)

        # Orientation
        self.rot_var = tk.DoubleVar()
        tk.Label(frame_ctrl, text="Orientation control (°):", font=FONT_LABEL).pack()
        self.scale_rot = tk.Scale(frame_ctrl, variable=self.rot_var, from_=0, to=360, orient=tk.HORIZONTAL, length=self.CIRC_SIZE, command=self._on_orientation_change)
        self.scale_rot.pack()
        self.scale_rot.bind("<Button-1>", self._on_rot_click)
        
        # Cap Control (desired_orientation)
        frame_cap = tk.Frame(frame_ctrl)
        frame_cap.pack(side=tk.TOP, pady=10)
        tk.Label(frame_cap, text="Cap control (°):", font=FONT_LABEL).pack(side=tk.LEFT, padx=(10, 0))
        self.cap_var = tk.StringVar(value="0")
        tk.Spinbox(frame_cap, from_=0, to=360, increment=1, textvariable=self.cap_var, width=8).pack(side=tk.LEFT, padx=10)
        tk.Button(frame_cap, text="OK", command=self._on_cap_change).pack(side=tk.LEFT)
        
        # Stop
        tk.Button(frame_ctrl, text="STOP", command=self._trigger_stop, 
                  highlightbackground='red', fg='red', font=FONT_LABEL).pack(pady=10)

        # Compass auto-calibration
        tk.Button(frame_ctrl, text="Calibrate compass", command=self._trigger_calibration).pack()
        self.lbl_calib = tk.Label(frame_ctrl, text="", font=FONT_TEXT)
        self.lbl_calib.pack(pady=(0, 10))

        # PIDs
        frame_pid_info = tk.Frame(self.frame_robot)
        frame_pid_info.pack(side=tk.LEFT, padx=10, fill=tk.Y)

        # When checked, PID and Level values are sent to every robot
        self.apply_all_var = tk.BooleanVar(value=False)
        tk.Checkbutton(frame_pid_info, text="Apply PID & Level to all robots", variable=self.apply_all_var,
                       font=FONT_LABEL).pack(side=tk.TOP, pady=(0, 5))

        frame_pid = tk.LabelFrame(frame_pid_info, text="PID Controller", font=FONT_SECTION)
        frame_pid.pack(side=tk.TOP)
        
        self.pid_vars = {}
        self._build_pid_row(frame_pid, "Orientation loop", ["Kp1", "Ki1", "Kd1"])
        self._build_pid_row(frame_pid, "Direction loop", ["Kp2", "Ki2", "Kd2"])
        self._build_pid_row(frame_pid, "Position loop", ["Kp3", "Kd3"])

        # Telemetry, as a "name | value | unit" grid so values line up
        frame_info = tk.LabelFrame(frame_pid_info, text="Telemetry", font=FONT_SECTION)
        frame_info.pack(side=tk.TOP, pady=10, fill=tk.X)
        frame_info.grid_columnconfigure(1, weight=1)

        self.info_values = {}
        rows = [("m1", "Motor M1", ""), ("m2", "Motor M2", ""), ("m3", "Motor M3", ""),
                ("compass", "Compass", "°"), ("dir", "Computed direction", "°"), ("pos", "Position", "px")]
        for i, (key, name, unit) in enumerate(rows):
            tk.Label(frame_info, text=name, font=FONT_TEXT, anchor="w").grid(row=i, column=0, sticky="w", padx=(8, 12))
            value = tk.Label(frame_info, text="—", font=FONT_VALUE, anchor="e")
            value.grid(row=i, column=1, sticky="e")
            tk.Label(frame_info, text=unit, font=FONT_TEXT, anchor="w", width=2).grid(row=i, column=2, sticky="w", padx=(2, 8))
            self.info_values[key] = value

    def _build_pid_row(self, parent: tk.Widget, title: str, params: list):
        """Generates a PID settings row."""
        tk.Label(parent, text=title, font=FONT_LABEL).pack(side=tk.TOP, pady=(10, 0))
        row = tk.Frame(parent)
        row.pack(side=tk.TOP)
        for param in params:
            tk.Label(row, text=param, font=FONT_TEXT).pack(side=tk.LEFT, padx=(4, 0))
            var = tk.StringVar(value="0")
            self.pid_vars[param] = var
            tk.Spinbox(row, from_=0, to=1000, increment=0.01, textvariable=var, width=7, font=FONT_VALUE).pack(side=tk.LEFT)
        tk.Button(row, text="OK", command=lambda p=params: self._send_pids(p)).pack(side=tk.LEFT, padx=5)

    def _build_visualization_panel(self):
        """Builds the video display, which is also the targeting area (click = target)."""
        # Video canvas: same frame as the robot positions, so a click is a target on the video
        self.canvas_video = tk.Canvas(self.frame_vis, width=self.CANVAS_W, height=self.CANVAS_H, bg="black", cursor="tcross")
        self.canvas_video.pack(pady=5)
        self.img_id = self.canvas_video.create_image(self.CANVAS_W//2, self.CANVAS_H//2, anchor=tk.CENTER)
        # Created after the image so it is drawn on top of the video
        self.target_ui = self.canvas_video.create_oval(0, 0, 0, 0, outline="red", width=2)
        self.canvas_video.bind("<Button-1>", self._on_video_click)
        frame_pic = tk.Frame(self.frame_vis)
        frame_pic.pack()
        tk.Button(frame_pic, text="Record pictures", command=self._toggle_picture).pack(side=tk.LEFT)
        self.lbl_pic = tk.Label(frame_pic, text="", font=FONT_LABEL, width=14)
        self.lbl_pic.pack(side=tk.LEFT, padx=5)
        self._update_picture_label()
        tk.Button(frame_pic, text="Snapshot", command=self._take_snapshot).pack(side=tk.LEFT)

    # ==========================================
    # PRIVATE METHODS (inputs)
    # ==========================================

    def _trigger_connect(self):
        ip = self.val_ip.get().strip()
        try:
            port = int(self.val_port.get())
            if not 0 < port < 65536:
                raise ValueError
        except ValueError:
            self.show_status(f"Invalid port '{self.val_port.get()}': enter a number between 1 and 65535.", "error")
            return
        if not ip:
            self.show_status("Enter the broker IP address.", "error")
            return
        self.show_status(f"Connecting to {ip}:{port}...")
        self.broker_label = f"{ip}:{port}"
        if self.on_connect_request:
            self.on_connect_request(ip, port)

    def _trigger_stop(self):
        r_id = self.selected_robot_id.get()
        if self.on_command:
            self.on_command(r_id, "state", float(ControlState.STOP.value))
        self.show_status(f"STOP sent to Nemo {r_id}.", "warning")

    TEXT_FIELD_CLASSES = ("Entry", "Spinbox", "TEntry", "TSpinbox", "Text")

    def _on_space_key(self, event):
        # A space typed into a text field (IP, port, PID, cap) is just a character, not an emergency stop
        if event.widget.winfo_class() in self.TEXT_FIELD_CLASSES:
            return
        self._trigger_stop_all()

    def _release_text_focus(self, event):
        if isinstance(event.widget, tk.Misc) and event.widget.winfo_class() not in self.TEXT_FIELD_CLASSES:
            self.root.focus_set()

    def _trigger_stop_all(self):
        if self.on_command:
            for r_id in range(1, 6):
                self.on_command(r_id, "state", float(ControlState.STOP.value))
        self.show_status("STOP sent to all robots.", "warning")

    def _trigger_calibration(self):
        r_id = self.selected_robot_id.get()
        if not messagebox.askyesno("Compass calibration",
                                   f"Nemo {r_id} will spin in place for about 20 s.\n"
                                   "Make sure it is in open water, away from walls and other robots.\n\nStart?"):
            return
        if r_id in self.swarm_states:
            self.swarm_states[r_id].calib_status = ""
            self.swarm_states[r_id].calib_progress = 0.0
        if self.on_command:
            self.on_command(r_id, "state", float(ControlState.CALIBRATE.value))
        self.show_status(f"Compass calibration started on Nemo {r_id}.")

    def _target_robot_ids(self) -> list:
        """Robots that PID / Level settings apply to: all of them, or only the selected one."""
        if self.apply_all_var.get():
            return list(range(1, 6))
        return [self.selected_robot_id.get()]

    def _send_pids(self, params: list):
        # Validate the whole row first so a typo never sends half of it
        values = {}
        for p in params:
            try:
                values[p] = float(self.pid_vars[p].get())
            except ValueError:
                self.show_status(f"Invalid value for {p}: '{self.pid_vars[p].get()}'. Nothing was sent.", "error")
                return
        r_ids = self._target_robot_ids()
        if self.on_command:
            for p, val in values.items():
                for r_id in r_ids:
                    self.on_command(r_id, p, val)
        gains = ", ".join(f"{p}={v:g}" for p, v in values.items())
        target = "all robots" if len(r_ids) > 1 else f"Nemo {r_ids[0]}"
        self.show_status(f"{gains} sent to {target}.", "success")

    def _on_orientation_change(self, val):
        r_id = self.selected_robot_id.get()
        if self.on_command:
            self.on_command(r_id, "desired_rotation", float(val))
            self.on_command(r_id, "state", float(ControlState.ORIENTATION.value))

    def _on_rot_click(self, event):
        length = self.scale_rot.winfo_width()
        if length > 0:
            ratio = event.x / length
            val = ratio * 360
            val = max(0, min(360, val))
            self.rot_var.set(val)
            self._on_orientation_change(val)

    def _on_cap_change(self):
        r_id = self.selected_robot_id.get()
        if self.on_command:
            try:
                cap_val = float(self.cap_var.get())
            except ValueError:
                self.show_status(f"Invalid cap value '{self.cap_var.get()}'.", "error")
                return
            self.on_command(r_id, "desired_orientation", cap_val)
            self.show_status(f"Cap {cap_val:g}° sent to Nemo {r_id}.", "success")

    def _on_level_change(self, val):
        if self.on_command:
            for r_id in self._target_robot_ids():
                self.on_command(r_id, "level", float(val))

    def _on_level_click(self, event):
        length = self.scale_level.winfo_height()
        if length > 0:
            ratio = event.y / length
            val = 100 - (ratio * 100)
            val = max(0, min(100, int(val)))
            self.level_var.set(val)
            self._on_level_change(val)

    def _on_circular_drag(self, event):
        dx = event.x - self.CIRC_CENTER
        dy = self.CIRC_CENTER - event.y
        angle = math.atan2(dy, dx)
        deg = int((math.degrees(angle) + 360) % 360)
        
        x = self.CIRC_CENTER + self.CIRC_RADIUS * math.cos(angle)
        y = self.CIRC_CENTER - self.CIRC_RADIUS * math.sin(angle)
        self.canvas_circ.coords(self.needle, self.CIRC_CENTER, self.CIRC_CENTER, x, y)
        self.canvas_circ.itemconfig(self.needle_text, text=f"{deg}°")
        
        r_id = self.selected_robot_id.get()
        if self.on_command:
            self.on_command(r_id, "desired_direction", float(deg))
            self.on_command(r_id, "state", float(ControlState.DIRECTION.value))

    def _on_video_click(self, event):
        x, y = event.x, event.y
        r = 16
        self.canvas_video.coords(self.target_ui, x - r, y - r, x + r, y + r)
        
        r_id = self.selected_robot_id.get()
        if self.on_command:
            self.on_command(r_id, "desired_x_pos", float(x))
            self.on_command(r_id, "desired_y_pos", float(y))
            self.on_command(r_id, "state", float(ControlState.POSITION.value))
        self.show_status(f"Nemo {r_id} → target ({x}, {y}).")

    # --- NEW DRAG & DROP FUNCTIONS FOR THE SHAPE PANEL ---
    def _on_shape_press(self, event):
        """Detects if a shape robot was clicked."""
        self.dragged_shape_id = None
        # Check if click coordinates are inside one of the ovals
        for r_id, items in self.shapes_ui.items():
            coords = self.canvas_shape.coords(items["oval"])
            if coords:
                x1, y1, x2, y2 = coords
                if x1 <= event.x <= x2 and y1 <= event.y <= y2:
                    self.dragged_shape_id = r_id
                    break

    def _on_shape_drag(self, event):
        """Moves the grabbed robot following the mouse."""
        if self.dragged_shape_id is not None:
            r = 12
            # Keep the circle inside the canvas
            x = max(r, min(self.CANVAS_W - r, event.x))
            y = max(r, min(self.CANVAS_H - r, event.y))
            
            # Oval movement
            self.canvas_shape.coords(
                self.shapes_ui[self.dragged_shape_id]["oval"], 
                x - r, y - r, 
                x + r, y + r
            )
            # Text movement (centered)
            self.canvas_shape.coords(
                self.shapes_ui[self.dragged_shape_id]["text"], 
                x, y
            )

    def _on_shape_release(self, event):
        """Releases the robot."""
        self.dragged_shape_id = None
    # ----------------------------------------------------------------

    def _send_swarm_shape(self):
        if not self.on_command: return
        for i in range(1, 6):
            coords = self.canvas_shape.coords(self.shapes_ui[i]["oval"])
            if coords:
                
                cx = ((coords[0] + coords[2]) / 2.0) 
                cy = ((coords[1] + coords[3]) / 2.0) 
                
                self.on_command(i, "desired_x_pos", float(cx))
                self.on_command(i, "desired_y_pos", float(cy))
                self.on_command(i, "state", float(ControlState.POSITION.value))
        self.show_status("Manual shape sent to all robots.", "success")

    def _on_hungarian_click(self, event):
        """Adds a generic target point on the Hungarian canvas (maximum 5)."""
        if len(self.hungarian_targets) < 5:
            x, y = event.x, event.y
            self.hungarian_targets.append((x, y))

            # Draw a black cross to mark the target
            r = 6
            l1 = self.canvas_hungarian.create_line(x - r, y - r, x + r, y + r, fill="black", width=2)
            l2 = self.canvas_hungarian.create_line(x - r, y + r, x + r, y - r, fill="black", width=2)
            self.hungarian_ui_elements.extend([l1, l2])
            self._update_hungarian_count()
        else:
            self.show_status("5 targets already placed: right-click to move the formation, or Clear Targets.", "warning")

    def _update_hungarian_count(self):
        """Shows how many targets are placed; sending is only possible with exactly 5."""
        n = len(self.hungarian_targets)
        self.lbl_hungarian_count.config(text=f"{n}/5 targets", fg="#2e7d32" if n == 5 else "black")
        self.btn_send_hungarian.config(state=tk.NORMAL if n == 5 else tk.DISABLED)

    def _on_hungarian_right_click(self, event):
        """Translates the entire formation to a new center and sends it automatically."""
        if len(self.hungarian_targets) != 5:
            self.show_status(f"Place 5 targets before moving the formation ({len(self.hungarian_targets)}/5).", "error")
            return

        # 1. Calculate the current barycenter (center) of the formation
        center_x = sum(t[0] for t in self.hungarian_targets) / 5.0
        center_y = sum(t[1] for t in self.hungarian_targets) / 5.0

        # 2. Calculate the offset between the right-click and the old center
        dx = event.x - center_x
        dy = event.y - center_y

        # 3. Apply the offset to all targets
        self.hungarian_targets = [(x + dx, y + dy) for x, y in self.hungarian_targets]

        # 4. Visually update the crosses on the canvas
        r = 6
        for i, (x, y) in enumerate(self.hungarian_targets):
            # Each target has 2 lines, stored sequentially in the list
            l1 = self.hungarian_ui_elements[i * 2]
            l2 = self.hungarian_ui_elements[i * 2 + 1]
            self.canvas_hungarian.coords(l1, x - r, y - r, x + r, y + r)
            self.canvas_hungarian.coords(l2, x - r, y + r, x + r, y - r)

        # 5. Automatically send the updated shape to the robots
        self._send_hungarian_shape()

    def _clear_hungarian_targets(self):
        """Clears all placed targets from the canvas and memory."""
        self.hungarian_targets.clear()
        for item in self.hungarian_ui_elements:
            self.canvas_hungarian.delete(item)
        self.hungarian_ui_elements.clear()
        self._update_hungarian_count()

    def _send_hungarian_shape(self):
        """Scales the coordinates and sends them to the orchestrator."""
        if len(self.hungarian_targets) != 5:
            self.show_status(f"Place exactly 5 targets before sending ({len(self.hungarian_targets)}/5).", "error")
            return

        if not self.on_optimized_shape_request:
            return

        # Send the list of 5 (x, y) tuples to main.py
        self.on_optimized_shape_request(self.hungarian_targets)
        self.show_status("Optimized shape sent to all robots.", "success")

    def _on_robot_switch(self):
        """Updates the panel title when changing the robot."""
        r_id = self.selected_robot_id.get()
        self.frame_robot.config(text=f"Robot Nemo {r_id}")
        
        if r_id in self.swarm_states:
            state = self.swarm_states[r_id]
            if hasattr(state, 'level'):
                self.level_var.set(state.level)
            if hasattr(state, 'desired_orientation'):
                self.cap_var.set(str(state.desired_orientation))
        self._load_pid_values()

    def _load_pid_values(self):
        """Fills the PID fields with the gains stored for the selected robot."""
        state = self.swarm_states.get(self.selected_robot_id.get())
        if state is None:
            return
        for param, var in self.pid_vars.items():
            var.set(f"{getattr(state, param, 0.0):g}")

    def _toggle_picture(self):
        self.pic_on = not self.pic_on
        self._update_picture_label()
        if self.on_picture_toggle:
            self.on_picture_toggle(self.pic_on)
        self.show_status("Picture recording started." if self.pic_on else "Picture recording stopped.")

    def _update_picture_label(self):
        if self.pic_on:
            self.lbl_pic.config(text="● Recording", fg="#c62828")
        else:
            self.lbl_pic.config(text="Not recording", fg="gray40")

    def _take_snapshot(self):
        """Saves a single picture."""
        if self.on_snapshot_request:
            self.on_snapshot_request()
        self.show_status("Snapshot requested.")

    def show_status(self, message: str, level: str = "info"):
        """Shows a message in the status bar. level: info, success, warning or error."""
        colors = {"info": "black", "success": "#2e7d32", "warning": "#e65100", "error": "#c62828"}
        self.lbl_status.config(text=message, fg=colors.get(level, "black"))

    def _handle_close(self):
        if self.on_window_close:
            self.on_window_close()
        self.root.destroy()

    # ==========================================
    # PUBLIC METHODS (screen updates)
    # ==========================================

    def set_broker(self, ip: str, port: int):
        """Pre-fills the MQTT fields (e.g. from config.json)."""
        self.val_ip.set(ip)
        self.val_port.set(str(port))
        self.broker_label = f"{ip}:{port}"

    def set_connection_status(self, is_connected: bool):
        # Called from the MQTT thread: only store the flag, the refresh loop repaints the labels
        self.connected = is_connected

    def _refresh_connection_labels(self):
        if self.connected == self._shown_connected:
            return
        if self.connected:
            text, color = f"● Connected to {self.broker_label}", "#2e7d32"
        else:
            text, color = "● Disconnected", "#c62828"
        self.lbl_conn.config(text=text, fg=color)
        # Only announce real transitions, not the initial state
        if self._shown_connected is not None:
            if self.connected:
                self.show_status(f"Connected to MQTT broker {self.broker_label}.", "success")
            else:
                self.show_status(f"MQTT connection to {self.broker_label} lost or failed.", "error")
        self._shown_connected = self.connected

    def _refresh_mode_badge(self, state: ControlState):
        colors = {ControlState.DIRECTION: "#1565c0", ControlState.ORIENTATION: "#6a1b9a",
                  ControlState.POSITION: "#2e7d32", ControlState.STOP: "#616161",
                  ControlState.CALIBRATE: "#e65100"}
        self.lbl_mode.config(text=state.name, bg=colors.get(state, "#616161"))

    def update_video_frame(self, rgb_frame: np.ndarray):
        try:
            self.video_queue.put_nowait(rgb_frame)
        except queue.Full:
            pass

    def _start_refresh_loop(self):
        try:
            while True:
                rgb_frame = self.video_queue.get_nowait()
                img = Image.fromarray(rgb_frame)
                self.photo = ImageTk.PhotoImage(image=img)
                self.canvas_video.itemconfig(self.img_id, image=self.photo)
        except queue.Empty:
            pass

        self._refresh_connection_labels()

        r_id = self.selected_robot_id.get()
        if r_id in self.swarm_states:
            state = self.swarm_states[r_id]
            self._refresh_mode_badge(state.state)
            self.info_values["m1"].config(text=f"{state.M1:.1f}")
            self.info_values["m2"].config(text=f"{state.M2:.1f}")
            self.info_values["m3"].config(text=f"{state.M3:.1f}")
            self.info_values["compass"].config(text=f"{state.measured_orientation:.1f}")
            self.info_values["dir"].config(text=f"{state.computed_direction:.1f}")
            # (-1, -1) means the robot is not detected by the camera
            if state.x_pos < 0 or state.y_pos < 0:
                self.info_values["pos"].config(text="—")
            else:
                self.info_values["pos"].config(text=f"({int(state.x_pos)}, {int(state.y_pos)})")
            if state.calib_status:
                self.lbl_calib.config(text=state.calib_status)
            elif state.state == ControlState.CALIBRATE:
                self.lbl_calib.config(text=f"Calibrating... {state.calib_progress:.0f}%")
            else:
                self.lbl_calib.config(text="")
            
        self.root.after(100, self._start_refresh_loop)