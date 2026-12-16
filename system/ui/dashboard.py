import tkinter as tk
from tkinter import ttk  # Import ttk for the Notebook (tabs)
from tkinter import messagebox
import tkinter.font as tkfont
from PIL import Image, ImageTk
import numpy as np
import math
import time
from typing import Dict, Callable, Optional, Tuple

from core.robot import RobotState, ControlState, SAFETY_PARAMS
from ui.formation_panel import MovingFormationPanel
from ui.shape_panel import FixedShapePanel

# Typography: one family, three sizes. Values use the platform monospace font so digits stay aligned.
FONT_TITLE = ("Helvetica", 20, "bold")
FONT_SECTION = ("Helvetica", 15, "bold")
FONT_LABEL = ("Helvetica", 13, "bold")
FONT_TEXT = ("Helvetica", 13)
FONT_VALUE_SIZE = 13
FONT_VALUE = "TkFixedFont"

# One color per robot, used everywhere: header cards, video overlay and Formation tab.
# (fill, readable text color on it); robots beyond the list reuse it from the start.
ROBOT_PALETTE = [("yellow", "black"), ("tan2", "black"), ("red", "white"), ("blue", "white"), ("gray35", "white"),
                 ("green3", "black"), ("magenta3", "white"), ("cyan3", "black"), ("orange", "black"), ("purple3", "white")]


def robot_color(r_id: int) -> str:
    return ROBOT_PALETTE[(r_id - 1) % len(ROBOT_PALETTE)][0]


def robot_text_color(r_id: int) -> str:
    return ROBOT_PALETTE[(r_id - 1) % len(ROBOT_PALETTE)][1]

MODE_COLORS = {ControlState.DIRECTION: "#1565c0", ControlState.ORIENTATION: "#6a1b9a",
               ControlState.POSITION: "#2e7d32", ControlState.STOP: "#616161",
               ControlState.CALIBRATE: "#e65100", ControlState.SWARM: "#00838f"}

# Swarm behaviours, in the order of core.swarm.Behaviour (index = number sent to the robot)
SWARM_BEHAVIOURS = ["Avoid", "Aggregate", "Disperse", "Flock"]

# Freshness thresholds (s). Robots publish telemetry every 50 ms, the camera runs at video rate.
FRESH_S = 1.0
STALE_S = 5.0

# Width (characters) of the telemetry value columns
TELEMETRY_CHARS = 11

class DashboardUI:
    """
    Tkinter interface. Does not handle any logic.
    Purely displays and captures user input.
    """
    def __init__(self, root: tk.Tk, swarm_states: Dict[int, RobotState], frame_size: Tuple[int, int] = (640, 360)):
        self.root = root
        self.root.title("NEMO Project Dashboard")
        self.swarm_states = swarm_states
        
        # Tk's own scaling is used (no forced factor), so the point sizes above are real macOS sizes
        tkfont.nametofont(FONT_VALUE).configure(size=FONT_VALUE_SIZE)
        
        # Robots come from the state dict built by main.py (from config.json): no fixed count of 5
        self.robot_ids = sorted(swarm_states)
        self.n_robots = len(self.robot_ids)
        self.selected_robot_id = tk.IntVar(value=self.robot_ids[0])
        self.dragged_shape_id = None  # Replaces selected_shape_id for drag-and-drop
        self._last_rot_sent: Optional[int] = None    # last values sent by the sliders
        self._last_level_sent: Optional[int] = None
        self.pic_on = False
        self.photo = None  
        self.connected = False
        self._shown_connected: Optional[bool] = None  # Last state painted on the connection labels
        self.broker_label = "localhost:1883"
        self.position_source = "cam"  # label of the position freshness on the robot cards
        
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
        # Motor-1-up reference of a robot for this session (robot_id, compass value), for the virtual lidar
        self.on_compass_up: Optional[Callable[[int, float], None]] = None
        self.compass_up: Dict[int, float] = {}
        self.require_compass_up = False  # set by main.py when the virtual lidar needs these references
        # Trial recording (side-by-side video + log) and lidar map window
        # (kind, start) with kind "swarm" (real + sim + log), "sim" or "real"; returns False if it could not start
        self.on_video_toggle: Optional[Callable[[str, bool], bool]] = None
        # Show the lidar (areas, echoes, neighbours, command) on the map of the videos, or only the robots
        self.on_lidar_toggle: Optional[Callable[[bool], None]] = None
        # Show the desired formation (path, places) on the map of the videos
        self.on_formation_toggle: Optional[Callable[[bool], None]] = None
        # Show the CNN boxes on the camera in the real and real+sim videos
        self.on_cnn_toggle: Optional[Callable[[bool], None]] = None
        self.video_on = {"swarm": False, "sim": False, "real": False}

        # --- Hungarian shape assignment ---
        # Returns {robot_id: target_index} once robots are assigned, or None on error
        self.on_optimized_shape_request: Optional[Callable[[list], Optional[Dict[int, int]]]] = None
        self.hungarian_targets: list[Tuple[float, float]] = []
        self.hungarian_marks: list[Dict[str, int]] = []  # canvas items per target: two cross lines and a label
        self.hungarian_assignment: Dict[int, int] = {}   # robot_id -> target index, empty until sent

        # --- Moving formation (ui/formation_panel.py, run by core/formation_runner.py) ---
        # on_formation_start(shape, spacing, end, start, orientation_deg, v_max) -> problems ([] = started)
        self.on_formation_start: Optional[Callable[..., list]] = None
        self.on_formation_stop: Optional[Callable[[], None]] = None
        self.on_formation_lenient: Optional[Callable[[bool], None]] = None
        self.formation_view: Optional[Callable[[], dict]] = None
        # --- Fixed shape (ui/shape_panel.py): on_shape_place(shape, spacing, center, orientation_deg)
        # -> (problems, {robot_id: (x, y)}), problems == [] means sent ---
        self.on_shape_place: Optional[Callable[..., tuple]] = None
        
        self._build_ui()
        self._load_pid_values()
        self._start_refresh_loop()

    # ==========================================
    # INTERFACE BUILDING
    # ==========================================
    
    def _setup_styles(self):
        """Fonts for ttk widgets, which take them from styles rather than from a font option."""
        style = ttk.Style(self.root)
        style.configure("Title.TLabelframe.Label", font=FONT_TITLE)
        style.configure("Section.TLabelframe.Label", font=FONT_SECTION)
        style.configure("Bold.TCheckbutton", font=FONT_LABEL)
        style.configure("Stop.TButton", font=FONT_LABEL, foreground="#c62828")

    def _build_ui(self):
        """Builds the entire main grid along with the tab system."""
        # ttk widgets get the native look (aqua on macOS). Elements that need a background color
        # (robot cards, mode badges, STOP ALL, status bar) stay tk.Label: aqua ignores colors on ttk widgets.
        self._setup_styles()

        # Header, visible from every tab: robot selection and swarm-wide emergency stop
        frame_header = tk.Frame(self.root, padx=10, pady=6)
        frame_header.pack(side=tk.TOP, fill=tk.X)
        # Cards wrap after 5 per row so a larger swarm does not push the window past the screen edge
        frame_cards = tk.Frame(frame_header)
        frame_cards.pack(side=tk.LEFT)
        self.robot_cards = {}
        for k, i in enumerate(self.robot_ids):
            self._build_robot_card(frame_cards, i, row=k // 5, column=k % 5)
        self._refresh_card_selection()
        # A Label rather than a Button: macOS ignores background colors on buttons
        btn_stop_all = tk.Label(frame_header, text="STOP ALL  (Space)", font=FONT_SECTION, bg="#c62828", fg="white",
                                padx=18, pady=8, cursor="hand2")
        btn_stop_all.pack(side=tk.RIGHT)
        btn_stop_all.bind("<Button-1>", lambda e: self._trigger_stop_all())
        self.root.bind_all("<space>", self._on_space_key)
        # Clicking anywhere outside a text field gives the keyboard back to the window, so Space stops again
        self.root.bind_all("<Button-1>", self._release_text_focus, add="+")

        # Status bar, packed before the notebook so it keeps its place when the window shrinks.
        # Right side: the helper programs started by main.py (simulator, virtual lidar, swarm node)
        status_bar = tk.Frame(self.root, relief=tk.SUNKEN, borderwidth=1)
        status_bar.pack(side=tk.BOTTOM, fill=tk.X)
        self.frame_helpers = tk.Frame(status_bar)
        self.frame_helpers.pack(side=tk.RIGHT, padx=(0, 10))
        self.helper_labels: Dict[str, tk.Label] = {}
        self.lbl_status = tk.Label(status_bar, text="Ready", font=FONT_TEXT, anchor="w", padx=10, pady=4)
        self.lbl_status.pack(side=tk.LEFT, fill=tk.X, expand=True)

        # Tab system creation
        self.notebook = ttk.Notebook(self.root)
        self.notebook.pack(expand=True, fill='both')

        # --- TAB 1: Main Dashboard ---
        self.tab_main = ttk.Frame(self.notebook)
        self.notebook.add(self.tab_main, text="Main Dashboard")

        # Robot panel and video side by side at the top, Swarm panel below on the left, sized to its content
        self.tab_main.grid_rowconfigure(0, weight=1)
        self.tab_main.grid_columnconfigure(0, weight=1)
        self.tab_main.grid_columnconfigure(1, weight=1)

        self.frame_robot = ttk.Labelframe(self.tab_main, text="Robot Nemo 1", style="Title.TLabelframe", padding=5)
        self.frame_robot.grid(row=0, column=0, sticky="nw", padx=10, pady=10)

        self.frame_vis = ttk.Labelframe(self.tab_main, text="Video & Targeting", style="Title.TLabelframe", padding=5)
        self.frame_vis.grid(row=0, column=1, sticky="nw", padx=(0, 10), pady=10)

        self.frame_comm = ttk.Labelframe(self.tab_main, text="Swarm", style="Title.TLabelframe", padding=5)
        self.frame_comm.grid(row=1, column=0, columnspan=2, sticky="w", padx=10, pady=(0, 10))

        self._build_comm_panel()
        self._build_robot_control_panel()
        self._build_visualization_panel()

        # --- TAB 2: Formation ---
        self.tab_extra = ttk.Frame(self.notebook)
        self.notebook.add(self.tab_extra, text="Formation")

        # Build panels in extra tab
        self._build_extra_panels()

        # --- TAB 3: Moving formation ---
        self.tab_moving = ttk.Frame(self.notebook)
        self.notebook.add(self.tab_moving, text="Moving Formation")
        self.moving_formation = MovingFormationPanel(self, self.tab_moving)

        # --- TAB 4: Fixed shape (click: the robots go to the shape centered there) ---
        self.tab_fixed = ttk.Frame(self.notebook)
        self.notebook.add(self.tab_fixed, text="Fixed Shape")
        self.fixed_shape = FixedShapePanel(self, self.tab_fixed)

        self.root.protocol("WM_DELETE_WINDOW", self._handle_close)

    def _build_robot_card(self, parent: tk.Widget, r_id: int, row: int, column: int):
        """A clickable card per robot: color, name, mode, camera and telemetry freshness."""
        # The outer frame's background is the border: it changes color when the robot is selected
        border = tk.Frame(parent, padx=2, pady=2, cursor="hand2")
        border.grid(row=row, column=column, padx=(0, 8), pady=2, sticky="w")
        card = tk.Frame(border, padx=8, pady=4)
        card.pack()

        top = tk.Frame(card)
        top.pack(side=tk.TOP, anchor="w")
        dot = tk.Canvas(top, width=14, height=14, highlightthickness=0)
        dot.create_oval(1, 1, 13, 13, fill=robot_color(r_id), outline="black")
        dot.pack(side=tk.LEFT, padx=(0, 5))
        tk.Label(top, text=f"Nemo {r_id}", font=FONT_LABEL).pack(side=tk.LEFT)
        mode = tk.Label(top, text="", font=FONT_LABEL, fg="white", padx=4, width=8)
        mode.pack(side=tk.LEFT, padx=(6, 0))

        bottom = tk.Frame(card)
        bottom.pack(side=tk.TOP, anchor="w")
        cam = tk.Label(bottom, text="", font=FONT_TEXT)
        cam.pack(side=tk.LEFT)
        data = tk.Label(bottom, text="", font=FONT_TEXT)
        data.pack(side=tk.LEFT, padx=(8, 0))

        self.robot_cards[r_id] = {"border": border, "mode": mode, "cam": cam, "data": data}
        for w in (border, card, top, dot, bottom, cam, data, mode) + tuple(top.winfo_children()):
            w.bind("<Button-1>", lambda e, i=r_id: self._select_robot(i))

    def _build_comm_panel(self):
        """Builds the MQTT connection area."""
        # MQTT Panel
        frame_mqtt = ttk.Labelframe(self.frame_comm, text="MQTT Connection", style="Section.TLabelframe", padding=5)
        frame_mqtt.pack(side=tk.LEFT, padx=10, pady=10)

        # Everything on one line so the panel stays short and the Connect button is never squeezed out
        self.val_ip = tk.StringVar(value="localhost")
        self.val_port = tk.StringVar(value="1883")
        ttk.Label(frame_mqtt, text="Broker IP:", font=FONT_TEXT).pack(side=tk.LEFT, padx=(5, 2), pady=4)
        ttk.Entry(frame_mqtt, textvariable=self.val_ip, width=16).pack(side=tk.LEFT)
        ttk.Label(frame_mqtt, text="Port:", font=FONT_TEXT).pack(side=tk.LEFT, padx=(10, 2))
        ttk.Entry(frame_mqtt, textvariable=self.val_port, width=6).pack(side=tk.LEFT)

        ttk.Button(frame_mqtt, text="Connect", command=self._trigger_connect).pack(side=tk.LEFT, padx=10)
        self.lbl_conn = ttk.Label(frame_mqtt, text="", font=FONT_LABEL, anchor="w", width=30)
        self.lbl_conn.pack(side=tk.LEFT, padx=(0, 5))

        # Lidar swarm behaviours, sent to the whole swarm. Disabled with real robots unless config.json
        # says their firmware knows state 5 ("swarm": {"real_robots": true}); older firmware would keep
        # its last motor command. Enabled by main.py through enable_swarm_mode().
        frame_lidar = ttk.Labelframe(self.frame_comm, text="Lidar swarm", style="Section.TLabelframe", padding=5)
        frame_lidar.pack(side=tk.LEFT, padx=10, pady=10)
        self.swarm_behaviour_var = tk.StringVar(value=SWARM_BEHAVIOURS[0])
        self.swarm_spacing_var = tk.StringVar(value="60")
        self.swarm_heading_var = tk.StringVar(value="0")
        self.btn_swarm = ttk.Button(frame_lidar, text="Go", width=4, command=self._trigger_swarm)
        self.swarm_widgets = [
            ttk.Combobox(frame_lidar, textvariable=self.swarm_behaviour_var, values=SWARM_BEHAVIOURS, state="readonly", width=10),
            ttk.Label(frame_lidar, text="Spacing (px):", font=FONT_TEXT),
            ttk.Spinbox(frame_lidar, from_=40, to=300, increment=5, textvariable=self.swarm_spacing_var, width=4),
            ttk.Label(frame_lidar, text="Heading (°):", font=FONT_TEXT),
            ttk.Spinbox(frame_lidar, from_=0, to=359, increment=15, wrap=True, textvariable=self.swarm_heading_var, width=4),
            self.btn_swarm,
        ]
        for w in self.swarm_widgets:
            w.pack(side=tk.LEFT, padx=(5, 2), pady=4)
            w.state(["disabled"])

    def _build_extra_panels(self):
        """Builds the Shape panels inside the Formation tab."""
        # Swarm Shape
        frame_swarm = ttk.Labelframe(self.tab_extra, text="Manual Shape (drag robots)", style="Section.TLabelframe", padding=5)
        frame_swarm.pack(side=tk.LEFT, anchor="nw", padx=20, pady=20)

        # Same dimensiosn as main canvas
        self.canvas_shape = tk.Canvas(frame_swarm, width=self.CANVAS_W, height=self.CANVAS_H, background='LightSkyBlue1',
                                      cursor="hand2", highlightthickness=0)
        self.canvas_shape.pack(side=tk.TOP)

        # Drag & Drop bindings
        self.canvas_shape.bind("<ButtonPress-1>", self._on_shape_press)
        self.canvas_shape.bind("<B1-Motion>", self._on_shape_drag)
        self.canvas_shape.bind("<ButtonRelease-1>", self._on_shape_release)

        # Live robot positions as hollow rings, created first so the draggable discs stay on top
        self.shape_live = self._create_live_markers(self.canvas_shape)

        self.shapes_ui = {}
        r = 12 # Radius

        for k, i in enumerate(self.robot_ids):
            # Initial positioning: spread evenly on one line
            x_offset = self.CANVAS_W * (2 * k + 1) / (2 * self.n_robots)
            y_offset = self.CANVAS_H // 2

            # Circle creation (oval)
            oval_id = self.canvas_shape.create_oval(
                x_offset - r, y_offset - r,
                x_offset + r, y_offset + r,
                fill=robot_color(i), outline="black"
            )
            # Number creation
            text_id = self.canvas_shape.create_text(
                x_offset, y_offset,
                text=str(i), font=FONT_LABEL, fill=robot_text_color(i)
            )

            # Store IDs
            self.shapes_ui[i] = {"oval": oval_id, "text": text_id}

        ttk.Label(frame_swarm, text="Rings show where the robots are now.", font=FONT_TEXT,
                  foreground="gray40").pack(side=tk.TOP, pady=(5, 0))
        ttk.Button(frame_swarm, text="Send Shape", command=self._send_swarm_shape).pack(side=tk.TOP, pady=10)

        # Shape Hungarian Panel
        frame_hungarian = ttk.Labelframe(self.tab_extra, text=f"Optimized Shape (click {self.n_robots} targets, right-click to move)",
                                         style="Section.TLabelframe", padding=5)
        frame_hungarian.pack(side=tk.LEFT, anchor="nw", padx=20, pady=20)

        self.canvas_hungarian = tk.Canvas(frame_hungarian, width=self.CANVAS_W, height=self.CANVAS_H, background='LightSkyBlue1',
                                          cursor="tcross", highlightthickness=0)
        self.canvas_hungarian.pack(side=tk.TOP)
        # Live robot positions, plus a dashed line to the assigned target once the shape is sent
        self.hungarian_live = self._create_live_markers(self.canvas_hungarian)

        # Bind left click to add targets and right click to move whole formation
        self.canvas_hungarian.bind("<Button-1>", self._on_hungarian_click)
        self.canvas_hungarian.bind("<Button-3>", self._on_hungarian_right_click)
        self.canvas_hungarian.bind("<Button-2>", self._on_hungarian_right_click)

        ttk.Label(frame_hungarian, text="Rings show where the robots are now; after sending, each line goes to the robot's target.",
                  font=FONT_TEXT, foreground="gray40", wraplength=self.CANVAS_W).pack(side=tk.TOP, pady=(5, 0))

        # Buttons container for Clear and Send
        frame_h_btns = ttk.Frame(frame_hungarian)
        frame_h_btns.pack(side=tk.TOP, pady=10)

        self.lbl_hungarian_count = ttk.Label(frame_h_btns, text="", font=FONT_LABEL, width=12)
        self.lbl_hungarian_count.pack(side=tk.LEFT, padx=5)
        ttk.Button(frame_h_btns, text="Clear Targets", command=self._clear_hungarian_targets).pack(side=tk.LEFT, padx=5)
        self.btn_send_hungarian = ttk.Button(frame_h_btns, text="Send Optimized Shape", command=self._send_hungarian_shape)
        self.btn_send_hungarian.pack(side=tk.LEFT, padx=5)
        self._update_hungarian_count()

    def _create_live_markers(self, canvas: tk.Canvas) -> Dict[int, Dict[str, int]]:
        """Hidden ring + number (+ line to a target) per robot, moved by _refresh_live_markers."""
        markers = {}
        for i in self.robot_ids:
            markers[i] = {
                "line": canvas.create_line(0, 0, 0, 0, fill=robot_color(i), width=2, dash=(6, 4), state=tk.HIDDEN),
                "ring": canvas.create_oval(0, 0, 0, 0, outline=robot_color(i), width=3, state=tk.HIDDEN),
                "label": canvas.create_text(0, 0, text=str(i), font=FONT_LABEL, fill="gray30", state=tk.HIDDEN),
            }
        return markers

    def _build_robot_control_panel(self):
        frame_ctrl = ttk.Labelframe(self.frame_robot, text="Robot Control", style="Section.TLabelframe", padding=5)
        frame_ctrl.pack(side=tk.LEFT, fill=tk.Y, padx=10)

        # Current control mode of the selected robot (some controls switch it implicitly)
        frame_mode = ttk.Frame(frame_ctrl)
        frame_mode.pack(side=tk.TOP, pady=(5, 0))
        ttk.Label(frame_mode, text="Mode:", font=FONT_LABEL).pack(side=tk.LEFT)
        self.lbl_mode = tk.Label(frame_mode, text="", font=FONT_LABEL, fg="white", padx=8, pady=2, width=11)
        self.lbl_mode.pack(side=tk.LEFT, padx=5)

        # Layout container for Compass (Left) and Level Slider (Right)
        frame_compass_level = ttk.Frame(frame_ctrl)
        frame_compass_level.pack(side=tk.TOP, pady=5, fill=tk.X)

        # Level slider: a classic tk.Scale, because aqua draws a vertical ttk.Scale running from 100 down to 0
        # with its thumb stuck at the top. Its own value display is off: the label underneath shows it.
        frame_level = ttk.Frame(frame_compass_level)
        frame_level.pack(side=tk.RIGHT, padx=10)
        ttk.Label(frame_level, text="Level value:", font=FONT_LABEL).pack(side=tk.TOP)
        self.level_var = tk.IntVar()
        self.scale_level = tk.Scale(frame_level, from_=100, to=0, resolution=1, orient=tk.VERTICAL, length=self.CIRC_SIZE,
                                    showvalue=0, highlightthickness=0, variable=self.level_var, command=self._on_level_change)
        self.scale_level.pack(side=tk.TOP, pady=(5, 0))
        self._make_slider_follow_mouse(self.scale_level)
        self.lbl_level_value = ttk.Label(frame_level, text="0", font=FONT_VALUE)
        self.lbl_level_value.pack(side=tk.TOP)

        # Compass (direction control)
        frame_compass = ttk.Frame(frame_compass_level)
        frame_compass.pack(side=tk.LEFT, padx=10)
        # Each mode's title is drawn in the mode's color and marked "▶" while that mode is active
        self.mode_titles = {}
        self._add_mode_title(frame_compass, ControlState.DIRECTION, "Direction control:")
        self.canvas_circ = tk.Canvas(frame_compass, width=self.CIRC_SIZE, height=self.CIRC_SIZE, bg="white", highlightthickness=0)
        self.canvas_circ.pack(pady=5)
        self.canvas_circ.create_oval(self.CIRC_CENTER - self.CIRC_RADIUS, self.CIRC_CENTER - self.CIRC_RADIUS,
                                     self.CIRC_CENTER + self.CIRC_RADIUS, self.CIRC_CENTER + self.CIRC_RADIUS, outline="black")
        self.needle = self.canvas_circ.create_line(self.CIRC_CENTER, self.CIRC_CENTER, self.CIRC_CENTER + self.CIRC_RADIUS, self.CIRC_CENTER, width=3, fill="red")
        self.needle_text = self.canvas_circ.create_text(self.CIRC_CENTER, self.CIRC_CENTER, text="0°", font=FONT_VALUE, fill="black")
        self.canvas_circ.bind("<B1-Motion>", self._on_circular_drag)
        self.canvas_circ.bind("<Button-1>", self._on_circular_drag)

        # Orientation
        self.rot_var = tk.DoubleVar()
        self._add_mode_title(frame_ctrl, ControlState.ORIENTATION, "Orientation control (°):")
        frame_rot = ttk.Frame(frame_ctrl)
        frame_rot.pack(side=tk.TOP)
        self.scale_rot = ttk.Scale(frame_rot, variable=self.rot_var, from_=0, to=360, orient=tk.HORIZONTAL,
                                   length=self.CIRC_SIZE, command=self._on_orientation_change)
        self.scale_rot.pack(side=tk.LEFT)
        self._make_slider_follow_mouse(self.scale_rot)
        self.lbl_rot_value = ttk.Label(frame_rot, text="0°", font=FONT_VALUE, width=5, anchor="e")
        self.lbl_rot_value.pack(side=tk.LEFT, padx=(5, 0))

        # Cap Control (desired_orientation)
        frame_cap = ttk.Frame(frame_ctrl)
        frame_cap.pack(side=tk.TOP, pady=10)
        ttk.Label(frame_cap, text="Cap control (°):", font=FONT_LABEL).pack(side=tk.LEFT, padx=(10, 0))
        self.cap_var = tk.StringVar(value="0")
        ttk.Spinbox(frame_cap, from_=0, to=360, increment=1, textvariable=self.cap_var, width=6).pack(side=tk.LEFT, padx=10)
        ttk.Button(frame_cap, text="OK", width=3, command=self._on_cap_change).pack(side=tk.LEFT)

        # Position mode has no widget here: it is driven by clicking on the video
        self._add_mode_title(frame_ctrl, ControlState.POSITION, "Position control: click on the video")

        # Stop and compass auto-calibration
        frame_actions = ttk.Frame(frame_ctrl)
        frame_actions.pack(side=tk.TOP, pady=(10, 0))
        ttk.Button(frame_actions, text="STOP", style="Stop.TButton", command=self._trigger_stop).pack(side=tk.LEFT, padx=5)
        ttk.Button(frame_actions, text="Calibrate compass", command=self._trigger_calibration).pack(side=tk.LEFT, padx=5)
        # Wrapped so a long calibration message cannot widen the panel either
        self.lbl_calib = ttk.Label(frame_ctrl, text="", font=FONT_TEXT, wraplength=self.CIRC_SIZE + 100, justify=tk.CENTER)
        self.lbl_calib.pack(pady=(0, 10))

        # Right column: telemetry, then PID tuning (collapsed by default)
        frame_pid_info = ttk.Frame(self.frame_robot)
        frame_pid_info.pack(side=tk.LEFT, padx=10, fill=tk.Y)

        # Telemetry: measured value next to the objective the robot is currently chasing
        frame_info = ttk.Labelframe(frame_pid_info, text="Telemetry", style="Section.TLabelframe", padding=5)
        frame_info.pack(side=tk.TOP, fill=tk.X)

        for col, title in ((1, "Measured"), (2, "Objective")):
            ttk.Label(frame_info, text=title, font=FONT_LABEL, foreground="gray40", anchor="e").grid(row=0, column=col, sticky="e", padx=(12, 0))
        self.info_values = {}
        self.info_setpoints = {}
        rows = [("compass", "Compass", "°"), ("dir", "Direction", "°"), ("pos", "Position", "px"),
                ("m1", "Motor M1", ""), ("m2", "Motor M2", ""), ("m3", "Motor M3", "")]
        for i, (key, name, unit) in enumerate(rows, start=1):
            ttk.Label(frame_info, text=name, font=FONT_TEXT, anchor="w").grid(row=i, column=0, sticky="w", padx=(8, 0))
            # Fixed width (fits "(1280, 720)") so changing values never resize the panel and shift the video
            value = ttk.Label(frame_info, text="—", font=FONT_VALUE, anchor="e", width=TELEMETRY_CHARS)
            value.grid(row=i, column=1, sticky="e", padx=(12, 0))
            setpoint = ttk.Label(frame_info, text="", font=FONT_VALUE, anchor="e", foreground="gray40", width=TELEMETRY_CHARS)
            setpoint.grid(row=i, column=2, sticky="e", padx=(12, 0))
            ttk.Label(frame_info, text=unit, font=FONT_TEXT, anchor="w", width=2).grid(row=i, column=3, sticky="w", padx=(2, 8))
            self.info_values[key] = value
            self.info_setpoints[key] = setpoint

        # When checked, PID, Level and safety values are sent to every robot
        self.apply_all_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(frame_pid_info, text="Apply settings to all robots", variable=self.apply_all_var,
                        style="Bold.TCheckbutton").pack(side=tk.TOP, anchor="w", pady=(10, 5))
        # Start of a session: the current compass value with motor 1 to the top of the video becomes the Cap
        # and the virtual lidar's reference (for every robot with "Apply settings to all robots")
        frame_up = ttk.Frame(frame_pid_info)
        frame_up.pack(side=tk.TOP, anchor="w", pady=(0, 8))
        ttk.Button(frame_up, text="Motor 1 up", command=self._trigger_motor1_up).pack(side=tk.LEFT)
        ttk.Label(frame_up, text="sets Cap + lidar reference", font=FONT_TEXT, foreground="gray40").pack(side=tk.LEFT, padx=6)

        # PID gains are rarely changed: hidden behind a clickable header
        self.lbl_pid_toggle = ttk.Label(frame_pid_info, text="", font=FONT_SECTION, cursor="hand2", anchor="w")
        self.lbl_pid_toggle.pack(side=tk.TOP, fill=tk.X)
        self.lbl_pid_toggle.bind("<Button-1>", lambda e: self._toggle_pid_panel())
        self.frame_pid = ttk.Frame(frame_pid_info, relief=tk.GROOVE, borderwidth=2, padding=5)
        self.pid_visible = False

        self.pid_vars = {}
        self._build_pid_row(self.frame_pid, "Orientation loop", ["Kp1", "Ki1", "Kd1"])
        self._build_pid_row(self.frame_pid, "Direction loop", ["Kp2", "Ki2", "Kd2"])
        self._build_pid_row(self.frame_pid, "Position loop", ["Kp3", "Kd3"])
        self._update_pid_toggle_label()

        # Firmware safety parameters, also collapsed: pick one in the list, type its value, OK
        self.lbl_safety_toggle = ttk.Label(frame_pid_info, text="", font=FONT_SECTION, cursor="hand2", anchor="w")
        self.lbl_safety_toggle.pack(side=tk.TOP, fill=tk.X, pady=(8, 0))
        self.lbl_safety_toggle.bind("<Button-1>", lambda e: self._toggle_safety_panel())
        self.frame_safety = ttk.Frame(frame_pid_info, relief=tk.GROOVE, borderwidth=2, padding=5)
        self.safety_visible = False
        self._build_safety_panel(self.frame_safety)
        self._update_safety_toggle_label()

    def _add_mode_title(self, parent: tk.Widget, mode: ControlState, text: str):
        label = ttk.Label(parent, text=text, font=FONT_LABEL, foreground=MODE_COLORS[mode])
        label.pack(side=tk.TOP)
        self.mode_titles[mode] = (label, text)

    def _make_slider_follow_mouse(self, scale):
        """A click in a slider's trough only moves one step (0 -> 1 -> 2...), for tk.Scale and ttk.Scale.
        Instead, clicking or dragging anywhere on the slider sets the value under the mouse."""
        def follow(event):
            # Same as the global click handler, which "break" below would otherwise skip
            self.root.focus_set()
            # Tcl's "get x y" converts a pixel position to a value (tk.Scale's Python get() takes no position)
            scale.set(float(scale.tk.call(str(scale), "get", event.x, event.y)))  # set() also runs the command
            return "break"
        scale.bind("<Button-1>", follow)
        scale.bind("<B1-Motion>", follow)

    def _toggle_pid_panel(self):
        self.pid_visible = not self.pid_visible
        if self.pid_visible:
            self.frame_pid.pack(side=tk.TOP, fill=tk.X, after=self.lbl_pid_toggle)
        else:
            self.frame_pid.pack_forget()
        self._update_pid_toggle_label()

    def _update_pid_toggle_label(self):
        arrow = "▾" if self.pid_visible else "▸"
        self.lbl_pid_toggle.config(text=f"{arrow} PID")

    def _build_pid_row(self, parent: tk.Widget, title: str, params: list):
        """Generates a PID settings row."""
        # OK sits next to the title: native buttons are wide and would push the window past the screen edge
        header = ttk.Frame(parent)
        header.pack(side=tk.TOP, fill=tk.X, pady=(8, 0))
        ttk.Label(header, text=title, font=FONT_LABEL).pack(side=tk.LEFT)
        ttk.Button(header, text="OK", width=3, command=lambda p=params: self._send_pids(p)).pack(side=tk.RIGHT)
        row = ttk.Frame(parent)
        row.pack(side=tk.TOP, anchor="w")
        for param in params:
            ttk.Label(row, text=param, font=FONT_TEXT).pack(side=tk.LEFT, padx=(2, 0))
            var = tk.StringVar(value="0")
            self.pid_vars[param] = var
            ttk.Spinbox(row, from_=0, to=1000, increment=0.01, textvariable=var, width=5, font=FONT_VALUE).pack(side=tk.LEFT)

    def _toggle_safety_panel(self):
        self.safety_visible = not self.safety_visible
        if self.safety_visible:
            self.frame_safety.pack(side=tk.TOP, fill=tk.X, after=self.lbl_safety_toggle)
        else:
            self.frame_safety.pack_forget()
        self._update_safety_toggle_label()

    def _update_safety_toggle_label(self):
        arrow = "▾" if self.safety_visible else "▸"
        self.lbl_safety_toggle.config(text=f"{arrow} Safety")

    def _build_safety_panel(self, parent: tk.Widget):
        """One dropdown for all the firmware safety parameters, then the value of the chosen one."""
        # "deadband - Deadband" -> "deadband": the topic stays visible, it is what mosquitto_pub would use
        self.safety_choices = {f"{p} - {label}": p for p, (label, *_rest) in SAFETY_PARAMS.items()}
        self.safety_choice_var = tk.StringVar(value=next(iter(self.safety_choices)))
        combo = ttk.Combobox(parent, textvariable=self.safety_choice_var, values=list(self.safety_choices),
                             state="readonly", width=26, font=FONT_TEXT)
        combo.pack(side=tk.TOP, fill=tk.X, pady=(4, 0))
        combo.bind("<<ComboboxSelected>>", lambda e: self._load_safety_value())

        row = ttk.Frame(parent)
        row.pack(side=tk.TOP, fill=tk.X, pady=(6, 0))
        self.safety_value_var = tk.StringVar()
        self.safety_spin = ttk.Spinbox(row, textvariable=self.safety_value_var, width=7, font=FONT_VALUE)
        self.safety_spin.pack(side=tk.LEFT)
        self.lbl_safety_unit = ttk.Label(row, text="", font=FONT_TEXT, width=3)
        self.lbl_safety_unit.pack(side=tk.LEFT, padx=(2, 0))
        ttk.Button(row, text="OK", width=3, command=self._send_safety).pack(side=tk.RIGHT)

        self.lbl_safety_hint = ttk.Label(parent, text="", font=FONT_TEXT, foreground="gray40")
        self.lbl_safety_hint.pack(side=tk.TOP, anchor="w", pady=(4, 0))
        self._load_safety_value()

    def _selected_safety_param(self) -> str:
        return self.safety_choices[self.safety_choice_var.get()]

    def _load_safety_value(self):
        """Shows the chosen parameter's last value sent to the selected robot, with its range and default."""
        p = self._selected_safety_param()
        _label, lo, hi, step, unit = SAFETY_PARAMS[p]
        self.safety_spin.config(from_=lo, to=hi, increment=step)
        self.lbl_safety_unit.config(text=unit)
        self.lbl_safety_hint.config(text=f"Range {lo:g}–{hi:g} · default {getattr(RobotState, p):g}")
        state = self.swarm_states.get(self.selected_robot_id.get())
        self.safety_value_var.set(f"{getattr(state, p, getattr(RobotState, p)):g}")

    def _send_safety(self):
        p = self._selected_safety_param()
        _label, lo, hi, _step, _unit = SAFETY_PARAMS[p]
        text = self.safety_value_var.get()
        try:
            val = float(text)
        except ValueError:
            self.show_status(f"Invalid value for {p}: '{text}'. Nothing was sent.", "error")
            return
        # The firmware would clamp silently: refuse here so what is shown is what the robot uses
        if not lo <= val <= hi:
            self.show_status(f"{p} must be between {lo:g} and {hi:g}. Nothing was sent.", "error")
            return
        r_ids = self._target_robot_ids()
        if self.on_command:
            for r_id in r_ids:
                self.on_command(r_id, p, val)
        target = "all robots" if len(r_ids) > 1 else f"Nemo {r_ids[0]}"
        self.show_status(f"{p}={val:g} sent to {target}.", "success")

    def _build_visualization_panel(self):
        """Builds the video display, which is also the targeting area (click = target)."""
        # Video canvas: same frame as the robot positions, so a click is a target on the video
        self.canvas_video = tk.Canvas(self.frame_vis, width=self.CANVAS_W, height=self.CANVAS_H, bg="black",
                                      cursor="tcross", highlightthickness=0)
        self.canvas_video.pack(pady=5)
        self.img_id = self.canvas_video.create_image(self.CANVAS_W//2, self.CANVAS_H//2, anchor=tk.CENTER)
        # Overlay per robot, created after the image so it is drawn on top of the video:
        # a dashed line to its target, the target cross, a halo when selected, and a numbered dot
        self.overlay = {}
        for i in self.robot_ids:
            color = robot_color(i)
            self.overlay[i] = {
                "line": self.canvas_video.create_line(0, 0, 0, 0, fill=color, width=2, dash=(6, 4)),
                "target": self.canvas_video.create_line(0, 0, 0, 0, fill=color, width=3),
                "target2": self.canvas_video.create_line(0, 0, 0, 0, fill=color, width=3),
                "halo": self.canvas_video.create_oval(0, 0, 0, 0, outline="white", width=2),
                "dot": self.canvas_video.create_oval(0, 0, 0, 0, fill=color, outline="black", width=1),
                "label": self.canvas_video.create_text(0, 0, text=str(i), font=FONT_LABEL, fill=robot_text_color(i)),
            }
            for item in self.overlay[i].values():
                self.canvas_video.itemconfig(item, state=tk.HIDDEN)
        self.canvas_video.bind("<Button-1>", self._on_video_click)
        frame_pic = ttk.Frame(self.frame_vis)
        frame_pic.pack()
        ttk.Button(frame_pic, text="Auto-record pictures", command=self._toggle_picture).pack(side=tk.LEFT)
        self.lbl_pic = ttk.Label(frame_pic, text="", font=FONT_LABEL, width=14)
        self.lbl_pic.pack(side=tk.LEFT, padx=5)
        self._update_picture_label()
        ttk.Button(frame_pic, text="Snapshot", command=self._take_snapshot).pack(side=tk.LEFT)

        # Trial videos (Videos/), each with a log of the swarm: real + sim side by side, sim only, camera only
        frame_vid = ttk.Frame(self.frame_vis)
        frame_vid.pack(pady=(5, 0))
        self.btn_video = {}
        for kind in ("swarm", "sim", "real"):
            self.btn_video[kind] = ttk.Button(frame_vid, text=self.VIDEO_LABELS[kind],
                                              command=lambda k=kind: self._toggle_video(k))
            self.btn_video[kind].pack(side=tk.LEFT, padx=2)
        frame_rec = ttk.Frame(self.frame_vis)
        frame_rec.pack(pady=(3, 0))
        self.lbl_video = ttk.Label(frame_rec, text="No video recording", font=FONT_LABEL, foreground="gray40")
        self.lbl_video.pack(side=tk.LEFT, padx=5)
        self.lidar_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(frame_rec, text="Lidar", variable=self.lidar_var, command=self._toggle_lidar).pack(side=tk.LEFT)
        self.formation_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(frame_rec, text="Formation", variable=self.formation_var,
                        command=self._toggle_formation).pack(side=tk.LEFT, padx=(5, 0))
        self.cnn_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(frame_rec, text="CNN vision", variable=self.cnn_var,
                        command=self._toggle_cnn).pack(side=tk.LEFT, padx=(5, 0))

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
            for r_id in self.robot_ids:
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

    def _trigger_motor1_up(self):
        """Start of a session: the robot (or every robot, with "Apply settings to all robots") is placed
        with its motor 1 to the top of the video. Its current compass value becomes, for this session,
        its Cap (it keeps that orientation) and its reference for the virtual lidar (heading on the video)."""
        now = time.time()
        done, missing = [], []
        for r_id in self._target_robot_ids():
            state = self.swarm_states.get(r_id)
            if state is None or now - state.last_telemetry > FRESH_S:
                missing.append(r_id)   # no fresh compass value: nothing would be right
                continue
            value = state.measured_orientation % 360
            self.compass_up[r_id] = value
            if self.on_command:
                self.on_command(r_id, "desired_orientation", value)
            if self.on_compass_up:
                self.on_compass_up(r_id, value)
            done.append(f"Nemo {r_id}: {value:.0f}°")
            if r_id == self.selected_robot_id.get():
                self.cap_var.set(f"{value:.0f}")
        if missing:
            names = ", ".join(f"Nemo {i}" for i in missing)
            self.show_status(f"Motor 1 up: no fresh compass value for {names}, not set." +
                             (f" Set: {', '.join(done)}." if done else ""), "error")
        else:
            self.show_status(f"Motor 1 up set (Cap and lidar reference): {', '.join(done)}.", "success")

    def enable_swarm_mode(self):
        """Called in simulation: the simulated robots run the lidar swarm controller (state 5)."""
        for w in self.swarm_widgets:
            w.state(["!disabled"])
            if isinstance(w, ttk.Combobox):
                w.state(["readonly"])

    def _trigger_swarm(self):
        """Sends the swarm behaviour, spacing (camera px) and flock heading (°, same frame as the compass),
        then puts every robot in lidar swarm mode. Clicking again with new values updates robots already in swarm mode.
        Speed comes from the Level slider, heading hold from the Cap and the orientation PID."""
        try:
            spacing = float(self.swarm_spacing_var.get())
            heading = float(self.swarm_heading_var.get()) % 360
            if not 10 <= spacing <= 1000:
                raise ValueError
        except ValueError:
            self.show_status("Swarm spacing must be a number of px (10-1000) and heading a number of degrees.", "error")
            return
        behaviour = SWARM_BEHAVIOURS.index(self.swarm_behaviour_var.get())
        r_ids = list(self.robot_ids)
        if self.on_command:
            for r_id in r_ids:
                self.on_command(r_id, "swarm_behaviour", float(behaviour))
                self.on_command(r_id, "swarm_spacing", spacing)
                self.on_command(r_id, "swarm_heading", heading)
                self.on_command(r_id, "state", float(ControlState.SWARM.value))
        who = "all robots" if len(r_ids) > 1 else f"Nemo {r_ids[0]}"
        unset = [i for i in r_ids if i not in self.compass_up]
        if self.require_compass_up and unset:
            names = ", ".join(f"Nemo {i}" for i in unset)
            self.show_status(f"Swarm sent, but {names} will not move: no 'Motor 1 up' reference this session.", "warning")
            return
        # The robots only move if swarm_node.py runs: it turns their scans into commands
        self.show_status(f"Swarm '{self.swarm_behaviour_var.get()}' sent to {who} (needs swarm_node.py, and virtual_lidar.py without lidar).")

    def _target_robot_ids(self) -> list:
        """Robots that PID / Level settings apply to: all of them, or only the selected one."""
        if self.apply_all_var.get():
            return list(self.robot_ids)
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
        # ttk.Scale reports fractional values: work in whole degrees and only send when the value changes
        deg = int(round(float(val)))
        self.lbl_rot_value.config(text=f"{deg}°")
        if deg == self._last_rot_sent:
            return
        self._last_rot_sent = deg
        r_id = self.selected_robot_id.get()
        if self.on_command:
            self.on_command(r_id, "desired_rotation", float(deg))
            self.on_command(r_id, "state", float(ControlState.ORIENTATION.value))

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
        # Same as the orientation slider: whole values, sent only when they change
        level = int(round(float(val)))
        self._show_level(level)
        if level == self._last_level_sent:
            return
        self._last_level_sent = level
        if self.on_command:
            for r_id in self._target_robot_ids():
                self.on_command(r_id, "level", float(level))

    def _show_level(self, level: int):
        self.level_var.set(level)
        self.lbl_level_value.config(text=str(level))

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
        # The target is drawn by the overlay from the robot's desired position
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
        for i in self.robot_ids:
            coords = self.canvas_shape.coords(self.shapes_ui[i]["oval"])
            if coords:
                
                cx = ((coords[0] + coords[2]) / 2.0) 
                cy = ((coords[1] + coords[3]) / 2.0) 
                
                self.on_command(i, "desired_x_pos", float(cx))
                self.on_command(i, "desired_y_pos", float(cy))
                self.on_command(i, "state", float(ControlState.POSITION.value))
        self.show_status("Manual shape sent to all robots.", "success")

    def _on_hungarian_click(self, event):
        """Adds a generic target point on the Hungarian canvas (one per robot at most)."""
        if len(self.hungarian_targets) < self.n_robots:
            x, y = event.x, event.y
            self.hungarian_targets.append((x, y))

            # A black cross marks a target until a robot is assigned to it
            self.hungarian_marks.append({
                "l1": self.canvas_hungarian.create_line(0, 0, 0, 0, width=3),
                "l2": self.canvas_hungarian.create_line(0, 0, 0, 0, width=3),
                "label": self.canvas_hungarian.create_text(0, 0, font=FONT_LABEL, fill="black", anchor="w"),
            })
            # The targets changed: the previous assignment no longer applies
            self.hungarian_assignment = {}
            self._redraw_hungarian_marks()
            self._update_hungarian_count()
        else:
            self.show_status(f"{self.n_robots} targets already placed: right-click to move the formation, or Clear Targets.", "warning")

    def _update_hungarian_count(self):
        """Shows how many targets are placed; sending needs exactly one target per robot."""
        n = len(self.hungarian_targets)
        complete = n == self.n_robots
        self.lbl_hungarian_count.config(text=f"{n}/{self.n_robots} targets", foreground="#2e7d32" if complete else "black")
        self.btn_send_hungarian.config(state=tk.NORMAL if complete else tk.DISABLED)

    def _on_hungarian_right_click(self, event):
        """Translates the entire formation to a new center and sends it automatically."""
        if len(self.hungarian_targets) != self.n_robots:
            self.show_status(f"Place {self.n_robots} targets before moving the formation ({len(self.hungarian_targets)}/{self.n_robots}).", "error")
            return

        # 1. Calculate the current barycenter (center) of the formation
        center_x = sum(t[0] for t in self.hungarian_targets) / self.n_robots
        center_y = sum(t[1] for t in self.hungarian_targets) / self.n_robots

        # 2. Calculate the offset between the right-click and the old center
        dx = event.x - center_x
        dy = event.y - center_y

        # 3. Apply the offset to all targets
        self.hungarian_targets = [(x + dx, y + dy) for x, y in self.hungarian_targets]

        # 4. Automatically send the updated shape to the robots (this also redraws the crosses)
        self.hungarian_assignment = {}
        self._redraw_hungarian_marks()
        self._send_hungarian_shape()

    def _redraw_hungarian_marks(self):
        """Places the target crosses; once assigned, each takes its robot's color and number."""
        robot_of = {t: r_id for r_id, t in self.hungarian_assignment.items()}
        r = 7
        for i, ((x, y), mark) in enumerate(zip(self.hungarian_targets, self.hungarian_marks)):
            r_id = robot_of.get(i)
            color = robot_color(r_id) if r_id else "black"
            self.canvas_hungarian.coords(mark["l1"], x - r, y - r, x + r, y + r)
            self.canvas_hungarian.coords(mark["l2"], x - r, y + r, x + r, y - r)
            self.canvas_hungarian.itemconfig(mark["l1"], fill=color)
            self.canvas_hungarian.itemconfig(mark["l2"], fill=color)
            self.canvas_hungarian.coords(mark["label"], x + r + 3, y - r - 3)
            self.canvas_hungarian.itemconfig(mark["label"], text=f"Nemo {r_id}" if r_id else "")

    def _clear_hungarian_targets(self):
        """Clears all placed targets from the canvas and memory."""
        self.hungarian_targets.clear()
        for mark in self.hungarian_marks:
            for item in mark.values():
                self.canvas_hungarian.delete(item)
        self.hungarian_marks.clear()
        self.hungarian_assignment = {}
        self._update_hungarian_count()

    def _send_hungarian_shape(self):
        """Scales the coordinates and sends them to the orchestrator."""
        if len(self.hungarian_targets) != self.n_robots:
            self.show_status(f"Place exactly {self.n_robots} targets before sending ({len(self.hungarian_targets)}/{self.n_robots}).", "error")
            return

        if not self.on_optimized_shape_request:
            return

        # Send the list of (x, y) targets to main.py, which answers with the robot -> target assignment
        assignment = self.on_optimized_shape_request(self.hungarian_targets)
        if assignment is None:
            self.show_status("Optimized shape not sent: robot / target count mismatch (see log).", "error")
            return
        self.hungarian_assignment = dict(assignment)
        self._redraw_hungarian_marks()
        self.show_status("Optimized shape sent to all robots: each target is labelled with its robot.", "success")

    def _select_robot(self, r_id: int):
        self.selected_robot_id.set(r_id)
        self._on_robot_switch()

    def _refresh_card_selection(self):
        selected = self.selected_robot_id.get()
        for r_id, card in self.robot_cards.items():
            card["border"].config(bg="#1565c0" if r_id == selected else "gray80")

    def _on_robot_switch(self):
        """Updates the panel title when changing the robot."""
        r_id = self.selected_robot_id.get()
        self.frame_robot.config(text=f"Robot Nemo {r_id}")
        self._refresh_card_selection()
        self._last_rot_sent = None
        
        if r_id in self.swarm_states:
            state = self.swarm_states[r_id]
            if hasattr(state, 'level'):
                self._show_level(int(round(state.level)))
                self._last_level_sent = None  # a new robot: the next move must be sent
            if hasattr(state, 'desired_orientation'):
                self.cap_var.set(str(state.desired_orientation))
        self._load_pid_values()
        self._load_safety_value()

    def _load_pid_values(self):
        """Fills the PID fields with the gains stored for the selected robot."""
        state = self.swarm_states.get(self.selected_robot_id.get())
        if state is None:
            return
        for param, var in self.pid_vars.items():
            var.set(f"{getattr(state, param, 0.0):g}")

    VIDEO_LABELS = {"swarm": "Record real+sim video", "sim": "Record sim video", "real": "Record real video"}
    VIDEO_NAMES = {"swarm": "real+sim", "sim": "sim", "real": "real"}

    def _toggle_video(self, kind: str):
        want = not self.video_on[kind]
        ok = self.on_video_toggle(kind, want) if self.on_video_toggle else False
        if want and not ok:
            self.show_status("Video recording could not start (see the terminal).", "error")
            return
        self.video_on[kind] = want
        name = self.VIDEO_NAMES[kind]
        self.btn_video[kind].config(text=f"Stop {name} video" if want else self.VIDEO_LABELS[kind])
        active = [self.VIDEO_NAMES[k] for k, on in self.video_on.items() if on]
        self.lbl_video.config(text="● Recording: " + ", ".join(active) if active else "No video recording",
                              foreground="#c62828" if active else "gray40")

    def show_video_saved(self, summary: dict):
        """Called by main.py when a recording is closed."""
        log = f" and log {summary['log']}" if summary.get("log") else ""
        self.show_status(f"Video saved: {summary['video']} ({summary['duration_s']} s){log}.", "success")

    def _toggle_cnn(self):
        if self.on_cnn_toggle:
            self.on_cnn_toggle(self.cnn_var.get())

    def _toggle_formation(self):
        if self.on_formation_toggle:
            self.on_formation_toggle(self.formation_var.get())

    def _toggle_lidar(self):
        if self.on_lidar_toggle:
            self.on_lidar_toggle(self.lidar_var.get())

    def _toggle_picture(self):
        self.pic_on = not self.pic_on
        self._update_picture_label()
        if self.on_picture_toggle:
            self.on_picture_toggle(self.pic_on)
        self.show_status("Picture recording started." if self.pic_on else "Picture recording stopped.")

    def _update_picture_label(self):
        if self.pic_on:
            self.lbl_pic.config(text="● Recording", foreground="#c62828")
        else:
            self.lbl_pic.config(text="Not recording", foreground="gray40")

    def _take_snapshot(self):
        """Saves a single picture."""
        if self.on_snapshot_request:
            self.on_snapshot_request()
        self.show_status("Snapshot requested.")

    def set_helpers(self, names: list):
        """Shows one indicator per helper program in the status bar."""
        for name in names:
            label = tk.Label(self.frame_helpers, text=f"● {name}", font=FONT_TEXT, fg="gray50", padx=6)
            label.pack(side=tk.LEFT)
            self.helper_labels[name] = label

    def update_helpers(self, status: dict):
        """status: name -> None while running, else its exit code. Green running, red stopped."""
        for name, code in status.items():
            label = self.helper_labels.get(name)
            if label is not None:
                label.config(fg="#2e7d32" if code is None else "#c62828",
                             text=f"● {name}" if code is None else f"● {name} (stopped)")

    def set_formation_area(self, pool, walls, margin: float, params=None):
        """Pool, walls and margin used to check a moving formation (from main.py), and its default speed."""
        self.moving_formation.set_area(pool, walls, margin)
        self.fixed_shape.set_area(pool, walls, margin)
        if params is not None:
            self.moving_formation.speed_var.set(f"{params.v_max:g}")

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

    def set_position_source(self, name: str):
        """Name of the position source shown on the robot cards ("cam" by default, "sim" in simulation)."""
        self.position_source = name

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
        self.lbl_conn.config(text=text, foreground=color)
        # Only announce real transitions, not the initial state
        if self._shown_connected is not None:
            if self.connected:
                self.show_status(f"Connected to MQTT broker {self.broker_label}.", "success")
            else:
                self.show_status(f"MQTT connection to {self.broker_label} lost or failed.", "error")
        self._shown_connected = self.connected

    def _refresh_mode_badge(self, state: ControlState):
        self.lbl_mode.config(text=state.name, bg=MODE_COLORS.get(state, "#616161"))
        for mode, (label, text) in self.mode_titles.items():
            label.config(text=f"▶ {text}" if mode == state else text)

    @staticmethod
    def _age_text(timestamp: float, now: float) -> Tuple[str, str]:
        """Text and color describing how old a timestamp is."""
        if timestamp <= 0:
            return "never", "gray50"
        age = now - timestamp
        if age < FRESH_S:
            return "live", "#2e7d32"
        return f"{age:.0f} s ago", "#e65100" if age < STALE_S else "#c62828"

    def _refresh_cards(self, now: float):
        for r_id, card in self.robot_cards.items():
            state = self.swarm_states.get(r_id)
            if state is None:
                continue
            card["mode"].config(text=state.state.name, bg=MODE_COLORS.get(state.state, "#616161"))
            text, color = self._age_text(state.last_detection, now)
            card["cam"].config(text=f"{self.position_source}: {text}", fg=color)
            text, color = self._age_text(state.last_telemetry, now)
            card["data"].config(text=f"data: {text}", fg=color)

    @staticmethod
    def _is_seen(state: Optional[RobotState], now: float) -> bool:
        """True if the robot has a recent camera position."""
        # Without timestamps (e.g. no camera wired in), fall back to "has a position"
        return state is not None and state.x_pos >= 0 and state.y_pos >= 0 and \
            (state.last_detection == 0 or now - state.last_detection < STALE_S)

    def _refresh_live_markers(self, canvas: tk.Canvas, markers: Dict[int, Dict[str, int]], now: float,
                              line_to: Dict[int, Tuple[float, float]]):
        """Moves the live position rings on a Formation canvas; line_to draws a line from a robot to a point."""
        r = 14
        for r_id, items in markers.items():
            state = self.swarm_states.get(r_id)
            seen = self._is_seen(state, now)
            if seen:
                x, y = state.x_pos, state.y_pos
                canvas.coords(items["ring"], x - r, y - r, x + r, y + r)
                canvas.coords(items["label"], x, y - r - 8)
                if r_id in line_to:
                    canvas.coords(items["line"], x, y, *line_to[r_id])
            visible = tk.NORMAL if seen else tk.HIDDEN
            canvas.itemconfig(items["ring"], state=visible)
            canvas.itemconfig(items["label"], state=visible)
            canvas.itemconfig(items["line"], state=tk.NORMAL if seen and r_id in line_to else tk.HIDDEN)

    def _refresh_overlay(self, now: float):
        """Moves each robot's dot, halo, target and line on the video."""
        selected = self.selected_robot_id.get()
        r, rt = 9, 8  # dot radius, target cross half-size
        for r_id, items in self.overlay.items():
            state = self.swarm_states.get(r_id)
            seen = self._is_seen(state, now)
            has_target = state is not None and state.state == ControlState.POSITION and \
                state.desired_x_pos >= 0 and state.desired_y_pos >= 0

            def show(item, visible):
                self.canvas_video.itemconfig(items[item], state=tk.NORMAL if visible else tk.HIDDEN)

            if seen:
                x, y = state.x_pos, state.y_pos
                self.canvas_video.coords(items["dot"], x - r, y - r, x + r, y + r)
                self.canvas_video.coords(items["label"], x, y)
                self.canvas_video.coords(items["halo"], x - r - 5, y - r - 5, x + r + 5, y + r + 5)
            show("dot", seen)
            show("label", seen)
            show("halo", seen and r_id == selected)

            if has_target:
                tx, ty = state.desired_x_pos, state.desired_y_pos
                self.canvas_video.coords(items["target"], tx - rt, ty - rt, tx + rt, ty + rt)
                self.canvas_video.coords(items["target2"], tx - rt, ty + rt, tx + rt, ty - rt)
                if seen:
                    self.canvas_video.coords(items["line"], state.x_pos, state.y_pos, tx, ty)
            show("target", has_target)
            show("target2", has_target)
            show("line", has_target and seen)

    def _refresh_telemetry(self, state: RobotState):
        self.info_values["m1"].config(text=f"{state.M1:.1f}")
        self.info_values["m2"].config(text=f"{state.M2:.1f}")
        self.info_values["m3"].config(text=f"{state.M3:.1f}")
        self.info_values["compass"].config(text=f"{state.measured_orientation:.1f}")
        # The firmware publishes computed_direction in radians (math convention, like the direction dial)
        self.info_values["dir"].config(text=f"{math.degrees(state.computed_direction) % 360:.1f}")
        # (-1, -1) means the robot is not detected by the camera
        if state.x_pos < 0 or state.y_pos < 0:
            self.info_values["pos"].config(text="—")
        else:
            self.info_values["pos"].config(text=f"({int(state.x_pos)}, {int(state.y_pos)})")

        # Setpoints the firmware actually uses in each mode
        mode = state.state
        if mode == ControlState.ORIENTATION:
            compass_sp = f"{state.desired_rotation:.1f}"
        elif mode in (ControlState.DIRECTION, ControlState.POSITION):
            compass_sp = f"{state.desired_orientation:.1f}"
        else:
            compass_sp = ""
        self.info_setpoints["compass"].config(text=compass_sp)
        self.info_setpoints["dir"].config(text=f"{state.desired_direction:.1f}" if mode == ControlState.DIRECTION else "")
        if mode == ControlState.POSITION and state.desired_x_pos >= 0:
            self.info_setpoints["pos"].config(text=f"({int(state.desired_x_pos)}, {int(state.desired_y_pos)})")
        else:
            self.info_setpoints["pos"].config(text="")

    def update_video_frame(self, rgb_frame: np.ndarray):
        """Shows a camera frame right away (Tk thread). Called for every new camera frame (about
        30 per second): displaying one costs about 1 ms. It used to wait for the 100 ms refresh loop
        of the cards, so the video was shown at 10 frames per second at most."""
        self.photo = ImageTk.PhotoImage(image=Image.fromarray(rgb_frame))
        self.canvas_video.itemconfig(self.img_id, image=self.photo)

    def _start_refresh_loop(self):
        self._refresh_connection_labels()

        now = time.time()
        self._refresh_cards(now)
        self._refresh_overlay(now)
        self._refresh_live_markers(self.canvas_shape, self.shape_live, now, {})
        assigned_targets = {r_id: self.hungarian_targets[t] for r_id, t in self.hungarian_assignment.items()
                            if t < len(self.hungarian_targets)}
        self._refresh_live_markers(self.canvas_hungarian, self.hungarian_live, now, assigned_targets)
        try:
            self.moving_formation.refresh(now)
        except Exception as e:   # a drawing error must not stop the refresh loop (robot cards, video)
            self.show_status(f"Moving formation display: {e}", "error")
        try:
            self.fixed_shape.refresh(now)
        except Exception as e:
            self.show_status(f"Fixed shape display: {e}", "error")

        r_id = self.selected_robot_id.get()
        if r_id in self.swarm_states:
            state = self.swarm_states[r_id]
            self._refresh_mode_badge(state.state)
            self._refresh_telemetry(state)
            if state.calib_status:
                self.lbl_calib.config(text=state.calib_status)
            elif state.state == ControlState.CALIBRATE:
                self.lbl_calib.config(text=f"Calibrating... {state.calib_progress:.0f}%")
            else:
                self.lbl_calib.config(text="")
            
        self.root.after(100, self._start_refresh_loop)