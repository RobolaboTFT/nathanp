"""Moving formation tab of the dashboard: choose a shape, click where it goes, Go / Stop, watch it.

Display and input only. The run itself is in core/formation_runner.py, reached through the dashboard
callbacks set by main.py:
  ui.on_formation_start(shape, spacing, end, start, orientation_deg, v_max) -> list of problems ([] = started)
  ui.on_formation_stop()
  ui.on_formation_lenient(bool)   "Assembly lenient" box, also during a run
  ui.formation_view() -> dict (FormationRunner.view)
The canvas uses the video frame (camera px), like the other target canvases.
"""
import math
import time
import tkinter as tk
from tkinter import ttk
from typing import Optional, Tuple

from core.formation import TEMPLATE_NAMES, check_path, make_template, place_template

FONT_LABEL = ("Helvetica", 13, "bold")
FONT_TEXT = ("Helvetica", 13)
GHOST = "gray25"
PATH = "gray40"


class MovingFormationPanel:
    def __init__(self, ui, parent: tk.Widget):
        self.ui = ui
        self.pool = (0, 0, ui.CANVAS_W, ui.CANVAS_H)
        self.walls = []
        self.margin = 30.0
        self.start_point: Optional[Tuple[float, float]] = None   # None: the robots' centroid
        self.end_point: Optional[Tuple[float, float]] = None
        self._was_running = False
        self._build(parent)

    # ---------- building ----------

    def _build(self, parent):
        frame = ttk.Labelframe(parent, text="Moving formation (click: end point, right-click: start point)",
                               style="Section.TLabelframe", padding=5)
        frame.pack(side=tk.LEFT, anchor="nw", padx=20, pady=20)
        self.canvas = tk.Canvas(frame, width=self.ui.CANVAS_W, height=self.ui.CANVAS_H,
                                background="LightSkyBlue1", cursor="tcross", highlightthickness=0)
        self.canvas.pack(side=tk.TOP)
        self.canvas.bind("<Button-1>", self._on_click)
        self.canvas.bind("<Button-2>", self._on_right_click)
        self.canvas.bind("<Button-3>", self._on_right_click)
        self.live = self.ui._create_live_markers(self.canvas)
        ttk.Label(frame, text="Rings: robots now. Gray outlines: the shape at the start and at the end "
                              "(during a run: where it is now, each robot's line goes to its place).",
                  font=FONT_TEXT, foreground="gray40", wraplength=self.ui.CANVAS_W).pack(side=tk.TOP, pady=(5, 0))

        side = ttk.Frame(parent)
        side.pack(side=tk.LEFT, anchor="nw", padx=(0, 20), pady=20)
        grid = ttk.Frame(side)
        grid.pack(side=tk.TOP, anchor="w")

        def row(k, text, widget):
            ttk.Label(grid, text=text, font=FONT_LABEL).grid(row=k, column=0, sticky="w", pady=3)
            widget.grid(row=k, column=1, sticky="w", padx=(8, 0), pady=3)

        self.shape_var = tk.StringVar(value="triangle")
        row(0, "Shape", ttk.Combobox(grid, textvariable=self.shape_var, values=TEMPLATE_NAMES,
                                     state="readonly", width=10))
        self.spacing_var = tk.StringVar(value="60")
        row(1, "Spacing (px)", ttk.Spinbox(grid, from_=20, to=300, increment=5, textvariable=self.spacing_var, width=6))
        self.speed_var = tk.StringVar(value="6")
        row(2, "Speed (px/s)", ttk.Spinbox(grid, from_=1, to=60, increment=1, textvariable=self.speed_var, width=6))
        self.face_var = tk.BooleanVar(value=True)
        self.angle_var = tk.StringVar(value="0")
        face = ttk.Frame(grid)
        ttk.Checkbutton(face, text="face the travel, or", variable=self.face_var).pack(side=tk.LEFT)
        ttk.Spinbox(face, from_=-180, to=180, increment=15, textvariable=self.angle_var, width=5).pack(side=tk.LEFT, padx=4)
        ttk.Label(face, text="°", font=FONT_TEXT).pack(side=tk.LEFT)
        row(3, "Orientation", face)
        self.lenient_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(side, text="Assembly lenient", variable=self.lenient_var,
                        command=self._toggle_lenient).pack(side=tk.TOP, anchor="w", pady=(6, 0))
        ttk.Label(side, text="Assembly: error smoothed over 2 s, and 25 px is enough after 45 s\n"
                             "(instead of every robot within 15 px for 3 s in a row).",
                  font=FONT_TEXT, foreground="gray40", justify=tk.LEFT).pack(side=tk.TOP, anchor="w")

        btns = ttk.Frame(side)
        btns.pack(side=tk.TOP, anchor="w", pady=10)
        ttk.Button(btns, text="Clear points", command=self._clear).pack(side=tk.LEFT, padx=(0, 5))
        self.btn_go = ttk.Button(btns, text="Go", command=self._go)
        self.btn_go.pack(side=tk.LEFT, padx=5)
        ttk.Button(btns, text="Stop", style="Stop.TButton", command=self._stop).pack(side=tk.LEFT, padx=5)

        self.lbl_check = ttk.Label(side, text="", font=FONT_TEXT, wraplength=320, justify=tk.LEFT)
        self.lbl_check.pack(side=tk.TOP, anchor="w", pady=(0, 10))
        self.lbl_state = ttk.Label(side, text="", font=("TkFixedFont", 13), justify=tk.LEFT)
        self.lbl_state.pack(side=tk.TOP, anchor="w")

    def set_area(self, pool, walls, margin):
        """Pool and walls (x0, y0, x1, y1) and the room kept around each robot, as main.py checks them."""
        self.pool, self.walls, self.margin = tuple(pool), [tuple(w) for w in walls], margin
        self.canvas.delete("area")
        x0, y0, x1, y1 = self.pool
        self.canvas.create_rectangle(x0, y0, x1, y1, outline="gray20", width=2, tags="area")
        for w in self.walls:
            self.canvas.create_rectangle(*w, fill="gray50", outline="", tags="area")
        self.canvas.tag_lower("area")

    # ---------- input ----------

    def _running(self) -> bool:
        return bool(self.ui.formation_view and self.ui.formation_view().get("running"))

    def _on_click(self, event):
        if self._running():
            self.ui.show_status("Formation running: Stop it before choosing new points.", "warning")
            return
        self.end_point = (float(event.x), float(event.y))

    def _on_right_click(self, event):
        if self._running():
            self.ui.show_status("Formation running: Stop it before choosing new points.", "warning")
            return
        self.start_point = (float(event.x), float(event.y))

    def _clear(self):
        self.start_point = self.end_point = None

    def _settings(self):
        """(shape, spacing, v_max, orientation or None) or None with a message if a value is wrong."""
        try:
            spacing, v_max = float(self.spacing_var.get()), float(self.speed_var.get())
            orientation = None if self.face_var.get() else float(self.angle_var.get())
        except ValueError:
            self.ui.show_status("Spacing, speed and orientation must be numbers.", "error")
            return None
        if spacing <= 0 or v_max <= 0:
            self.ui.show_status("Spacing and speed must be positive.", "error")
            return None
        return self.shape_var.get(), spacing, v_max, orientation

    def _go(self):
        if self.end_point is None:
            self.ui.show_status("Click the end point on the pool first.", "error")
            return
        settings = self._settings()
        if settings is None or self.ui.on_formation_start is None:
            return
        shape, spacing, v_max, orientation = settings
        problems = self.ui.on_formation_start(shape, spacing, self.end_point, self.start_point, orientation, v_max)
        if problems:
            self.ui.show_status("Formation not started: " + "; ".join(problems), "error")
        else:
            self.ui.show_status(f"Formation '{shape}' started: assembling, then moving.", "success")

    def _toggle_lenient(self):
        if self.ui.on_formation_lenient:
            self.ui.on_formation_lenient(self.lenient_var.get())

    def _stop(self):
        if self.ui.on_formation_stop:
            self.ui.on_formation_stop()

    # ---------- display (every 100 ms, from the dashboard refresh loop) ----------

    def _seen_positions(self, now):
        return {r: (s.x_pos, s.y_pos) for r, s in self.ui.swarm_states.items() if self.ui._is_seen(s, now)}

    def _ghost(self, places, color=GHOST, dash=(4, 3), labels=None):
        r = max(8.0, self.margin - 10.0)
        for k, (x, y) in enumerate(places):
            self.canvas.create_oval(x - r, y - r, x + r, y + r, outline=color, width=2, dash=dash, tags="ghost")
            if labels:
                self.canvas.create_text(x, y, text=labels[k], font=FONT_LABEL, fill=color, tags="ghost")

    def _path(self, a, b):
        self.canvas.create_line(*a, *b, fill=PATH, width=2, dash=(8, 4), arrow=tk.LAST, tags="ghost")
        self.canvas.create_text(a[0], a[1], text="A", font=FONT_LABEL, fill=PATH, tags="ghost")
        self.canvas.create_text(b[0], b[1], text="B", font=FONT_LABEL, fill=PATH, tags="ghost")

    def refresh(self, now: Optional[float] = None):
        now = time.time() if now is None else now
        view = self.ui.formation_view() if self.ui.formation_view else {"running": False}
        self.canvas.delete("ghost")
        if view.get("running"):
            self._show_run(view)
            self.ui._refresh_live_markers(self.canvas, self.live, now, view.get("targets", {}))
        else:
            if self._was_running and view.get("stop_reason"):
                self.ui.show_status(f"Formation ended: {view['stop_reason']}.", "warning")
            self._show_preview(now)
            self.ui._refresh_live_markers(self.canvas, self.live, now, {})
        self._was_running = bool(view.get("running"))
        self.canvas.tag_raise("ghost")

    def _show_run(self, view):
        self._path(view["start"], view["end"])
        cx, cy = view["center"]
        ids = sorted(view["offsets"])
        self._ghost([(cx + view["offsets"][r][0], cy + view["offsets"][r][1]) for r in ids],
                    color="black", dash=(), labels=[str(r) for r in ids])
        err = view["error"]
        lines = [f"Phase     {view['phase']}",
                 f"Progress  {100 * view['progress']:.0f} %",
                 f"Speed     {view['speed']:.1f} px/s",
                 f"Shape err {'-' if math.isinf(err) else f'{err:.0f} px'}",
                 f"Assembly  {'lenient' if view.get('lenient') else 'strict'}"]
        if view.get("missing"):
            lines.append("Lost      " + ", ".join(f"Nemo{r}" for r in view["missing"]))
        self.lbl_state.config(text="\n".join(lines))
        self.lbl_check.config(text=f"Running with {len(ids)} robots.", foreground="#2e7d32")
        self.btn_go.state(["disabled"])

    def _show_preview(self, now):
        self.lbl_state.config(text="")
        seen = self._seen_positions(now)
        n = len(seen)
        start = self.start_point
        if start is None and seen:
            start = (sum(p[0] for p in seen.values()) / n, sum(p[1] for p in seen.values()) / n)
        if self.end_point is None or start is None:
            msg = "No robot detected." if not seen else "Click the end point (B)."
            self.lbl_check.config(text=msg, foreground="gray30")
            self.btn_go.state(["disabled"])
            return
        try:
            spacing = float(self.spacing_var.get())
            if self.face_var.get():
                dx, dy = self.end_point[0] - start[0], self.end_point[1] - start[1]
                orientation = math.degrees(math.atan2(-dy, dx)) if math.hypot(dx, dy) > 1e-9 else 0.0
            else:
                orientation = float(self.angle_var.get())
            template = make_template(self.shape_var.get(), max(n, 1), spacing)
        except ValueError:
            self.lbl_check.config(text="Spacing and orientation must be numbers.", foreground="#c62828")
            self.btn_go.state(["disabled"])
            return
        self._path(start, self.end_point)
        self._ghost(place_template(template, start, orientation))
        self._ghost(place_template(template, self.end_point, orientation))
        problems = check_path(template, start, self.end_point, orientation, self.pool, self.walls, self.margin)
        if not seen:
            self.lbl_check.config(text="No robot detected.", foreground="gray30")
            self.btn_go.state(["disabled"])
        elif problems:
            shown = problems[:4] + ([f"... and {len(problems) - 4} more"] if len(problems) > 4 else [])
            self.lbl_check.config(text="\n".join(shown), foreground="#c62828")
            self.btn_go.state(["disabled"])
        else:
            self.lbl_check.config(text=f"Path OK for {n} robots.", foreground="#2e7d32")
            self.btn_go.state(["!disabled"])
