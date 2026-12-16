"""Fixed shape tab of the dashboard: choose a shape and a spacing, click on the pool, and the robots go
straight to the shape centered on the click (Hungarian assignment, POSITION mode).

Display and input only. The targets are computed and sent by main.py, reached through the dashboard
callback:
  ui.on_shape_place(shape, spacing, center, orientation_deg) -> (problems, {robot_id: (x, y)})
    problems == [] means sent.
The canvas uses the video frame (camera px), like the other target canvases.
"""
import time
import tkinter as tk
from tkinter import ttk
from typing import Dict, Optional, Tuple

from core.formation import TEMPLATE_NAMES, check_path, make_template, place_template

FONT_LABEL = ("Helvetica", 13, "bold")
FONT_TEXT = ("Helvetica", 13)
GHOST = "gray40"
BAD = "#c62828"


class FixedShapePanel:
    def __init__(self, ui, parent: tk.Widget):
        self.ui = ui
        self.pool = (0, 0, ui.CANVAS_W, ui.CANVAS_H)
        self.walls = []
        self.margin = 30.0
        self.center: Optional[Tuple[float, float]] = None      # last shape sent
        self.targets: Dict[int, Tuple[float, float]] = {}      # robot_id -> its place, last shape sent
        self.hover: Optional[Tuple[float, float]] = None       # mouse on the canvas: preview there
        self._build(parent)

    # ---------- building ----------

    def _build(self, parent):
        frame = ttk.Labelframe(parent, text="Fixed shape (click: the robots go to the shape centered there)",
                               style="Section.TLabelframe", padding=5)
        frame.pack(side=tk.LEFT, anchor="nw", padx=20, pady=20)
        self.canvas = tk.Canvas(frame, width=self.ui.CANVAS_W, height=self.ui.CANVAS_H,
                                background="LightSkyBlue1", cursor="tcross", highlightthickness=0)
        self.canvas.pack(side=tk.TOP)
        self.canvas.bind("<Button-1>", self._on_click)
        self.canvas.bind("<Motion>", self._on_motion)
        self.canvas.bind("<Leave>", lambda e: setattr(self, "hover", None))
        self.live = self.ui._create_live_markers(self.canvas)
        ttk.Label(frame, text="Rings: robots now. Dashed outlines under the mouse: where the shape would go "
                              "(red: too close to the edge or a wall). Black: the shape sent, each robot's "
                              "line goes to its place.",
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
        self.angle_var = tk.StringVar(value="0")
        face = ttk.Frame(grid)
        ttk.Spinbox(face, from_=-180, to=180, increment=15, textvariable=self.angle_var, width=5).pack(side=tk.LEFT)
        ttk.Label(face, text="°  (0 = pointing right)", font=FONT_TEXT).pack(side=tk.LEFT, padx=4)
        row(2, "Orientation", face)

        btns = ttk.Frame(side)
        btns.pack(side=tk.TOP, anchor="w", pady=10)
        self.btn_again = ttk.Button(btns, text="Send again here", command=self._send_again)
        self.btn_again.pack(side=tk.LEFT, padx=(0, 5))
        self.btn_again.state(["disabled"])
        ttk.Label(side, text="Stop the robots with STOP ALL (Space).", font=FONT_TEXT,
                  foreground="gray40").pack(side=tk.TOP, anchor="w")
        self.lbl_state = ttk.Label(side, text="", font=FONT_TEXT, wraplength=320, justify=tk.LEFT)
        self.lbl_state.pack(side=tk.TOP, anchor="w", pady=(10, 0))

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

    def _settings(self):
        """(shape, spacing, orientation) or None with a message if a value is wrong."""
        try:
            spacing, orientation = float(self.spacing_var.get()), float(self.angle_var.get())
        except ValueError:
            self.ui.show_status("Spacing and orientation must be numbers.", "error")
            return None
        if spacing <= 0:
            self.ui.show_status("Spacing must be positive.", "error")
            return None
        return self.shape_var.get(), spacing, orientation

    def _on_motion(self, event):
        self.hover = (float(event.x), float(event.y))

    def _on_click(self, event):
        self._place((float(event.x), float(event.y)))

    def _send_again(self):
        """Same place, with the shape, spacing and orientation now chosen."""
        if self.center is not None:
            self._place(self.center)

    def _place(self, center):
        settings = self._settings()
        if settings is None or self.ui.on_shape_place is None:
            return
        shape, spacing, orientation = settings
        problems, targets = self.ui.on_shape_place(shape, spacing, center, orientation)
        if problems:
            self.ui.show_status("Shape not sent: " + "; ".join(problems[:3]), "error")
            return
        self.center, self.targets = center, dict(targets)
        self.btn_again.state(["!disabled"])
        self.ui.show_status(f"'{shape}' sent to {len(targets)} robots at ({center[0]:.0f}, {center[1]:.0f}).",
                            "success")

    # ---------- display (every 100 ms, from the dashboard refresh loop) ----------

    def _seen_count(self, now):
        return sum(1 for s in self.ui.swarm_states.values() if self.ui._is_seen(s, now))

    def _ghost(self, places, color, dash, labels=None):
        r = max(8.0, self.margin - 10.0)
        for k, (x, y) in enumerate(places):
            self.canvas.create_oval(x - r, y - r, x + r, y + r, outline=color, width=2, dash=dash, tags="ghost")
            if labels:
                self.canvas.create_text(x, y, text=labels[k], font=FONT_LABEL, fill=color, tags="ghost")

    def refresh(self, now: Optional[float] = None):
        now = time.time() if now is None else now
        self.canvas.delete("ghost")
        # Shape sent: black outlines, one per robot, with its number
        if self.targets:
            ids = sorted(self.targets)
            self._ghost([self.targets[r] for r in ids], "black", (), [str(r) for r in ids])
            self.canvas.create_text(*self.center, text="+", font=FONT_LABEL, fill="black", tags="ghost")
        # Preview under the mouse, for the robots detected now
        n = self._seen_count(now)
        if self.hover is not None and n > 0:
            try:
                shape, spacing, orientation = self.shape_var.get(), float(self.spacing_var.get()), \
                    float(self.angle_var.get())
                template = make_template(shape, n, spacing)
            except ValueError:
                template = None
            if template is not None:
                bad = check_path(template, self.hover, self.hover, orientation, self.pool, self.walls, self.margin)
                self._ghost(place_template(template, self.hover, orientation), BAD if bad else GHOST, (4, 3))
        self.lbl_state.config(text=("No robot detected." if n == 0 else
                                    f"{n} robots detected." + (f"\nLast shape: {len(self.targets)} robots."
                                                                if self.targets else "")))
        self.ui._refresh_live_markers(self.canvas, self.live, now, self.targets)
        self.canvas.tag_raise("ghost")
