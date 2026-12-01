"""Desktop controls for ROS dataset and bag playback.

Tk is imported lazily so headless ROS launches can fall back to terminal
controls without making the player module fail at import time.
"""

import queue
import threading
from pathlib import Path


_BACKGROUND = "#0b1220"
_PANEL = "#111c2e"
_PANEL_ALT = "#17243a"
_TEXT = "#e8eef7"
_MUTED = "#8fa3bf"
_ACCENT = "#45d1a3"
_ACCENT_DARK = "#173d37"
_DANGER = "#ff6b7a"


def _format_time(seconds):
    tenths = int(max(0.0, float(seconds)) * 10.0 + 0.5)
    hours, remainder = divmod(tenths, 36_000)
    minutes, remainder = divmod(remainder, 600)
    seconds = remainder / 10.0
    if hours:
        return "{:d}:{:02d}:{:04.1f}".format(hours, minutes, seconds)
    return "{:02d}:{:04.1f}".format(minutes, seconds)


class PlaybackDashboard:
    """Small responsive dashboard for a playback controller."""

    def __init__(
        self,
        controller=None,
        source_path=None,
        select_source=None,
        controller_factory=None,
        shutdown_requested=None,
    ):
        import tkinter as tk
        from tkinter import messagebox, ttk

        self.tk = tk
        self.ttk = ttk
        self.messagebox = messagebox
        self.controller = controller
        self.source_path = Path(source_path) if source_path else None
        self.select_source = select_source
        self.controller_factory = controller_factory
        self.shutdown_requested = shutdown_requested
        self._actions = queue.Queue()
        self._finished_actions = queue.Queue()
        self._pending_actions = set()
        self._closed = False
        self._rendered = {}
        self.root = tk.Tk()
        self.root.title("AutoDataloader Player")
        self.root.geometry("700x430")
        self.root.configure(bg=_BACKGROUND)
        self.root.protocol("WM_DELETE_WINDOW", self._close)
        self.root.bind("<space>", lambda _event: self._toggle_playback())
        self.root.bind("<Escape>", lambda _event: self._stop())

        self._configure_styles()
        self.status_var = tk.StringVar(value="READY")
        self.source_name_var = tk.StringVar(
            value=self.source_path.name if self.source_path else "No folder selected"
        )
        self.source_var = tk.StringVar(
            value=str(self.source_path) if self.source_path else "Choose a converted sequence or ROS 2 bag."
        )
        self.detail_var = tk.StringVar(value="Select a folder to begin")
        self.time_var = tk.StringVar(value="00:00.0 / 00:00.0")
        self.event_var = tk.StringVar(value="0 / 0 events")
        self.rate_var = tk.StringVar(value="1.0x")
        self.loop_var = tk.BooleanVar(value=False)
        self.play_text = tk.StringVar(value="▶  Play")
        self._last_error = ""
        self._build()
        self._set_controls_enabled(self.controller is not None)
        self.root.update_idletasks()
        requested_width = max(620, self.root.winfo_reqwidth())
        requested_height = max(390, self.root.winfo_reqheight())
        self.root.minsize(requested_width, requested_height)
        self.root.geometry("{}x{}".format(max(700, requested_width), requested_height))
        self._action_thread = threading.Thread(target=self._action_worker, daemon=True)
        self._action_thread.start()

    def _configure_styles(self):
        style = self.ttk.Style(self.root)
        self.style = style
        try:
            style.theme_use("clam")
        except self.tk.TclError:
            pass
        style.configure("Root.TFrame", background=_BACKGROUND)
        style.configure("Card.TFrame", background=_PANEL)
        style.configure("Alt.TFrame", background=_PANEL_ALT)
        style.configure(
            "Title.TLabel",
            background=_BACKGROUND,
            foreground=_TEXT,
            font=("Sans", 19, "bold"),
        )
        style.configure(
            "Subtitle.TLabel",
            background=_BACKGROUND,
            foreground=_MUTED,
            font=("Sans", 10),
        )
        style.configure(
            "CardTitle.TLabel",
            background=_PANEL,
            foreground=_TEXT,
            font=("Sans", 11, "bold"),
        )
        style.configure(
            "Body.TLabel",
            background=_PANEL,
            foreground=_MUTED,
            font=("Sans", 10),
        )
        style.configure(
            "Metric.TLabel",
            background=_PANEL,
            foreground=_TEXT,
            font=("Sans", 12, "bold"),
        )
        style.configure(
            "Status.TLabel",
            background=_ACCENT_DARK,
            foreground=_ACCENT,
            padding=(12, 6),
            font=("Sans", 9, "bold"),
        )
        style.configure(
            "Primary.TButton",
            background=_ACCENT,
            foreground="#07130f",
            borderwidth=0,
            padding=(22, 10),
            font=("Sans", 12, "bold"),
        )
        style.map(
            "Primary.TButton",
            background=[("active", "#68dfba"), ("pressed", "#37b98f")],
        )
        style.configure(
            "Secondary.TButton",
            background=_PANEL_ALT,
            foreground=_TEXT,
            borderwidth=0,
            padding=(16, 10),
            font=("Sans", 10, "bold"),
        )
        style.map("Secondary.TButton", background=[("active", "#223653")])
        style.configure(
            "Player.Horizontal.TProgressbar",
            troughcolor="#213047",
            background=_ACCENT,
            bordercolor="#213047",
            lightcolor=_ACCENT,
            darkcolor=_ACCENT,
            thickness=12,
        )
        style.configure(
            "Player.TCombobox",
            fieldbackground=_PANEL_ALT,
            background=_PANEL_ALT,
            foreground=_TEXT,
            arrowcolor=_TEXT,
            padding=8,
        )
        style.map(
            "Player.TCombobox",
            fieldbackground=[("readonly", _PANEL_ALT)],
            background=[("readonly", _PANEL_ALT)],
            foreground=[("readonly", _TEXT)],
            selectbackground=[("readonly", _PANEL_ALT)],
            selectforeground=[("readonly", _TEXT)],
        )
        style.configure(
            "Player.TCheckbutton",
            background=_PANEL,
            foreground=_TEXT,
            font=("Sans", 10),
        )
        style.map(
            "Player.TCheckbutton",
            background=[("active", _PANEL)],
            foreground=[("active", _TEXT)],
        )

    def _build(self):
        outer = self.ttk.Frame(self.root, style="Root.TFrame", padding=18)
        outer.pack(fill="both", expand=True)

        header = self.ttk.Frame(outer, style="Root.TFrame")
        header.pack(fill="x", pady=(0, 12))
        titles = self.ttk.Frame(header, style="Root.TFrame")
        titles.pack(side="left", fill="x", expand=True)
        self.ttk.Label(
            titles, text="AutoDataloader", style="Title.TLabel"
        ).pack(anchor="w")
        self.ttk.Label(
            titles,
            text="ROS playback control center",
            style="Subtitle.TLabel",
        ).pack(anchor="w", pady=(2, 0))
        self.status_label = self.ttk.Label(
            header, textvariable=self.status_var, style="Status.TLabel"
        )
        self.status_label.pack(side="right")

        source = self.ttk.Frame(outer, style="Card.TFrame", padding=14)
        source.pack(fill="x", pady=(0, 10))
        source_text = self.ttk.Frame(source, style="Card.TFrame")
        source_text.pack(side="left", fill="x", expand=True)
        self.ttk.Label(
            source_text,
            textvariable=self.source_name_var,
            style="CardTitle.TLabel",
        ).pack(anchor="w")
        self.ttk.Label(
            source_text,
            textvariable=self.source_var,
            style="Body.TLabel",
            wraplength=520,
        ).pack(anchor="w", pady=(5, 0))
        self.browse_button = self.ttk.Button(
            source,
            text="Choose folder",
            command=self._browse,
            style="Secondary.TButton",
        )
        self.browse_button.pack(side="right", padx=(12, 0))

        progress_card = self.ttk.Frame(outer, style="Card.TFrame", padding=14)
        progress_card.pack(fill="x", pady=(0, 10))
        info = self.ttk.Frame(progress_card, style="Card.TFrame")
        info.pack(fill="x", pady=(0, 10))
        self.ttk.Label(
            info, textvariable=self.detail_var, style="CardTitle.TLabel"
        ).pack(side="left")
        self.ttk.Label(
            info, textvariable=self.time_var, style="Metric.TLabel"
        ).pack(side="right")
        self.progress = self.ttk.Progressbar(
            progress_card,
            mode="determinate",
            maximum=100.0,
            style="Player.Horizontal.TProgressbar",
        )
        self.progress.pack(fill="x")
        self.ttk.Label(
            progress_card, textvariable=self.event_var, style="Body.TLabel"
        ).pack(anchor="e", pady=(8, 0))

        controls = self.ttk.Frame(outer, style="Card.TFrame", padding=14)
        controls.pack(fill="x")
        button_row = self.ttk.Frame(controls, style="Card.TFrame")
        button_row.pack(fill="x", pady=(0, 12))
        self.play_button = self.ttk.Button(
            button_row,
            textvariable=self.play_text,
            command=self._toggle_playback,
            style="Primary.TButton",
        )
        self.play_button.pack(side="left")
        self.stop_button = self.ttk.Button(
            button_row,
            text="■  Stop",
            command=self._stop,
            style="Secondary.TButton",
        )
        self.stop_button.pack(side="left", padx=(10, 0))

        options = self.ttk.Frame(controls, style="Card.TFrame")
        options.pack(fill="x")
        self.ttk.Label(options, text="Playback speed", style="Body.TLabel").pack(
            side="left"
        )
        self.rate_combo = self.ttk.Combobox(
            options,
            textvariable=self.rate_var,
            values=("0.25x", "0.5x", "0.75x", "1.0x", "1.5x", "2.0x", "4.0x"),
            state="readonly",
            width=8,
            style="Player.TCombobox",
        )
        self.rate_combo.pack(side="left", padx=(12, 24))
        self.rate_combo.bind("<<ComboboxSelected>>", self._set_rate)
        self.loop_check = self.ttk.Checkbutton(
            options,
            text="Loop",
            variable=self.loop_var,
            command=self._set_loop,
            style="Player.TCheckbutton",
        )
        self.loop_check.pack(side="left")

        self.ttk.Label(
            options,
            text="Space: play/pause    Esc: stop",
            style="Body.TLabel",
        ).pack(side="right")

    def _set_controls_enabled(self, enabled):
        self.play_button.configure(
            state="normal"
            if enabled and "toggle" not in self._pending_actions
            else "disabled"
        )
        self.stop_button.configure(
            state="normal"
            if enabled and "stop" not in self._pending_actions
            else "disabled"
        )
        self.loop_check.configure(
            state="normal"
            if enabled and "set_loop" not in self._pending_actions
            else "disabled"
        )
        self.rate_combo.configure(
            state="readonly"
            if enabled and "set_rate" not in self._pending_actions
            else "disabled"
        )

    def _browse(self):
        if self.select_source is None or self.controller_factory is None:
            return
        if self.controller is not None:
            try:
                state = self.controller.snapshot().get("state", "ready")
            except Exception as exc:
                self.messagebox.showerror(
                    "Playback error", str(exc), parent=self.root
                )
                return
            if state in ("playing", "paused", "stopping"):
                self.messagebox.showinfo(
                    "Stop playback",
                    "Stop the current playback before choosing another folder.",
                    parent=self.root,
                )
                return
        try:
            selected = self.select_source()
        except Exception as exc:
            self.messagebox.showerror(
                "Cannot select folder", str(exc), parent=self.root
            )
            return
        if selected is None:
            return
        try:
            controller = self.controller_factory(selected)
        except Exception as exc:
            self.messagebox.showerror("Cannot open folder", str(exc), parent=self.root)
            return
        self.controller = controller
        self.source_path = Path(selected.path)
        self.source_name_var.set(self.source_path.name)
        self.source_var.set(str(self.source_path))
        self._last_error = ""
        self._rendered.clear()
        self._set_controls_enabled(True)

    def _action_worker(self):
        while True:
            action = self._actions.get()
            if action is None:
                return
            controller, method_name, args = action
            if self._closed or controller is not self.controller:
                self._finished_actions.put(method_name)
                continue
            try:
                getattr(controller, method_name)(*args)
            except Exception as exc:
                controller.report_error(str(exc), fatal=False)
            finally:
                self._finished_actions.put(method_name)

    def _invoke(self, method_name, *args):
        if (
            self.controller is None
            or self._closed
            or method_name in self._pending_actions
        ):
            return
        self._pending_actions.add(method_name)
        self._set_controls_enabled(True)
        self._actions.put((self.controller, method_name, args))

    def _toggle_playback(self):
        self._invoke("toggle")

    def _stop(self):
        self._invoke("stop")

    def _set_rate(self, _event=None):
        value = float(self.rate_var.get().rstrip("x"))
        self._invoke("set_rate", value)

    def _set_loop(self):
        self._invoke("set_loop", self.loop_var.get())

    def _snapshot(self):
        if self.controller is None:
            return {
                "state": "select folder",
                "progress": 0.0,
                "current_time": 0.0,
                "duration": 0.0,
                "current_event": 0,
                "total_events": 0,
                "rate": 1.0,
                "loop": False,
                "detail": "Select a folder to begin",
                "error": "",
            }
        return self.controller.snapshot()

    def _poll(self):
        if self.shutdown_requested is not None and self.shutdown_requested():
            self._close()
            return

        actions_finished = False
        while True:
            try:
                method_name = self._finished_actions.get_nowait()
            except queue.Empty:
                break
            self._pending_actions.discard(method_name)
            actions_finished = True
        if actions_finished:
            self._set_controls_enabled(self.controller is not None)

        try:
            snapshot = self._snapshot()
        except Exception as exc:
            snapshot = {
                "state": "error",
                "progress": 0.0,
                "current_time": 0.0,
                "duration": 0.0,
                "current_event": 0,
                "total_events": 0,
                "rate": 1.0,
                "loop": False,
                "detail": "Playback status unavailable",
                "error": str(exc),
            }
        state = snapshot.get("state", "ready")
        if self._rendered.get("state") != state:
            self.status_var.set(state.upper())
            if state in ("error", "incomplete"):
                status_background, status_foreground = "#48202b", _DANGER
            elif state in ("playing", "completed"):
                status_background, status_foreground = _ACCENT_DARK, _ACCENT
            else:
                status_background, status_foreground = _PANEL_ALT, _MUTED
            self.style.configure(
                "Status.TLabel",
                background=status_background,
                foreground=status_foreground,
            )
            self.play_text.set("Ⅱ  Pause" if state == "playing" else "▶  Play")
            self._rendered["state"] = state
        progress = snapshot.get("progress")
        if progress is None:
            if state == "playing" and str(self.progress["mode"]) != "indeterminate":
                self.progress.configure(mode="indeterminate")
                self.progress.start(12)
            elif state != "playing":
                self.progress.stop()
        else:
            if str(self.progress["mode"]) != "determinate":
                self.progress.stop()
                self.progress.configure(mode="determinate")
            progress = float(progress)
            if self._rendered.get("progress") != progress:
                self.progress["value"] = progress
                self._rendered["progress"] = progress

        current = snapshot.get("current_time", 0.0)
        duration = snapshot.get("duration", 0.0)
        rendered_time = "{} / {}".format(_format_time(current), _format_time(duration))
        if self._rendered.get("time") != rendered_time:
            self.time_var.set(rendered_time)
            self._rendered["time"] = rendered_time
        current_event = int(snapshot.get("current_event", 0))
        total_events = int(snapshot.get("total_events", 0))
        rendered_events = "{:,} / {:,} events".format(current_event, total_events)
        if self._rendered.get("events") != rendered_events:
            self.event_var.set(rendered_events)
            self._rendered["events"] = rendered_events
        detail = snapshot.get("detail") or state.capitalize()
        if self._rendered.get("detail") != detail:
            self.detail_var.set(detail)
            self._rendered["detail"] = detail

        rate = float(snapshot.get("rate", 1.0))
        rendered_rate = "{}x".format("{:.2f}".format(rate).rstrip("0").rstrip("."))
        if (
            self.root.focus_get() is not self.rate_combo
            and self._rendered.get("rate") != rendered_rate
        ):
            self.rate_var.set(rendered_rate)
            self._rendered["rate"] = rendered_rate
        loop = bool(snapshot.get("loop", False))
        if self._rendered.get("loop") != loop:
            self.loop_var.set(loop)
            self._rendered["loop"] = loop

        error = snapshot.get("error", "")
        if error and error != self._last_error:
            self._last_error = error
            self.messagebox.showerror("Playback error", error, parent=self.root)
        if not self._closed and self.root.winfo_exists():
            self.root.after(200, self._poll)

    def _close(self):
        if self._closed:
            return
        self._closed = True
        self._set_controls_enabled(False)
        self.browse_button.configure(state="disabled")
        self.status_var.set("CLOSING")
        self._actions.put(None)
        if self.controller is None:
            self.root.destroy()
            return

        thread = threading.Thread(target=self.controller.close, daemon=True)
        thread.start()

        def finish_close():
            if thread.is_alive():
                self.root.after(50, finish_close)
            else:
                self.root.destroy()

        finish_close()

    def run(self):
        self.root.after(50, self._poll)
        self.root.mainloop()


def run_playback_dashboard(
    controller=None,
    source_path=None,
    select_source=None,
    controller_factory=None,
    shutdown_requested=None,
):
    """Open the dashboard and block until its window closes."""
    PlaybackDashboard(
        controller=controller,
        source_path=source_path,
        select_source=select_source,
        controller_factory=controller_factory,
        shutdown_requested=shutdown_requested,
    ).run()


__all__ = ["PlaybackDashboard", "run_playback_dashboard"]
