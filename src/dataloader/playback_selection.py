"""Folder discovery and desktop selection for dataset playback."""

import os
import shutil
import subprocess
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class PlaybackInput:
    """One playable converted sequence or ROS 2 bag."""

    kind: str
    path: Path


def build_ros2_bag_play_command(
    bag_dir,
    play_rate=1.0,
    loop=False,
    start_paused=False,
):
    """Build a shell-safe ``ros2 bag play`` command for one bag directory."""
    bag_dir = Path(bag_dir).expanduser().resolve()
    if not (bag_dir / "metadata.yaml").is_file():
        raise FileNotFoundError(
            "ROS 2 bag metadata.yaml not found under {}".format(bag_dir)
        )
    play_rate = float(play_rate)
    if play_rate <= 0:
        raise ValueError("play_rate must be greater than zero")
    command = ["ros2", "bag", "play", str(bag_dir), "--rate", str(play_rate)]
    if loop:
        command.append("--loop")
    if start_paused:
        command.append("--start-paused")
    return command


def _classify_directory(path):
    has_manifest = (path / "manifest.yaml").is_file()
    has_bag_metadata = (path / "metadata.yaml").is_file()
    if has_manifest and has_bag_metadata:
        raise ValueError(
            "selected folder contains both manifest.yaml and metadata.yaml: {}".format(
                path
            )
        )
    if has_manifest:
        return PlaybackInput("converted", path.resolve())
    if has_bag_metadata:
        return PlaybackInput("ros2_bag", path.resolve())
    return None


def discover_playback_inputs(folder, max_depth=3):
    """Find converted sequences and ROS 2 bags without entering their payloads."""
    root = Path(folder).expanduser().resolve()
    if not root.is_dir():
        raise FileNotFoundError("playback folder not found: {}".format(root))

    direct = _classify_directory(root)
    if direct is not None:
        return [direct]

    discovered = []
    queue = [(root, 0)]
    while queue:
        parent, depth = queue.pop(0)
        if depth >= max_depth:
            continue
        try:
            children = sorted(
                (child for child in parent.iterdir() if child.is_dir()),
                key=lambda child: child.name.lower(),
            )
        except OSError:
            continue
        for child in children:
            if child.name.startswith("."):
                continue
            candidate = _classify_directory(child)
            if candidate is not None:
                discovered.append(candidate)
            else:
                queue.append((child, depth + 1))
    return discovered


def _initial_directory(value):
    if value:
        candidate = Path(value).expanduser()
        if candidate.is_dir():
            return str(candidate.resolve())
    return str(Path.home())


def _choose_folder_tk(initial_directory):
    import tkinter as tk
    from tkinter import filedialog

    root = tk.Tk()
    root.withdraw()
    root.attributes("-topmost", True)
    try:
        selected = filedialog.askdirectory(
            parent=root,
            initialdir=_initial_directory(initial_directory),
            mustexist=True,
            title="Select a converted sequence or ROS 2 bag",
        )
    finally:
        root.destroy()
    return Path(selected) if selected else None


def _choose_folder_zenity(initial_directory):
    zenity = shutil.which("zenity")
    if zenity is None:
        return None
    command = [
        zenity,
        "--file-selection",
        "--directory",
        "--title=Select a converted sequence or ROS 2 bag",
    ]
    initial = _initial_directory(initial_directory)
    command.append("--filename={}/".format(initial.rstrip("/")))
    result = subprocess.run(command, capture_output=True, text=True)
    if result.returncode != 0:
        return None
    selected = result.stdout.strip()
    return Path(selected) if selected else None


def choose_playback_folder(initial_directory=""):
    """Open a native folder chooser, falling back from Tk to Zenity."""
    configured = os.environ.get("DATALOADER_PLAYBACK_PATH", "")
    if configured:
        return Path(configured).expanduser()
    try:
        return _choose_folder_tk(initial_directory)
    except Exception:
        return _choose_folder_zenity(initial_directory)


def _choose_input_tk(candidates):
    import tkinter as tk
    from tkinter import ttk

    selected = []
    root = tk.Tk()
    root.title("AutoDataloader — Select data")
    root.geometry("780x420")
    root.minsize(560, 280)
    root.attributes("-topmost", True)
    root.configure(bg="#0b1220")

    style = ttk.Style(root)
    try:
        style.theme_use("clam")
    except tk.TclError:
        pass
    style.configure("Picker.TFrame", background="#0b1220")
    style.configure(
        "PickerTitle.TLabel",
        background="#0b1220",
        foreground="#e8eef7",
        font=("Sans", 17, "bold"),
    )
    style.configure(
        "PickerBody.TLabel",
        background="#0b1220",
        foreground="#8fa3bf",
        font=("Sans", 10),
    )
    style.configure(
        "PickerPrimary.TButton",
        background="#45d1a3",
        foreground="#07130f",
        borderwidth=0,
        padding=(18, 9),
        font=("Sans", 10, "bold"),
    )
    style.map("PickerPrimary.TButton", background=[("active", "#68dfba")])
    style.configure(
        "PickerSecondary.TButton",
        background="#17243a",
        foreground="#e8eef7",
        borderwidth=0,
        padding=(18, 9),
    )

    frame = ttk.Frame(root, padding=22, style="Picker.TFrame")
    frame.pack(fill="both", expand=True)
    ttk.Label(
        frame,
        text="Choose a recording",
        style="PickerTitle.TLabel",
    ).pack(anchor="w")
    ttk.Label(
        frame,
        text="Multiple playable folders were found in the selected directory.",
        style="PickerBody.TLabel",
    ).pack(anchor="w", pady=(3, 14))

    listbox = tk.Listbox(
        frame,
        activestyle="none",
        exportselection=False,
        bg="#111c2e",
        fg="#dce7f5",
        selectbackground="#245b50",
        selectforeground="#ffffff",
        borderwidth=0,
        highlightthickness=1,
        highlightbackground="#263750",
        font=("Sans", 10),
    )
    listbox.pack(fill="both", expand=True)
    for candidate in candidates:
        label = "[{}]  {}".format(candidate.kind, candidate.path)
        listbox.insert("end", label)
    listbox.selection_set(0)
    listbox.activate(0)

    buttons = ttk.Frame(frame, style="Picker.TFrame")
    buttons.pack(fill="x", pady=(10, 0))

    def accept():
        indices = listbox.curselection()
        if indices:
            selected.append(candidates[int(indices[0])])
        root.destroy()

    def cancel():
        root.destroy()

    ttk.Button(
        buttons,
        text="Cancel",
        command=cancel,
        style="PickerSecondary.TButton",
    ).pack(side="right")
    ttk.Button(
        buttons,
        text="Open player",
        command=accept,
        style="PickerPrimary.TButton",
    ).pack(
        side="right", padx=(0, 8)
    )
    listbox.bind("<Double-Button-1>", lambda _event: accept())
    root.bind("<Return>", lambda _event: accept())
    root.bind("<Escape>", lambda _event: cancel())
    root.protocol("WM_DELETE_WINDOW", cancel)
    root.mainloop()
    return selected[0] if selected else None


def _choose_input_zenity(candidates):
    zenity = shutil.which("zenity")
    if zenity is None:
        return None
    command = [
        zenity,
        "--list",
        "--radiolist",
        "--title=Select data to play",
        "--text=Multiple playable folders were found. Choose one:",
        "--column=Play",
        "--column=Type",
        "--column=Path",
        "--print-column=3",
        "--width=900",
        "--height=480",
    ]
    for index, candidate in enumerate(candidates):
        command.extend(
            [
                "TRUE" if index == 0 else "FALSE",
                candidate.kind,
                str(candidate.path),
            ]
        )
    result = subprocess.run(command, capture_output=True, text=True)
    if result.returncode != 0:
        return None
    selected_path = Path(result.stdout.strip()).resolve()
    return next(
        (candidate for candidate in candidates if candidate.path == selected_path),
        None,
    )


def select_playback_input(initial_directory=""):
    """Ask for a folder and return the playable input selected within it."""
    folder = choose_playback_folder(initial_directory)
    if folder is None:
        return None
    candidates = discover_playback_inputs(folder)
    if not candidates:
        raise FileNotFoundError(
            "no manifest.yaml or ROS 2 metadata.yaml found under {}".format(folder)
        )
    if len(candidates) == 1:
        return candidates[0]
    try:
        return _choose_input_tk(candidates)
    except Exception as exc:
        selected = _choose_input_zenity(candidates)
        if selected is not None:
            return selected
        raise RuntimeError(
            "{} playable folders found under {}; select a specific sequence folder "
            "or set ~input_path".format(len(candidates), folder)
        ) from exc
