
from __future__ import annotations

import argparse
from datetime import datetime, timezone
from pathlib import Path
import queue
import re
import sys
import tempfile
import threading
import tkinter as tk
from tkinter import filedialog, ttk

from PIL import Image, ImageTk
from upload_image import upload_image
from still_scope_control import stop_scope
from camera_gui_stream import stream_camera
from scope_lan import configure_scope

ROOT = Path(__file__).resolve().parent
DEFAULT_OUTPUT = ROOT / "output" / "image_uploads"
TEMP_OUTPUT = ROOT / "output" / "gui_preview"
SCOPE_SCALES = ("0.2", "0.5", "1.0")


def mac_serial_choices():
    paths = {str(path) for path in Path("/dev").glob("cu.usbserial*")}
    identified = set()
    try:
        from serial.tools import list_ports

        ports = list_ports.comports()
    except (OSError, ImportError, AttributeError):
        ports = ()
    for info in ports:
        path = info.device
        if not path.startswith("/dev/cu.usbserial"):
            continue
        paths.add(path)
        names = " ".join(value or "" for value in (info.product, info.description,
                                                   info.manufacturer, info.interface))
        interface = (info.interface or "").strip()
        channel_b = path.endswith("B") or interface.casefold() == "b" or bool(
            re.search(r"\b(?:channel|interface|port)\s+b\b", interface, re.IGNORECASE))
        if (info.vid, info.pid) == (0x0403, 0x6010) and channel_b and re.search(
                r"\bbasys\b|\bdigilent\b", names, re.IGNORECASE):
            identified.add(path)
    choices = tuple(sorted(paths, key=lambda path: (path not in identified,
                                                     not path.endswith("B"), path)))
    return choices, next(iter(identified)) if len(identified) == 1 else ""


def serial_port_hint():
    if sys.platform == "darwin":
        return "Select the Basys 3 UART (the USB serial port for interface B)."
    return "Enter the serial port, for example COM6."


class ScopeSetupError(RuntimeError):
    pass


class ScopeSetupCancelled(InterruptedError):
    pass


def prepare_scope_display(settings, stop_event):
    if settings is None:
        return
    try:
        if not stop_event.is_set():
            host, scale = settings
            configure_scope(host, volts_per_div=scale)
    except Exception as error:
        if not stop_event.is_set():
            raise ScopeSetupError(f"Scope setup failed: {error}. Check the SDS2202X-E LAN "
                                  "address, or clear Scope IP to use manual XY settings.") from error
    if stop_event.is_set():
        raise ScopeSetupCancelled("Cancelled before the FPGA transfer.")


def validate_request(image: str, port: str, baud: str, save: bool, folder: str):
    path = Path(image).expanduser()
    if not image or not path.is_file():
        raise ValueError("Select an existing image file first.")
    if not port.strip():
        raise ValueError(serial_port_hint())
    if baud != "921600":
        raise ValueError("The FPGA firmware requires 921600 baud.")
    if save and not folder.strip():
        raise ValueError("Choose a results folder or turn off saving.")
    return path, port.strip(), bool(save), Path(folder).expanduser() if save else None


def validate_camera_request(port: str, baud: str, camera: str, save: bool, folder: str):
    if not port.strip():
        raise ValueError(serial_port_hint())
    if baud != "921600":
        raise ValueError("The FPGA firmware requires 921600 baud.")
    try:
        index = int(camera)
    except (TypeError, ValueError):
        raise ValueError("Enter a camera index from 0 through 15.") from None
    if not 0 <= index <= 15:
        raise ValueError("Enter a camera index from 0 through 15.")
    if save and not folder.strip():
        raise ValueError("Choose a results folder or turn off saving.")
    return port.strip(), index, Path(folder).expanduser() if save else None


def perform_upload(image: Path, port: str, save: bool, folder: Path | None,
                   display: bool = False, stop_event=None):
    
    scope_armed = False
    def transfer(output):
        nonlocal scope_armed
        record = upload_image(image, port, output, baud=921600,
                              display=display, stop_event=stop_event)
        scope_armed = bool(record.get("display_armed", False))
        if record.get("status") != "Passed":
            raise RuntimeError(record.get("error", "The FPGA result failed verification."))
        with Image.open(output / "input_gray128.png") as source:
            input_image = source.copy()
        with Image.open(output / "fpga_edges.png") as source:
            edge_image = source.copy()
        return record, input_image, edge_image

    try:
        if save:
            folder.mkdir(parents=True, exist_ok=True)
            stamp = datetime.now(timezone.utc).strftime("upload_%Y%m%dT%H%M%S_%fZ")
            output = folder / stamp
            return (*transfer(output), output)
        TEMP_OUTPUT.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(prefix="preview_", dir=TEMP_OUTPUT) as temporary:
            
            return (*transfer(Path(temporary) / "result"), None)
    except Exception as error:
        if scope_armed:
            
            error.scope_stop_required = True
        raise


class ImageUploaderApp:
    def __init__(self, root, *, port=None, scope_ip=""):
        self.root = root
        self.busy = False
        self.closing = False
        self.events = queue.Queue()
        
        self.camera_frames = queue.Queue(maxsize=1)
        self.worker = None
        self.operation = None
        self.cancel_upload = threading.Event()
        
        self.display_port = None
        self.playing = False
        self.upload_had_display = False
        self.camera_display_requested = False
        self.camera_port = None
        self.camera_preview_error = None
        self.photos = []
        self.source = tk.StringVar(root, "Image file")
        self.camera_index = tk.StringVar(root, "0")
        self._last_source = "Image file"
        self.image = tk.StringVar(root, "")
        mac = sys.platform == "darwin"
        choices, detected = mac_serial_choices() if mac else ((), "COM6")
        self.port = tk.StringVar(root, detected if port is None else port)
        self.baud = tk.StringVar(root, "921600")
        self.scope_ip = tk.StringVar(root, scope_ip)
        self.scope_scale = tk.StringVar(root, SCOPE_SCALES[0])
        self.save_outputs = tk.BooleanVar(root, False)
        self.display_on_scope = tk.BooleanVar(root, True)
        self.output_folder = tk.StringVar(root, str(DEFAULT_OUTPUT))
        self.status = tk.StringVar(root, serial_port_hint() if mac and not self.port.get()
                                   else "Select an image to begin.")

        root.title("XY Scope Image Uploader")
        root.geometry("740x820")
        root.minsize(700, 800)
        root.protocol("WM_DELETE_WINDOW", self.close)
        body = ttk.Frame(root, padding=12)
        body.pack(fill="both", expand=True)
        body.columnconfigure(1, weight=1)
        body.rowconfigure(8, weight=1)
        ttk.Label(body, text="Image or camera to FPGA", font=("Segoe UI", 12, "bold")).grid(
            row=0, column=0, columnspan=3, sticky="w", pady=(0, 6))
        ttk.Label(body, text="Display requires NXS3 on the Basys 3. Enter the scope's LAN IP "
                  "for automatic XY setup, or leave it blank to use the front panel.",
                  wraplength=630).grid(row=1, column=0, columnspan=3, sticky="w", pady=(0, 10))

        source_row = ttk.Frame(body)
        source_row.grid(row=2, column=0, columnspan=3, sticky="w", pady=(0, 10))
        ttk.Label(source_row, text="Source").pack(side="left")
        self.source_entry = ttk.Combobox(source_row, textvariable=self.source,
            values=("Image file", "Camera"), state="readonly", width=14)
        self.source_entry.pack(side="left", padx=(8, 20))
        ttk.Label(source_row, text="Camera index").pack(side="left")
        self.camera_entry = ttk.Spinbox(source_row, textvariable=self.camera_index,
                                       from_=0, to=15, width=5)
        self.camera_entry.pack(side="left", padx=8)

        ttk.Label(body, text="Image file").grid(row=3, column=0, sticky="w", padx=(0, 8))
        self.image_entry = ttk.Entry(body, textvariable=self.image, state="readonly")
        self.image_entry.grid(row=3, column=1, sticky="ew")
        self.browse_button = ttk.Button(body, text="Browse…", command=self.browse_image)
        self.browse_button.grid(row=3, column=2, padx=(8, 0))

        connection = ttk.Frame(body)
        connection.grid(row=4, column=0, columnspan=3, sticky="w", pady=10)
        ttk.Label(connection, text="Serial port").pack(side="left")
        if mac:
            self.port_entry = ttk.Combobox(connection, textvariable=self.port, width=30,
                                           values=choices, postcommand=self.refresh_serial_ports)
        else:
            self.port_entry = ttk.Entry(connection, textvariable=self.port, width=12)
        self.port_entry.pack(side="left", padx=(8, 20))
        ttk.Label(connection, text="Baud rate").pack(side="left")
        self.baud_entry = ttk.Combobox(connection, textvariable=self.baud,
                                       values=("921600",), state="readonly", width=12)
        self.baud_entry.pack(side="left", padx=8)

        self.save_check = ttk.Checkbutton(body, text="Save output files",
            variable=self.save_outputs, command=self.update_controls)
        self.save_check.grid(row=5, column=0, sticky="w", padx=(0, 8))
        self.output_entry = ttk.Entry(body, textvariable=self.output_folder)
        self.output_entry.grid(row=5, column=1, sticky="ew")
        self.output_button = ttk.Button(body, text="Folder…", command=self.browse_output)
        self.output_button.grid(row=5, column=2, padx=(8, 0))

        self.display_check = ttk.Checkbutton(body, text="Display on oscilloscope",
            variable=self.display_on_scope, command=self.update_controls)
        self.display_check.grid(row=6, column=0, columnspan=3, sticky="w", pady=(10, 0))

        scope_row = ttk.Frame(body)
        scope_row.grid(row=7, column=0, columnspan=3, sticky="w", pady=(8, 0))
        ttk.Label(scope_row, text="Scope IP (optional)").pack(side="left")
        self.scope_ip_entry = ttk.Entry(scope_row, textvariable=self.scope_ip, width=22)
        self.scope_ip_entry.pack(side="left", padx=(8, 18))
        ttk.Label(scope_row, text="Scope V/div").pack(side="left")
        self.scope_scale_entry = ttk.Combobox(scope_row, textvariable=self.scope_scale,
                                              values=SCOPE_SCALES, state="readonly", width=5)
        self.scope_scale_entry.pack(side="left", padx=8)

        previews = ttk.Frame(body)
        previews.grid(row=8, column=0, columnspan=3, sticky="nsew", pady=12)
        previews.columnconfigure((0, 1), weight=1)
        previews.rowconfigure(0, weight=1)
        self.input_preview = self.preview_panel(previews, "Input: 128×128 grayscale", 0)
        self.edge_preview = self.preview_panel(previews, "FPGA edge map", 1)

        self.progress = ttk.Progressbar(body, mode="indeterminate")
        self.progress.grid(row=9, column=0, columnspan=3, sticky="ew", pady=(0, 8))
        ttk.Label(body, textvariable=self.status, wraplength=630).grid(
            row=10, column=0, columnspan=3, sticky="w", pady=(0, 8))
        buttons = ttk.Frame(body)
        buttons.grid(row=11, column=0, columnspan=3, sticky="ew")
        self.send_button = ttk.Button(buttons, text="Send / Display", command=self.send)
        self.send_button.pack(side="left")
        self.stop_button = ttk.Button(buttons, text="Stop", command=self.stop)
        self.stop_button.pack(side="left", padx=8)
        self.exit_button = ttk.Button(buttons, text="Exit", command=self.close)
        self.exit_button.pack(side="right")
        for variable in (self.image, self.port, self.baud, self.output_folder, self.camera_index):
            variable.trace_add("write", lambda *_: self.update_controls())
        self.source.trace_add("write", self.source_changed)
        self.update_controls()

    def refresh_serial_ports(self):
        choices, detected = mac_serial_choices()
        self.port_entry.configure(values=choices)
        if not self.port.get().strip() and detected:
            self.port.set(detected)

    def scope_settings(self, display):
        host = self.scope_ip.get().strip()
        return (host, float(self.scope_scale.get())) if host and display else None

    @staticmethod
    def preview_panel(parent, title, column):
        panel = ttk.LabelFrame(parent, text=title, padding=8)
        panel.grid(row=0, column=column, sticky="nsew", padx=(0, 6) if column == 0 else (6, 0))
        
        box = ttk.Frame(panel, width=260, height=260)
        box.pack(expand=True)
        box.pack_propagate(False)
        label = ttk.Label(box, text="No result yet", anchor="center")
        label.pack(fill="both", expand=True)
        return label

    def update_controls(self):
        available = not self.busy and not self.closing
        camera_mode = self.source.get() == "Camera"
        self.image_entry.configure(state="readonly" if available and not camera_mode else "disabled")
        connection_editable = available and self.display_port is None
        self.source_entry.configure(state="readonly" if connection_editable else "disabled")
        self.camera_entry.configure(state="normal" if connection_editable and camera_mode else "disabled")
        self.port_entry.configure(state="normal" if connection_editable else "disabled")
        self.baud_entry.configure(state="readonly" if available else "disabled")
        self.display_check.configure(state="normal" if connection_editable else "disabled")
        scope_editable = available and self.display_on_scope.get()
        self.scope_ip_entry.configure(state="normal" if scope_editable else "disabled")
        self.scope_scale_entry.configure(state="readonly" if scope_editable else "disabled")
        self.browse_button.configure(state="normal" if available and not camera_mode else "disabled")
        self.save_check.configure(state="normal" if available else "disabled",
            text="Save first camera frame" if camera_mode else "Save output files")
        saving = available and self.save_outputs.get()
        for widget in (self.output_entry, self.output_button):
            widget.configure(state="normal" if saving else "disabled")
        try:
            if camera_mode:
                validate_camera_request(self.port.get(), self.baud.get(), self.camera_index.get(),
                                        self.save_outputs.get(), self.output_folder.get())
            else:
                validate_request(self.image.get(), self.port.get(), self.baud.get(),
                                 self.save_outputs.get(), self.output_folder.get())
            valid = True
        except (ValueError, OSError):
            valid = False
        same_device = self.display_port is None or (
            self.port.get().strip() == self.display_port and self.display_on_scope.get())
        if camera_mode and self.display_port is not None:
            same_device = False
        self.send_button.configure(text="Start camera" if camera_mode else "Send / Display")
        self.send_button.configure(state="normal" if available and valid and same_device else "disabled")
        can_stop = not self.closing and (
            (self.operation == "camera" and not self.cancel_upload.is_set()) or
            (self.display_port is not None and (
                not self.busy or (self.operation == "upload" and not self.cancel_upload.is_set()))))
        self.stop_button.configure(state="normal" if can_stop else "disabled")
        self.exit_button.configure(state="disabled" if self.closing else "normal")

    def source_changed(self, *_):
        if self.source.get() != self._last_source:
          
            self.save_outputs.set(False)
            self._last_source = self.source.get()
            self.clear_previews()
            self.status.set("Camera opens only when Start camera is clicked." if
                            self.source.get() == "Camera" else "Select an image to begin.")
        self.update_controls()

    def clear_previews(self):
        self.photos.clear()
        for label in (self.input_preview, self.edge_preview):
            label.configure(image="", text="No result yet")

    def browse_image(self):
        filename = filedialog.askopenfilename(parent=self.root, title="Select an image",
            filetypes=(("Image files", "*.png *.jpg *.jpeg *.bmp *.gif *.tif *.tiff"), ("All files", "*.*")))
        if filename:
            self.clear_previews()
            self.image.set(filename)
            self.status.set("Ready to upload the selected image.")

    def browse_output(self):
        folder = filedialog.askdirectory(parent=self.root, title="Choose a results folder")
        if folder:
            self.output_folder.set(folder)

    def send(self):
        if self.busy or self.closing:
            return
        if self.source.get() == "Camera":
            self.start_camera()
            return
        try:
            request = validate_request(self.image.get(), self.port.get(), self.baud.get(),
                                      self.save_outputs.get(), self.output_folder.get())
            display = self.display_on_scope.get()
            scope = self.scope_settings(display)
            if self.display_port is not None and (
                    request[1] != self.display_port or not display):
                raise ValueError("Stop the current scope display before changing the port or mode.")
        except (ValueError, OSError) as error:
            self.status.set(str(error))
            return
        self.clear_previews()
        self.cancel_upload = threading.Event()
        self.upload_had_display = self.display_port is not None
        if display:
            self.display_port = request[1]
        self.busy = True
        self.operation = "upload"
        self.status.set("Setting the scope to XY, then uploading…" if scope else "Uploading…")
        self.update_controls()
        self.progress.start(12)
        request = (*request, display, self.cancel_upload)
        self.worker = threading.Thread(target=self.upload_worker,
                                       args=(request, scope), daemon=True)
        self.worker.start()
        self.root.after(75, self.poll_result)

    def upload_worker(self, request, scope=None):
        try:
            prepare_scope_display(scope, request[-1])
            self.events.put(("upload", True, perform_upload(*request)))
        except Exception as error:
            self.events.put(("upload", False, error))

    def start_camera(self):
        if self.busy or self.closing:
            return
        try:
            if self.display_port is not None:
                raise ValueError("Stop the current scope display before starting the camera.")
            port, index, folder = validate_camera_request(
                self.port.get(), self.baud.get(), self.camera_index.get(),
                self.save_outputs.get(), self.output_folder.get())
            scope = self.scope_settings(self.display_on_scope.get())
        except (ValueError, OSError) as error:
            self.status.set(str(error))
            return
        self.clear_previews()
        self.camera_frames = queue.Queue(maxsize=1)
        self.camera_preview_error = None
        self.cancel_upload = threading.Event()
        self.camera_display_requested = self.display_on_scope.get()
        self.camera_port = port
        if self.camera_display_requested:
            self.display_port = port
        self.busy = True
        self.operation = "camera"
        self.status.set("Setting the scope to XY, then opening the camera…" if scope else
                        "Opening the camera and connecting to the FPGA…")
        self.update_controls()
        self.progress.start(12)
        self.worker = threading.Thread(target=self.camera_worker,
            args=(port, index, self.cancel_upload, self.camera_display_requested,
                  folder, self.save_outputs.get(), scope), daemon=True)
        self.worker.start()
        self.root.after(75, self.poll_result)

    def camera_worker(self, port, index, stop_event, display, folder, save_first, scope=None):
        try:
            prepare_scope_display(scope, stop_event)
            output = None
            if folder is not None:
                folder.mkdir(parents=True, exist_ok=True)
                stamp = datetime.now(timezone.utc).strftime("camera_%Y%m%dT%H%M%S_%fZ")
                output = folder / stamp
            result = stream_camera(port, index, stop_event, self.queue_camera_frame,
                display=display, baud=921600, output=output, save_first=save_first)
            self.events.put(("camera", True, result))
        except Exception as error:
            self.events.put(("camera", False, error))

    def queue_camera_frame(self, record, input_image, edge_image):
        
        item = (dict(record), input_image, edge_image)
        while True:
            try:
                self.camera_frames.put_nowait(item)
                return
            except queue.Full:
                try:
                    self.camera_frames.get_nowait()
                except queue.Empty:
                    pass

    def show_previews(self, input_image, edge_image):
        self.photos = [ImageTk.PhotoImage(image.resize((256, 256), Image.Resampling.NEAREST),
                                          master=self.root) for image in (input_image, edge_image)]
        for label, photo in zip((self.input_preview, self.edge_preview), self.photos):
            label.configure(image=photo, text="")

    def poll_camera_frame(self):
        try:
            record, input_image, edge_image = self.camera_frames.get_nowait()
        except queue.Empty:
            return
        if self.closing:
            return
        try:
            self.show_previews(input_image, edge_image)
            if not self.cancel_upload.is_set():
                self.playing = bool(record.get("display_armed", False))
                self.status.set(f"Camera: {record.get('processed_frames', 0):,} verified frames, "
                    f"{record.get('processed_fps', 0):.2f} processed frames/s, "
                    f"{record.get('edge_pixels', 0):,} edge pixels. Press Stop to finish.")
        except Exception as error:
            self.camera_preview_error = str(error)
            self.cancel_upload.set()
            self.status.set(f"Preview failed: {error}. Stopping the camera…")

    def stop(self):
        if self.closing:
            return
        if self.operation == "camera":
            self.cancel_upload.set()
            self.status.set("Finishing the frame, stopping the camera and confirming mute…")
            self.update_controls()
            return
        if self.display_port is None:
            return
        if self.busy:
            if self.operation == "upload":
                self.cancel_upload.set()
                self.status.set("Finishing the transfer before confirming Stop…")
                self.update_controls()
            return
        self.begin_stop()

    def begin_stop(self):
        
        self.busy = True
        self.operation = "stop"
        self.playing = False
        self.status.set("Stopping FPGA playback…")
        self.update_controls()
        self.progress.start(12)
        self.worker = threading.Thread(target=self.stop_worker,
                                       args=(self.display_port,), daemon=True)
        self.worker.start()
        self.root.after(75, self.poll_result)

    def stop_worker(self, port):
        try:
            self.events.put(("stop", True, stop_scope(port, baud=921600)))
        except Exception as error:
            self.events.put(("stop", False, str(error)))

    def poll_result(self):
        if self.operation == "camera":
            self.poll_camera_frame()
        try:
            operation, success, result = self.events.get_nowait()
        except queue.Empty:
            self.root.after(75, self.poll_result)
            return
        self.busy = False
        self.operation = None
        self.progress.stop()
        if operation == "camera":
            self.finish_camera(success, result)
            return
        if operation == "stop":
            if success:
                self.display_port = None
                self.playing = False
                if self.closing:
                    self.root.destroy()
                    return
                self.status.set("Stop acknowledged: FPGA playback is muted.")
            else:
                self.closing = False
                self.status.set(f"Stop was not confirmed: {result}\n"
                                "Playback may still be running. Reconnect the board and retry Stop.")
            self.update_controls()
            return
        
        if success:
            record, input_image, edge_image, output = result
            self.playing = bool(record.get("display_armed", False))
            if not self.playing:
                self.display_port = None
        else:
            if not isinstance(result, (ScopeSetupError, ScopeSetupCancelled)):
                self.playing = False
            if not self.upload_had_display and not getattr(result, "scope_stop_required", False):
                self.display_port = None
        if self.closing:
            if self.display_port is not None:
                self.begin_stop()
            else:
                self.root.destroy()
            return
        if success:
            self.show_previews(input_image, edge_image)
            duration = record.get("transaction_seconds", 0)
            message = f"Passed — {record['edge_pixels']:,} edge pixels, 0 mismatches, {duration:.2f} s."
            action = " Scope playback armed; press Stop to mute." if self.playing else (
                " Display cancelled; playback muted." if record.get("display_cancelled") else
                " Edge verification complete.")
            self.status.set(message + action + (f"\nSaved: {output}" if output else " Temporary files removed."))
        elif isinstance(result, ScopeSetupError):
            note = " The previous drawing may still be active; press Stop to mute." if self.display_port else ""
            self.status.set(f"{result}{note}")
        elif isinstance(result, ScopeSetupCancelled):
            self.status.set(str(result))
        else:
            note = ("Playback state is unknown; retry Stop. Display requires NXS3 firmware."
                    if self.display_port is not None else "Check the serial port and loaded firmware.")
            self.status.set(f"Upload failed: {result}\n{note}")
        if self.cancel_upload.is_set() and self.display_port is not None:
            self.begin_stop()
            return
        self.update_controls()

    def finish_camera(self, success, result):
        
        self.playing = False
        if success:
            confirmed = bool(result.get("scope_stop_confirmed", False))
            required = bool(result.get("scope_stop_required", False))
            if required:
                self.display_port = self.camera_port
            clean = result.get("status") == "Passed" and not required and (
                confirmed or not self.camera_display_requested)
            if clean:
                self.display_port = None
                if self.closing:
                    self.root.destroy()
                    return
                suffix = " Playback muted." if self.camera_display_requested else ""
                self.status.set(f"Camera stopped: {result.get('processed_frames', 0):,} verified frames, "
                    f"{result.get('processed_fps', 0):.2f} processed frames/s.{suffix}")
                if self.camera_preview_error:
                    self.status.set(f"Camera stopped after preview error: {self.camera_preview_error}.{suffix}")
            else:
                self.closing = False
                self.status.set("Camera ended without confirming cleanup. Playback may still be running; retry Stop.")
        else:
            confirmed = bool(getattr(result, "scope_stop_confirmed", False))
            required = bool(getattr(result, "scope_stop_required", False))
            if confirmed or not required:
                self.display_port = None
            else:
                self.display_port = self.camera_port
            if self.closing and isinstance(result, (ScopeSetupError, ScopeSetupCancelled)) and not self.display_port:
                self.root.destroy()
                return
            self.closing = False
            note = " Playback state is unknown; retry Stop." if self.display_port is not None else ""
            self.status.set(f"Camera failed: {result}{note}")
        self.update_controls()

    def close(self):
        if self.busy:
            self.closing = True
            self.cancel_upload.set()
            self.status.set("Finishing the transfer and confirming Stop before exit…")
            self.update_controls()
        elif self.display_port is not None:
            self.closing = True
            self.begin_stop()
        else:
            self.root.destroy()


def main(argv=None):
    parser = argparse.ArgumentParser(description="Send image or camera frames to the Basys 3.")
    parser.add_argument("--port", help="Basys 3 serial port, such as /dev/cu.usbserial-…B or COM6.")
    parser.add_argument("--scope-ip", default="", help="SDS2202X-E LAN address for automatic XY setup.")
    args = parser.parse_args(argv)
    root = tk.Tk()
    ImageUploaderApp(root, port=args.port, scope_ip=args.scope_ip)
    root.mainloop()


if __name__ == "__main__":
    main()
