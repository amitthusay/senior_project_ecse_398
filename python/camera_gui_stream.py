
from __future__ import annotations

from collections import deque
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from PIL import Image

from camera_sender import (LatestCamera, close_transport, decode_header,
                           encode_frame, frame_header, prepare_gray, read_exact,
                           sobel, unpack_edges)
from still_scope_control import control, open_control_port, recover_and_stop


def stream_camera(port_name, camera_index, stop_event, on_frame, *, display=True,
                  baud=921600, output=None, save_first=False, max_frames=None,
                  max_seconds=None, timeout=5.0):
   
    if baud != 921600:
        raise ValueError("The camera FPGA firmware requires 921600 baud")
    if not isinstance(camera_index, int) or isinstance(camera_index, bool) or camera_index < 0:
        raise ValueError("Camera index must be a nonnegative integer")
    if not port_name.strip():
        raise ValueError("A serial port is required")
    if timeout <= 0 or (max_seconds is not None and max_seconds <= 0):
        raise ValueError("Timeout and optional duration must be positive")
    if max_frames is not None and (not isinstance(max_frames, int) or max_frames < 1):
        raise ValueError("Optional frame limit must be a positive integer")
    if save_first and output is None:
        raise ValueError("Saving the first camera frame requires an output directory")
    if not callable(on_frame) or not hasattr(stop_event, "is_set"):
        raise ValueError("A frame callback and Stop event are required")
    output = Path(output) if output is not None else None
    if output is not None:
        output.mkdir(parents=True, exist_ok=False)

    recent = deque(maxlen=60)
    record = {
        "schema": "native-camera-gui-stream-v1", "status": "In progress",
        "camera_index": camera_index, "baud": baud, "display_requested": bool(display),
        "processed_frames": 0, "processed_fps": 0.0, "compared_pixels": 0,
        "comparison_mismatches": 0, "edge_pixels_total": 0,
        "saved_camera_frames": 0, "saved_files": [], "display_armed": False,
        "scope_stop_required": False, "scope_stop_confirmed": False,
        "scope_control": [], "recent_frames": [], "recent_frame_limit": 60,
        "pc_preprocessing": "Pillow grayscale and aspect-fit to black 128x128 canvas",
        "fpga_processing": "Existing native Sobel/L1/threshold and raster XY playback",
        "rate_definition": "Verified input frames, not displayed-frame or redraw rate",
    }
    port = camera = None
    camera_entered = False
    capability_verified = False
    may_be_armed = False
    arm_sent = False
    protocol_idle = True
    primary_error = None
    cleanup_errors = []
    session_begin = time.monotonic()
    stream_begin = None

    def save_record():
        if output is not None:
            (output / "summary.json").write_text(json.dumps(record, indent=2) + "\n",
                                                  encoding="utf-8")

    def receive_latest(previous, deadline=None, wait_timeout=None):
        
        freshness_deadline = time.monotonic() + (timeout if wait_timeout is None else wait_timeout)
        while not stop_event.is_set():
            now = time.monotonic()
            if deadline is not None and now >= deadline:
                return None
            remaining = freshness_deadline - now
            if remaining <= 0:
                raise TimeoutError("No fresh camera frame before timeout")
            poll = min(.25, remaining)
            if deadline is not None:
                poll = min(poll, max(.001, deadline - now))
            try:
                return camera.receive(previous, timeout=poll)
            except TimeoutError:
                continue
            except RuntimeError as error:
                
                cause = getattr(camera, "error", None) or error.__cause__
                if isinstance(cause, ModuleNotFoundError) and (
                        cause.name == "cv2" or "'cv2'" in str(cause)):
                    raise RuntimeError(
                        "OpenCV (cv2) is missing from the Python running this app. "
                        "Run that Python with: "
                        f'-m pip install -r "{Path(__file__).resolve().with_name("requirements.txt")}"'
                    ) from error
                if cause is not None:
                    raise RuntimeError(f"Camera source failed: {cause}") from error
                raise
        return None

    try:
        port = open_control_port(port_name, baud, timeout)
        if display:
            port.reset_input_buffer()
            protocol_idle = False
            hello = control(port, b"?", min(timeout, 1.0))
            capability_verified = True
            may_be_armed = hello["armed"]
            record["scope_control"].append(hello)
            record["scope_control"].append(control(port, b"S", timeout))
            protocol_idle = True
            may_be_armed = False
            record["scope_stop_confirmed"] = True

        if not stop_event.is_set():
            protocol_idle = False
            probe = frame_header(0, 0, 0)
            if port.write(probe) != len(probe):
                raise IOError("Incomplete camera protocol probe write")
            port.flush()
            response = decode_header(read_exact(port, 40, timeout))
            read_exact(port, response["packed_length"], timeout)
            protocol_idle = True
            if response["frame_id"] != 0 or response["status"] != 1:
                raise RuntimeError("Native camera firmware handshake failed")
            record["handshake"] = response
            if not display:
                
                if port.write(b"M") != 1:
                    raise IOError("Incomplete initial camera mute write")
                port.flush()
            
            camera = LatestCamera(camera_index, 320, 240, 15)
            
            camera.thread.start()
            camera_entered = True
            
            initial = receive_latest(-1, wait_timeout=max(10.0, timeout))
            if initial is not None:
                stop_event.wait(.8)  # Existing capture warmup, cancellable.
            stream_begin = time.monotonic()
            previous = -1
            while not stop_event.is_set():
                elapsed = time.monotonic() - stream_begin
                if max_frames is not None and record["processed_frames"] >= max_frames:
                    record["stop_reason"] = "max_frames"
                    break
                if max_seconds is not None and elapsed >= max_seconds:
                    record["stop_reason"] = "max_seconds"
                    break
                latest = receive_latest(previous, stream_begin + max_seconds if max_seconds else None)
                if latest is None:
                    if not stop_event.is_set():
                        record["stop_reason"] = "max_seconds"
                    break
                sequence, stamp, bgr = latest
                if stop_event.is_set():
                    break
                previous = sequence
                gray = prepare_gray(bgr)
                frame_id = record["processed_frames"] + 1
                if frame_id > 0xFFFFFFFF:
                    raise RuntimeError("Camera session reached the frame-ID limit; restart it")
                packet = encode_frame(frame_id, gray)
                begin = time.monotonic()
                protocol_idle = False
                if port.write(packet) != len(packet):
                    raise IOError("Incomplete camera frame write")
                port.flush()
                header = decode_header(read_exact(port, 40, timeout))
                packed = read_exact(port, header["packed_length"], timeout)
                protocol_idle = True
                if header["frame_id"] != frame_id or header["status"] != 0:
                    raise RuntimeError(f"FPGA rejected camera frame {frame_id}: {header}")
                edge = unpack_edges(header, packed)
                reference = sobel(gray, 128)["edge"].astype(np.uint8)
                mismatch = int(np.count_nonzero(edge != reference))
                if mismatch:
                    record["comparison_mismatches"] += mismatch
                    raise RuntimeError(f"FPGA camera edge mismatch: {mismatch} pixels")
                record["processed_frames"] += 1
                record["compared_pixels"] += 16384
                record["edge_pixels_total"] += int(edge.sum())
                if display and not arm_sent and edge.any() and not stop_event.is_set():
                    
                    may_be_armed = True
                    record["scope_stop_confirmed"] = False
                    protocol_idle = False
                    record["scope_control"].append(control(port, b"A", timeout))
                    protocol_idle = True
                    arm_sent = True
                    record["display_armed"] = True
                elapsed = max(time.monotonic() - stream_begin, 1e-9)
                record["processed_fps"] = record["processed_frames"] / elapsed
                row = {
                    "frame_id": frame_id, "source_sequence": sequence,
                    "source_shape": list(bgr.shape), "processed_frames": record["processed_frames"],
                    "processed_fps": record["processed_fps"],
                    "edge_pixels": int(edge.sum()), "comparison_mismatches": 0,
                    "transaction_seconds": time.monotonic() - begin,
                    "capture_age_at_send_ms": max(0.0, begin - stamp) * 1000,
                    "input_sha256": hashlib.sha256(gray.tobytes()).hexdigest(),
                    "display_armed": record["display_armed"],
                }
                recent.append(row)
                record["recent_frames"] = list(recent)
                if save_first and record["saved_camera_frames"] == 0:
                    Image.fromarray(bgr[:, :, ::-1].copy()).save(output / "camera_frame.png")
                    record["saved_camera_frames"] = 1
                    record["saved_files"].append("camera_frame.png")
                    Image.fromarray(gray).save(output / "gray128.png")
                    record["saved_files"].append("gray128.png")
                    Image.fromarray(edge * 255).save(output / "fpga_edges.png")
                    record["saved_files"].append("fpga_edges.png")
                save_record()
                if not stop_event.is_set():
                    on_frame(dict(row), Image.fromarray(gray).copy(),
                             Image.fromarray(edge * 255).copy())
            record.setdefault("stop_reason", "requested")
        else:
            record["stop_reason"] = "requested"
    except BaseException as error:
        primary_error = error
        record["error"] = repr(error)
    finally:
        
        if camera_entered:
            try:
                camera.stop.set()
            except BaseException as error:
                record["camera_cleanup_error"] = repr(error)
                cleanup_errors.append(error)
        if port is not None:
            if display and capability_verified:
                try:
                    acknowledgement = (control(port, b"S", timeout) if protocol_idle
                                       else recover_and_stop(port, min(timeout, 2.0)))
                    record["scope_control"].append(acknowledgement)
                    record["scope_stop_confirmed"] = True
                    record["display_armed"] = False
                    may_be_armed = False
                except BaseException as error:
                    record["transport_mute_error"] = repr(error)
                    record["scope_stop_confirmed"] = False
                    cleanup_errors.append(error)
            elif not display:
                try:
                    close_transport(port, record)
                except BaseException as error:
                    record["transport_close_error"] = repr(error)
                    cleanup_errors.append(error)
                if "transport_mute_error" in record or "transport_close_error" in record:
                    cleanup_errors.append(RuntimeError("Camera transport cleanup failed"))
        if camera_entered:
            try:
                camera.__exit__(None, None, None)
            except BaseException as error:
                record["camera_cleanup_error"] = repr(error)
                cleanup_errors.append(error)
            record["camera_captured_frames"] = getattr(camera, "count", 0)
            record["camera_backend"] = getattr(camera, "backend", None)
        
        if port is not None and display:
            try:
                port.close()
            except BaseException as error:
                record["transport_close_error"] = repr(error)
                cleanup_errors.append(error)
        record["scope_stop_required"] = bool(display and may_be_armed and
                                             not record["scope_stop_confirmed"])
        record["total_seconds"] = time.monotonic() - session_begin
        record["status"] = "Failed" if primary_error or cleanup_errors else "Passed"
        if cleanup_errors:
            record.setdefault("error", "Camera/transport cleanup failed: " +
                              "; ".join(str(error) for error in cleanup_errors))
        try:
            save_record()
        except BaseException as error:
            record["status"] = "Failed"
            record["receipt_error"] = repr(error)
            if primary_error is None:
                primary_error = error
        if primary_error is not None or cleanup_errors:
            error = primary_error or RuntimeError(record["error"])
            error.scope_stop_required = record["scope_stop_required"]
            error.scope_stop_confirmed = record["scope_stop_confirmed"]
            raise error
    return record
