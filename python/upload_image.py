
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys
import time

import numpy as np
from PIL import Image, ImageOps

from sobel_reference import sobel

from camera_sender import (
    close_transport,
    decode_header,
    encode_frame,
    frame_header,
    read_exact,
    unpack_edges,
)
from still_scope_control import control, recover_and_stop, stop_scope


def prepare_image(path: Path) -> tuple[np.ndarray, dict]:
    
    with Image.open(path) as source:
        oriented = ImageOps.exif_transpose(source)
        original_size = oriented.size
        grayscale = oriented.convert("L")
        fitted = ImageOps.contain(grayscale, (128, 128), Image.Resampling.LANCZOS)
        canvas = Image.new("L", (128, 128), 0)
        offset = ((128 - fitted.width) // 2, (128 - fitted.height) // 2)
        canvas.paste(fitted, offset)
        metadata = {
            "source": str(path.resolve()),
            "source_size": list(original_size),
            "source_format": source.format,
            "fit_size": list(fitted.size),
            "fit_offset": list(offset),
            "policy": "EXIF transpose, Pillow L grayscale, aspect-fit LANCZOS, black 128x128 canvas",
        }
        return np.asarray(canvas, dtype=np.uint8).copy(), metadata


def upload_image(image: Path, port_name: str, output: Path,
                 baud: int = 921600, frame_id: int = 1,
                 timeout: float = 5.0, *, display: bool = False,
                 stop_event=None) -> dict:
    
    if baud != 921600:
        raise ValueError("the documented NXC1 camera wrapper uses 921600 baud")
    if not 1 <= frame_id <= 0xFFFFFFFF:
        raise ValueError("frame_id must be in 1..4294967295")
    if timeout <= 0:
        raise ValueError("timeout must be positive")
    output.mkdir(parents=True, exist_ok=False)
    record = {
        "schema": "native-still-image-upload-v1",
        "status": "In progress",
        "baud": baud,
        "frame_id": frame_id,
        "image": {"source": str(image.resolve())},
        "fpga_processing": "Native Sobel/L1/threshold 128/border mask",
        "result": "One FPGA edge map; no path tracing or scope output",
        "display_requested": bool(display),
        "display_armed": False,
    }
    if display:
        record["result"] = "FPGA edge readback and acknowledged raster-order scope playback"
        record["scope_control"] = []
    receipt = output / "summary.json"
    port = None
    pending_error = None
    arm_attempted = False
    scope_was_armed = False
    stop_confirmed = False

    def save_record():
        receipt.write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")

    try:
        gray, image_info = prepare_image(image)
        record.update({
            "image": image_info,
            "input_sha256": hashlib.sha256(gray.tobytes()).hexdigest(),
            "preprocessing": image_info["policy"],
        })
        import serial

        port = serial.Serial(port=None, baudrate=baud, timeout=0.1,
                             write_timeout=max(1.0, timeout))
        port.dtr = False
        port.rts = False
        port.port = port_name
        port.open()

        if display:
            port.reset_input_buffer()
            capability = control(port, b"?", min(timeout, 1.0))
            record["scope_control"].append(capability)
            scope_was_armed = capability["armed"]
            record["scope_control"].append(control(port, b"S", timeout))
            stop_confirmed = True

        
        handshake_begin = time.monotonic()
        probe = frame_header(0, 0, 0)
        if port.write(probe) != len(probe):
            raise IOError("Incomplete protocol probe write")
        port.flush()
        response = decode_header(read_exact(port, 40, timeout))
        read_exact(port, response["packed_length"], timeout)
        handshake_seconds = time.monotonic() - handshake_begin
        if response["frame_id"] != 0 or response["status"] != 1:
            raise RuntimeError(f"NXC1 handshake failed: {response}")
        record["handshake"] = response
        record["handshake_seconds"] = handshake_seconds
        save_record()

        begin = time.monotonic()
        packet = encode_frame(frame_id, gray)
        response_bytes = port.write(packet)
        if response_bytes != len(packet):
            raise IOError(f"Incomplete serial write: {response_bytes}/{len(packet)}")
        port.flush()
        header = decode_header(read_exact(port, 40, timeout))
        packed = read_exact(port, header["packed_length"], timeout)
        elapsed = time.monotonic() - begin
        if header["frame_id"] != frame_id or header["status"] != 0:
            raise RuntimeError(f"FPGA rejected image frame: {header}")
        edges = unpack_edges(header, packed)
        reference = sobel(gray, 128)["edge"].astype(np.uint8)
        mismatches = int(np.count_nonzero(edges != reference))

        Image.fromarray(gray).save(output / "input_gray128.png")
        Image.fromarray(edges * 255).save(output / "fpga_edges.png")
        Image.fromarray(reference * 255).save(output / "reference_edges.png")
        record.update({
            "status": "Passed" if mismatches == 0 else "Failed",
            "response": header,
            "transaction_seconds": elapsed,
            "input_wire_bytes": len(packet),
            "output_wire_bytes": 40 + len(packed),
            "edge_pixels": int(edges.sum()),
            "comparison_mismatches": mismatches,
            "outputs": ["input_gray128.png", "fpga_edges.png", "reference_edges.png"],
        })
        if mismatches:
            record["error"] = "FPGA edge map differs from independent software reference"
        save_record()
        if mismatches:
            raise RuntimeError(record["error"])
        if display:
            cancelled = bool(stop_event is not None and stop_event.is_set())
            if cancelled or record["edge_pixels"] == 0:
                record["scope_control"].append(control(port, b"S", timeout))
                stop_confirmed = True
                record["display_cancelled"] = cancelled
                record["display_empty"] = record["edge_pixels"] == 0
            else:
                arm_attempted = True
                stop_confirmed = False
                record["scope_control"].append(control(port, b"A", timeout))
                record["display_armed"] = True
                
                if stop_event is not None and stop_event.is_set():
                    record["scope_control"].append(control(port, b"S", timeout))
                    stop_confirmed = True
                    record["display_armed"] = False
                    record["display_cancelled"] = True
            save_record()
        return record
    except BaseException as error:
        pending_error = error
        record["status"] = "Failed"
        record.setdefault("error", repr(error))
        raise
    finally:
        processed_ok = record["status"] == "Passed"
        if port is not None:
            if not display:
                close_transport(port, record)
            else:
                
                try:
                    if not processed_ok and port.is_open:
                        record["scope_control"].append(recover_and_stop(port, min(timeout, 2.0)))
                        record["display_armed"] = False
                        stop_confirmed = True
                except Exception as error:
                    record["transport_mute_error"] = repr(error)
                    record["display_may_be_active"] = True
                finally:
                    try:
                        port.close()
                    except Exception as error:
                        record["transport_close_error"] = repr(error)
                        
                        if record["display_armed"]:
                            try:
                                record["scope_control"].append(recover_and_stop(port, min(timeout, 2.0)))
                                record["display_armed"] = False
                                stop_confirmed = True
                            except Exception as stop_error:
                                record["transport_mute_error"] = repr(stop_error)
                                record["display_may_be_active"] = True
        cleanup_errors = [record[key] for key in ("transport_mute_error", "transport_close_error")
                          if key in record]
        if cleanup_errors:
            record["status"] = "Failed"
            record.setdefault("error", "Transport cleanup failed: " + "; ".join(cleanup_errors))
        if display:
            record["scope_stop_required"] = bool((arm_attempted or scope_was_armed) and not stop_confirmed)
            record["scope_stop_confirmed"] = stop_confirmed
            if pending_error is not None:
                pending_error.scope_stop_required = record["scope_stop_required"]
                pending_error.scope_stop_confirmed = stop_confirmed
        try:
            save_record()
        except BaseException as receipt_error:
            
            record["status"] = "Failed"
            record.setdefault("error", "Could not save final receipt: " + repr(receipt_error))
            if display:
                if (arm_attempted or scope_was_armed) and not stop_confirmed:
                    try:
                        record["scope_control"].append(stop_scope(port_name, baud, min(timeout, 2.0)))
                        record["display_armed"] = False
                        stop_confirmed = True
                    except Exception as stop_error:
                        record["transport_mute_error"] = repr(stop_error)
                record["scope_stop_required"] = bool((arm_attempted or scope_was_armed) and not stop_confirmed)
                record["scope_stop_confirmed"] = stop_confirmed
                receipt_error.scope_stop_required = record["scope_stop_required"]
                receipt_error.scope_stop_confirmed = stop_confirmed
            
            try:
                save_record()
            except BaseException:
                pass
            raise
        if cleanup_errors and processed_ok:
            error = RuntimeError(record["error"])
            if display:
                error.scope_stop_required = record["scope_stop_required"]
                error.scope_stop_confirmed = stop_confirmed
            raise error


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--image", type=Path, required=True, help="PNG/JPEG or other Pillow-readable still image")
    parser.add_argument("--port", required=True, help="USB-UART port, e.g. COM6")
    parser.add_argument("--baud", type=int, choices=(921600,), default=921600)
    parser.add_argument("--frame-id", type=int, default=1)
    parser.add_argument("--timeout", type=float, default=5.0,
                        help="maximum seconds to wait for each FPGA response")
    parser.add_argument("--output", type=Path, required=True,
                        help="new output directory for input, edge maps and JSON receipt")
    parser.add_argument("--display", action="store_true",
                        help="require NXS3 and leave the verified image drawing until Stop")
    args = parser.parse_args(argv)
    if not args.image.is_file():
        parser.error(f"image file does not exist: {args.image}")
    try:
        result = upload_image(args.image, args.port, args.output, args.baud,
                              args.frame_id, args.timeout, display=args.display)
    except Exception as error:
        print(f"Image upload failed: {error}", file=sys.stderr)
        raise
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
