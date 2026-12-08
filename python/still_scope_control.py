
from __future__ import annotations

import struct
import time

from camera_sender import crc, read_exact

FIRMWARE_HELP = "Load basys3_still_scope.bit (NXS3) in Vivado; NXC1 only returns edges."
COMMANDS = {b"?", b"A", b"S"}


class ScopeFirmwareError(RuntimeError):

    def decode_control(data: bytes, command: bytes) -> dict:
        if command not in COMMANDS:
            raise ValueError("Expected scope command ?, A or S")
        if len(data) != 16 or data[:4] != b"NXS3":
            raise ScopeFirmwareError("Wrong scope control response. " + FIRMWARE_HELP)
        magic, echoed, flags, checksum = struct.unpack("<4sIII", data)
        if crc(data[:12]) != checksum:
            raise ValueError("Scope control response CRC mismatch")
        if echoed != command[0]:
            raise ValueError("Scope control response command mismatch")
        if flags & ~0xF:
            raise ValueError("Scope control response has reserved flags")
        return {"firmware": magic.decode("ascii"), "command": command.decode("ascii"),
                "flags": flags, "armed": bool(flags & 1),
                "valid_drawing": bool(flags & 2), "muted": bool(flags & 4),
                "fault": bool(flags & 8), "crc32": checksum}


    def control(port, command: bytes, timeout: float = 2.0) -> dict:
        
        if command not in COMMANDS:
            raise ValueError("Expected scope command ?, A or S")
        if timeout <= 0:
            raise ValueError("timeout must be positive")
        
        if port.write(b"\x00") != 1:
            raise IOError("Incomplete scope control delimiter write")
        if port.write(command) != 1:
            raise IOError("Incomplete scope control write")
        port.flush()
        try:
            response = read_exact(port, 16, timeout)
        except TimeoutError as error:
            if command == b"?":
                raise ScopeFirmwareError("No NXS3 scope control response. " + FIRMWARE_HELP) from error
            raise
        result = decode_control(response, command)
        if command == b"A" and (result["fault"] or not result["armed"] or not result["valid_drawing"]):
            raise RuntimeError("FPGA refused playback: a valid nonempty drawing and no fault are required")
        if command == b"S" and (result["armed"] or not result["muted"]):
            raise RuntimeError("FPGA did not confirm a completed zero-output Stop")
        return result


    def recover_and_stop(port, timeout: float = 2.0) -> dict:
        
        port.reset_output_buffer()
        time.sleep(0.20)
        port.reset_input_buffer()
        return control(port, b"S", timeout)


    def open_control_port(port_name: str, baud: int = 921600, timeout: float = 2.0):
        if baud != 921600:
            raise ValueError("NXS3 uses 921600 baud")
        if not port_name.strip():
            raise ValueError("A serial port is required")
        if timeout <= 0:
            raise ValueError("timeout must be positive")
        import serial
        port = serial.Serial(port=None, baudrate=baud, timeout=0.1,
                            write_timeout=max(1.0, timeout))
        port.dtr = False
        port.rts = False
        port.port = port_name
        try:
            port.open()
        except BaseException:
            port.close()
            raise
        return port


    def stop_scope(port_name: str, baud: int = 921600, timeout: float = 2.0) -> dict:
        
        port = open_control_port(port_name, baud, timeout)
        try:
            
            port.reset_input_buffer()
            control(port, b"?", min(timeout, 1.0))
            return control(port, b"S", timeout)
        finally:
            port.close()
