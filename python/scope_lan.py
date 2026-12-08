
from __future__ import annotations

import math
import re
import socket
import time


SCOPE_MODEL = "SDS2202X-E"
SCOPE_PORT = 5025
VOLT_SCALES = (0.2, 0.5, 1.0)
CENTER_VOLTS = 1.25
SECONDS_PER_DIV = 0.05
_TIMEOUT = 2.0
_MAX_REPLY = 1024
_HEADERS = {
    "ATTN": "ATTENUATION", "CPL": "COUPLING", "OFST": "OFFSET",
    "TDIV": "TIME_DIV", "TRA": "TRACE", "TRMD": "TRIG_MODE",
    "VDIV": "VOLT_DIV", "XYDS": "XY_DISPLAY",
}
_NUMBER_AND_UNIT = re.compile(
    r"([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)\s*([A-Za-z]*)\Z"
)


class ScopeError(RuntimeError):


    def _read_value(query, command: str) -> str:
        reply = query(command + "?").strip()
        prefix, _, key = command.rpartition(":")
        long_header = (prefix + ":" if prefix else "") + _HEADERS[key]
        tokens = reply.split(maxsplit=1)
        if len(tokens) == 2 and tokens[0].upper() in (command, long_header):
            return tokens[1]
        return reply


    def _expect_number(values: dict, command: str, expected: float, units: dict) -> None:
        raw = values[command]
        match = _NUMBER_AND_UNIT.fullmatch(raw)
        if match:
            magnitude, unit = match.groups()
            if unit.upper() in units and math.isclose(
                float(magnitude) * units[unit.upper()], expected,
                rel_tol=0.005, abs_tol=0.0005,
            ):
                return
        raise ScopeError(f"Scope did not confirm {command}: {raw!r} (expected {expected:g}).")


    def apply_xy_preset(query, write, *, volts_per_div: float = 0.2) -> dict:
        
        if volts_per_div not in VOLT_SCALES:
            raise ScopeError("Choose 0.2, 0.5, or 1 V/div for the XY display.")

        identity = query("*IDN?")
        fields = [field.strip().upper() for field in identity.split(",")]
        if len(fields) < 2 or fields[0] not in ("SIGLENT", "SIGLENT TECHNOLOGIES") or fields[1] != SCOPE_MODEL:
            raise ScopeError(f"Expected a Siglent {SCOPE_MODEL}, but received {identity!r}.")

        for channel in (1, 2):
            coupling = _read_value(query, f"C{channel}:CPL")
            if coupling.upper() != "D1M":
                raise ScopeError(f"Set scope CH{channel} to DC coupling and 1 MΩ input before setup.")

        for channel in (1, 2):
            for setting in ("TRA ON", "ATTN 1", f"VDIV {volts_per_div:g}V", f"OFST {-CENTER_VOLTS:g}V"):
                write(f"C{channel}:{setting}")
        write(f"TDIV {SECONDS_PER_DIV:g}S")
        write("TRMD AUTO")
        write("XYDS ON")
        time.sleep(0.15)

        commands = ["XYDS", "TDIV", "TRMD"]
        for channel in (1, 2):
            commands.extend(f"C{channel}:{setting}" for setting in ("CPL", "TRA", "ATTN", "VDIV", "OFST"))
        values = {command: _read_value(query, command) for command in commands}
        for command, expected in (("XYDS", "ON"), ("TRMD", "AUTO"),
                                ("C1:CPL", "D1M"), ("C2:CPL", "D1M"),
                                ("C1:TRA", "ON"), ("C2:TRA", "ON")):
            if values[command].upper() != expected:
                raise ScopeError(f"Scope did not confirm {command}: {values[command]!r} (expected {expected}).")
        volts = {"": 1, "V": 1, "MV": 1e-3, "UV": 1e-6}
        for channel in (1, 2):
            _expect_number(values, f"C{channel}:ATTN", 1, {"": 1, "X": 1})
            _expect_number(values, f"C{channel}:VDIV", volts_per_div, volts)
            _expect_number(values, f"C{channel}:OFST", -CENTER_VOLTS, volts)
        _expect_number(values, "TDIV", SECONDS_PER_DIV, {"": 1, "S": 1, "MS": 1e-3, "US": 1e-6})
        return {
            "identity": identity, "model": SCOPE_MODEL, "xy": True,
            "volts_per_div": volts_per_div, "center": CENTER_VOLTS,
            "tdiv": SECONDS_PER_DIV, "readback": values,
        }


    def configure_scope(host: str, *, volts_per_div: float = 0.2) -> dict:
        
        host = host.strip()
        if not host or any(character.isspace() for character in host) or "/" in host:
            raise ScopeError("Enter the scope IP address or hostname without a protocol or port.")
        if volts_per_div not in VOLT_SCALES:
            raise ScopeError("Choose 0.2, 0.5, or 1 V/div for the XY display.")

        try:
            with socket.create_connection((host, SCOPE_PORT), timeout=_TIMEOUT) as connection:
                with connection.makefile("rb") as incoming:
                    def write(command: str) -> None:
                        connection.sendall((command + "\n").encode("ascii"))

                    def query(command: str) -> str:
                        write(command)
                        try:
                            reply = incoming.readline(_MAX_REPLY + 1)
                        except TimeoutError as error:
                            raise ScopeError(f"Scope did not reply to {command} at {host}:{SCOPE_PORT}.") from error
                        if not reply.endswith(b"\n") or len(reply) > _MAX_REPLY:
                            raise ScopeError(f"Incomplete or oversized reply to {command} from the scope.")
                        try:
                            return reply.decode("ascii").strip()
                        except UnicodeDecodeError as error:
                            raise ScopeError(f"Scope reply to {command} was not SCPI text.") from error

                    return apply_xy_preset(query, write, volts_per_div=volts_per_div)
        except OSError as error:
            raise ScopeError(
                f"Cannot communicate with the scope at {host}:{SCOPE_PORT}. "
                "Check its LAN cable, IP address, and network."
            ) from error
