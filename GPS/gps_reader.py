#!/usr/bin/env python3
"""u-blox USB GPS mouse reader (NMEA 0183 over USB serial).

The GPS sends a burst of NMEA sentences once a second. Only RMC is used:
it has both the ground speed and whether the receiver has a satellite fix.
Sentences are checksum-verified, so a garbled one is dropped rather than
turned into a wrong speed.

read_frame() returns one frame per RMC sentence. If the GPS stays connected
but stops sending RMC, it returns a frame marked "no fix" instead of
nothing, so the ground station is told the speed is gone within seconds
rather than left showing the last one.

The GPS has no USB serial number, so it is found by u-blox's USB vendor ID
rather than a hard-coded /dev/serial/by-id/ path.
"""

import re
import time

import serial
from serial.tools import list_ports


UBLOX_USB_VID = 0x1546

# Seconds without a valid RMC before the speed is considered lost. RMC
# normally arrives every second, so this rides out a dropped sentence or two.
SILENCE_TIMEOUT = 3.0

DIAGNOSTIC_INTERVAL = 5.0

_SENTENCE = re.compile(r"\$([^*]+)\*([0-9A-Fa-f]{2})")


def find_gps_port():
    """Serial port of the first connected u-blox USB GPS."""
    for port in list_ports.comports():
        if port.vid == UBLOX_USB_VID:
            return port.device
    raise RuntimeError(
        "No u-blox USB GPS found. Is it plugged in? For a different GPS, "
        "pass --gps-port."
    )


def parse_rmc(line):
    """Return {"status": str, "speed_knots": str} for a valid RMC sentence
    from any satellite system (GPRMC, GNRMC, ...), else None."""
    match = _SENTENCE.fullmatch(line)
    if match is None:
        return None
    body, expected = match.groups()
    checksum = 0
    for byte in body.encode("ascii"):
        checksum ^= byte
    if checksum != int(expected, 16):
        return None

    parts = body.split(",")
    if len(parts[0]) != 5 or not parts[0].endswith("RMC") or len(parts) < 8:
        return None
    # Field 2: A = valid fix, V = no fix. Field 7: ground speed in knots.
    return {"status": parts[2], "speed_knots": parts[7]}


class GPSReader:
    def __init__(self, port=None, baud=9600):
        self.port = port or find_gps_port()
        self.serial = serial.Serial(port=self.port, baudrate=baud, timeout=1)
        self.serial.reset_input_buffer()
        print(f"[gps-reader] Reading GPS on {self.port}", flush=True)
        self._last_frame = time.monotonic()
        # Diagnostic-only counters.
        self._fixes = 0
        self._no_fixes = 0
        self._silences = 0
        self._last_report = time.monotonic()

    def read_frame(self):
        """Block until the next RMC sentence, or until the GPS has been
        silent for SILENCE_TIMEOUT. Returns {"status": str,
        "speed_knots": str, "rx_timestamp": float}."""
        while True:
            raw = self.serial.readline()
            now = time.monotonic()
            rmc = parse_rmc(raw.decode("ascii", errors="ignore").strip())

            if rmc is not None:
                if rmc["status"] == "A":
                    self._fixes += 1
                else:
                    self._no_fixes += 1
            elif now - self._last_frame >= SILENCE_TIMEOUT:
                self._silences += 1
                rmc = {"status": "V", "speed_knots": ""}

            self._report(now)
            if rmc is not None:
                self._last_frame = now
                return {**rmc, "rx_timestamp": time.time()}

    def _report(self, now):
        if now - self._last_report < DIAGNOSTIC_INTERVAL:
            return
        silent = (f", no RMC data for {SILENCE_TIMEOUT:.0f}s "
                  f"x{self._silences}" if self._silences else "")
        print(f"[gps-reader] alive: {self._fixes} with fix, "
              f"{self._no_fixes} waiting for satellite fix in last "
              f"{now - self._last_report:.0f}s{silent}", flush=True)
        self._fixes = 0
        self._no_fixes = 0
        self._silences = 0
        self._last_report = now

    def close(self):
        if self.serial.is_open:
            self.serial.close()
