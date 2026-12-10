"""Where a robot's bytes go: the serial port of its OCU's ESP32, or a simulated robot. Also finds
the robots paired over Bluetooth.

Both give the same two calls, so nothing above this file knows which one it has:
    read()        bytes that arrived since the last call ("" if none), never waits
    write(blob)   send one packet cycle
"""

import re
import sys
import time

from link.sim import SimRobot

ESP32_BAUD = 115200
# A Bluetooth COM port blocks a write while the link to the ESP32 is stalled (weak signal, a stuck
# connection). Without a limit the 110 ms loop froze inside write(): 2026-12-09 on 1365, the LCD
# stopped, keys and Stop did nothing, and closing the window hung. Now the write gives up, the
# cycle is skipped, and the loop keeps reading telemetry and taking Stop.
WRITE_TIMEOUT_S = 0.2
SKIP_AFTER_STALL_S = 0.5    # after a stalled write, skip writes this long, so the loop stays on time
STALL_HELP = ("Bluetooth stalled: laptop commands are not getting through to the ESP32. Move the "
              "laptop closer to the OCU, or power-cycle the OCU, or use its USB cable")


class GuardedWrite:
    """A port's write that gives up instead of freezing the loop when the link stalls.
    stalled(): how many cycles were not sent since the last call."""

    def __init__(self, write, clock=time.monotonic):
        self._write = write
        self._clock = clock
        self._skip_until = 0.0
        self._stalls = 0
        self._always_try = False

    def always_try(self) -> None:
        """From now on, try every write (each can still time out): for the rest frames at shutdown."""
        self._always_try = True

    def __call__(self, blob: bytes) -> None:
        import serial
        if not self._always_try and self._clock() < self._skip_until:
            self._stalls += 1
            return
        try:
            self._write(blob)
        except serial.SerialTimeoutException:
            self._stalls += 1
            self._skip_until = self._clock() + SKIP_AFTER_STALL_S

    def stalled(self) -> int:
        n, self._stalls = self._stalls, 0
        return n
SIM = "sim"
ROBOT_PREFIX = "OCU-"       # the ESP32's Bluetooth name: OCU-<ROBOT_ID>


class SerialPort:
    """The ESP32 in a robot's OCU, over USB or its Bluetooth COM port."""

    def __init__(self, name: str, baud: int = ESP32_BAUD):
        import serial
        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate, self.ser.timeout = name, baud, 0
        self.ser.write_timeout = WRITE_TIMEOUT_S
        self.ser.dtr = False   # no auto-reset of the ESP32 when the port opens
        self.ser.rts = False
        self.ser.open()
        self.ser.reset_input_buffer()
        self._write = GuardedWrite(self.ser.write)
        self.stalled = self._write.stalled
        self.always_try = self._write.always_try

    def read(self) -> bytes:
        waiting = self.ser.in_waiting
        return self.ser.read(waiting) if waiting else b""

    def write(self, blob: bytes) -> None:
        self._write(blob)

    def close(self) -> None:
        self.ser.close()


def open_port(spec: str, baud: int = ESP32_BAUD):
    """"sim" gives a simulated robot; anything else is a COM port name."""
    return SimRobot() if spec == SIM else SerialPort(spec, baud)


def find_robots() -> dict[str, str]:
    """Every paired Bluetooth device named OCU-<id>, as {id: COM port}. Windows only; opens nothing.

    Windows puts a paired device's address in its COM port's hardware ID (…&704BCA838ACA_C00000000)
    and keeps the device's name under that address in the registry.
    """
    if sys.platform != "win32":
        return {}
    from serial.tools import list_ports
    robots = {}
    for port in list_ports.comports():
        address = re.search(r"&([0-9A-F]{12})_", port.hwid or "", re.IGNORECASE)
        if address and address.group(1).strip("0"):
            name = _bluetooth_name(address.group(1).lower())
            if name.startswith(ROBOT_PREFIX):
                robots[name[len(ROBOT_PREFIX):]] = port.device
    return dict(sorted(robots.items()))


def _bluetooth_name(address: str) -> str:
    import winreg
    key = rf"SYSTEM\CurrentControlSet\Services\BTHPORT\Parameters\Devices\{address}"
    try:
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, key) as k:
            raw, _ = winreg.QueryValueEx(k, "Name")
    except OSError:
        return ""
    return bytes(raw).split(b"\0")[0].decode("utf-8", errors="replace")
