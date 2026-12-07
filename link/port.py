"""Where a robot's bytes go: the serial port of its OCU's ESP32, or a simulated robot. Also finds
the robots paired over Bluetooth.

Both give the same two calls, so nothing above this file knows which one it has:
    read()        bytes that arrived since the last call ("" if none), never waits
    write(blob)   send one packet cycle
"""

import re
import sys

from link.sim import SimRobot

ESP32_BAUD = 115200
SIM = "sim"
ROBOT_PREFIX = "OCU-"       # the ESP32's Bluetooth name: OCU-<ROBOT_ID>


class SerialPort:
    """The ESP32 in a robot's OCU, over USB or its Bluetooth COM port."""

    def __init__(self, name: str, baud: int = ESP32_BAUD):
        import serial
        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate, self.ser.timeout = name, baud, 0
        self.ser.dtr = False   # no auto-reset of the ESP32 when the port opens
        self.ser.rts = False
        self.ser.open()
        self.ser.reset_input_buffer()

    def read(self) -> bytes:
        waiting = self.ser.in_waiting
        return self.ser.read(waiting) if waiting else b""

    def write(self, blob: bytes) -> None:
        self.ser.write(blob)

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
