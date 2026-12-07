"""Where a robot's bytes go: the serial port of its OCU's ESP32, or a simulated robot.

Both give the same two calls, so nothing above this file knows which one it has:
    read()        bytes that arrived since the last call ("" if none), never waits
    write(blob)   send one packet cycle
"""

from link.sim import SimRobot

ESP32_BAUD = 115200
SIM = "sim"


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
