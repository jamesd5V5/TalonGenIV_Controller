"""The vehicle interface: the only code that turns a command into radio bytes.

frame       Command (rates, 127 = stop) and the ASCII command frame
packet      radio-line packets: envelope, counter, CRC-16/XMODEM, binary copies, start-up messages
robot       RadioLink: one robot's session, writes packet cycles, reads telemetry and the ESP32's status
drive_lock  reference for the ESP32's boot drive lock (tested here, checked on the ESP32 at boot)
port        where a robot's bytes go: its OCU's ESP32 over serial, or a simulated robot
sim         a simulated robot for running the fleet without hardware
"""
