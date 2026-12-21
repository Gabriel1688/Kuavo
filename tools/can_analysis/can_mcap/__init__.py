"""Convert bus-analyser CSV captures of the Kuavo CAN buses into one MCAP file.

The frame layouts decoded here are copies of the robot's own:
lib/imu/ImuReader.cpp, lib/motor/Motor.cpp, lib/motor/DmFrame.h and
lib/motor/Common.h. Change them together.
"""

__version__ = "0.1.0"
