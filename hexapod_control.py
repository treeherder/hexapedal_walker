#!/usr/bin/env python3
"""
Hexapod Robot Control System
Main control software for the hexapod robot

This script communicates with the STM32F401 locomotion controller
and handles high-level planning, pathfinding, and decision making.

Binary Protocol Specification:
- Fixed-size packets with CRC8 error checking
- Binary encoding using scaled integers (fast parsing on STM32)
- Packet format: [START:0xAA][CMD_ID][PAYLOAD...][CRC8]
- Commands use minimal bandwidth (3-10 bytes per packet)
"""

import serial
import serial.tools.list_ports
import time
import sys
import struct

# Protocol constants
PACKET_START = 0xAA

# Command IDs
CMD_MOVE = 0x01
CMD_SET_GAIT = 0x02
CMD_STOP = 0x03
CMD_GET_STATUS = 0x04
CMD_CALIBRATE = 0x05

# Response IDs
RESP_STATUS = 0x80

# Velocity scale factor (±1000 = ±1.0)
VELOCITY_SCALE = 1000.0


def crc8(data):
    """Calculate CRC-8 checksum (polynomial 0x07)
    
    Args:
        data: bytes to checksum
        
    Returns:
        int: CRC-8 checksum value
    """
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = (crc << 1) ^ 0x07
            else:
                crc <<= 1
            crc &= 0xFF  # Keep it as 8-bit
    return crc


class HexapodController:
    """Main hexapod robot controller with binary protocol"""
    
    def __init__(self, port=None, baudrate=115200):
        """Initialize hexapod controller
        
        Args:
            port: Serial port (auto-detected if None)
            baudrate: Serial communication speed
        """
        self.port = port or self._find_stm32_port()
        self.baudrate = baudrate
        self.serial = None
        
        if not self.port:
            raise RuntimeError("STM32 device not found")
    
    def _find_stm32_port(self):
        """Auto-detect STM32 USB serial port"""
        ports = serial.tools.list_ports.comports()
        
        for port in ports:
            if port.vid == 0x16c0 and port.pid == 0x27dd:
                return port.device
            if 'STM32' in port.description or 'Hexapod' in port.description:
                return port.device
        
        return None
    
    def connect(self):
        """Connect to the STM32 controller"""
        try:
            self.serial = serial.Serial(self.port, self.baudrate, timeout=1)
            print(f"Connected to {self.port} at {self.baudrate} baud")
            time.sleep(1)  # Wait for connection to stabilize
            return True
        except serial.SerialException as e:
            print(f"Error connecting: {e}")
            return False
    
    def disconnect(self):
        """Disconnect from controller"""
        if self.serial and self.serial.is_open:
            self.serial.close()
            print("Disconnected")
    
    def _encode_packet(self, cmd_id, payload=b''):
        """Encode a command packet with CRC
        
        Args:
            cmd_id: Command ID byte
            payload: Command payload bytes
            
        Returns:
            bytes: Complete packet with start marker and CRC
        """
        packet = bytes([PACKET_START, cmd_id]) + payload
        crc = crc8(packet[1:])  # CRC of CMD_ID + PAYLOAD
        return packet + bytes([crc])
    
    def _decode_status(self, data):
        """Decode binary status response
        
        Args:
            data: Raw packet data
            
        Returns:
            dict: Decoded status information or None if invalid
        """
        if len(data) < 17:  # START + RESP_ID + 13 bytes payload + CRC
            return None
            
        if data[0] != PACKET_START or data[1] != RESP_STATUS:
            return None
        
        # Verify CRC
        crc_received = data[-1]
        crc_calculated = crc8(data[1:-1])
        if crc_received != crc_calculated:
            return None
        
        # Decode payload
        try:
            # Battery voltage (u16, millivolts)
            battery_mv = struct.unpack('<H', data[2:4])[0]
            battery_voltage = battery_mv / 1000.0
            
            # IMU angles (i16, scaled by 1000)
            roll_raw, pitch_raw, yaw_raw = struct.unpack('<hhh', data[4:10])
            roll = roll_raw / 1000.0
            pitch = pitch_raw / 1000.0
            yaw = yaw_raw / 1000.0
            
            # Altitude (i16, centimeters)
            altitude_cm = struct.unpack('<h', data[10:12])[0]
            altitude = altitude_cm / 100.0
            
            # Servo errors and flags
            servo_errors = struct.unpack('<H', data[12:14])[0]
            temperature = struct.unpack('b', data[14:15])[0]  # signed
            status_flags = data[15]
            
            return {
                'battery_voltage': battery_voltage,
                'imu': {
                    'roll': roll,
                    'pitch': pitch,
                    'yaw': yaw,
                },
                'altitude': altitude,
                'servo_errors': servo_errors,
                'temperature': temperature,
                'status_flags': status_flags,
            }
        except struct.error:
            return None
    
    def read_status(self):
        """Read and decode status packet from STM32
        
        Returns:
            dict: Status data or None if no valid packet
        """
        if not self.serial or not self.serial.is_open:
            return None
        
        # Look for status packets
        while self.serial.in_waiting > 0:
            # Search for start marker
            byte = self.serial.read(1)
            if byte and byte[0] == PACKET_START:
                # Check if it's a status response
                cmd_byte = self.serial.read(1)
                if cmd_byte and cmd_byte[0] == RESP_STATUS:
                    # Read rest of status packet (15 more bytes)
                    rest = self.serial.read(15)
                    if len(rest) == 15:
                        packet = byte + cmd_byte + rest
                        return self._decode_status(packet)
        
        return None
    
    def move(self, forward=0.0, lateral=0.0, rotation=0.0):
        """Command robot movement using binary protocol
        
        Args:
            forward: Forward/backward velocity (-1.0 to 1.0)
            lateral: Left/right velocity (-1.0 to 1.0)
            rotation: Rotation velocity (-1.0 to 1.0)
        """
        # Clamp values to valid range
        forward = max(-1.0, min(1.0, forward))
        lateral = max(-1.0, min(1.0, lateral))
        rotation = max(-1.0, min(1.0, rotation))
        
        # Convert to scaled integers
        forward_int = int(forward * VELOCITY_SCALE)
        lateral_int = int(lateral * VELOCITY_SCALE)
        rotation_int = int(rotation * VELOCITY_SCALE)
        
        # Pack as little-endian signed 16-bit integers
        payload = struct.pack('<hhh', forward_int, lateral_int, rotation_int)
        
        # Encode and send packet
        packet = self._encode_packet(CMD_MOVE, payload)
        
        if self.serial and self.serial.is_open:
            self.serial.write(packet)
            print(f"Move: fwd={forward:.2f} lat={lateral:.2f} rot={rotation:.2f} [{len(packet)}B]")
    
    def stop(self):
        """Emergency stop using binary protocol"""
        packet = self._encode_packet(CMD_STOP)
        
        if self.serial and self.serial.is_open:
            self.serial.write(packet)
            print(f"STOP command sent [{len(packet)}B]")
    
    def set_gait(self, gait_type):
        """Set walking gait pattern using binary protocol
        
        Args:
            gait_type: 0=tripod, 1=wave, 2=ripple
        """
        payload = bytes([gait_type])
        packet = self._encode_packet(CMD_SET_GAIT, payload)
        
        if self.serial and self.serial.is_open:
            self.serial.write(packet)
            print(f"Gait set to: {gait_type} [{len(packet)}B]")
    
    def get_status(self):
        """Request status from STM32 using binary protocol"""
        packet = self._encode_packet(CMD_GET_STATUS)
        
        if self.serial and self.serial.is_open:
            self.serial.write(packet)
            # Wait briefly for response
            time.sleep(0.01)
            return self.read_status()
        return None
    
    def calibrate(self):
        """Run calibration routine using binary protocol"""
        packet = self._encode_packet(CMD_CALIBRATE)
        
        if self.serial and self.serial.is_open:
            self.serial.write(packet)
            print(f"Calibration started [{len(packet)}B]")


def main():
    """Main control loop example"""
    print("=" * 50)
    print("Hexapod Robot Control System")
    print("=" * 50)
    
    # Initialize controller
    try:
        hexapod = HexapodController()
        print(f"Found hexapod controller at: {hexapod.port}")
    except RuntimeError as e:
        print(f"Error: {e}")
        print("\nAvailable ports:")
        for p in serial.tools.list_ports.comports():
            print(f"  {p.device} - {p.description}")
        sys.exit(1)
    
    # Connect
    if not hexapod.connect():
        sys.exit(1)
    
    try:
        print("\nReading sensor data... (Ctrl+C to exit)")
        print("Commands: [w]forward [s]back [a]left [d]right [q]rotate-left [e]rotate-right [space]stop\n")
        
        # Main loop
        while True:
            # Request and read status
            status = hexapod.get_status()
            if status:
                print(f"Battery: {status['battery_voltage']:.2f}V | "
                      f"IMU: R={status['imu']['roll']:.2f} P={status['imu']['pitch']:.2f} Y={status['imu']['yaw']:.2f} | "
                      f"Alt: {status['altitude']:.1f}m | "
                      f"Temp: {status['temperature']}°C")
            
            time.sleep(0.1)
            
            # TODO: Add keyboard input for movement control
            # TODO: Add autonomous navigation logic
            # TODO: Add obstacle detection
            # TODO: Add path planning
            
    except KeyboardInterrupt:
        print("\n\nShutting down...")
        hexapod.stop()
        hexapod.disconnect()
        sys.exit(0)


if __name__ == "__main__":
    main()
