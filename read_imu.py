#!/usr/bin/env python3
"""
GY-80 IMU Data Reader
Reads sensor data from STM32F401 via USB serial
"""

import serial
import serial.tools.list_ports
import sys
import time

def find_stm32_port():
    """Automatically find STM32 USB serial port"""
    ports = serial.tools.list_ports.comports()
    
    for port in ports:
        # Look for STM32 VID:PID or device description
        if port.vid == 0x16c0 and port.pid == 0x27dd:
            return port.device
        if 'STM32' in port.description or 'Hexapod' in port.description:
            return port.device
    
    return None

def main():
    # Try to auto-detect port
    port = find_stm32_port()
    
    if not port:
        print("STM32 device not found. Available ports:")
        for p in serial.tools.list_ports.comports():
            print(f"  {p.device} - {p.description}")
        
        if len(sys.argv) > 1:
            port = sys.argv[1]
            print(f"\nUsing manually specified port: {port}")
        else:
            print("\nUsage: python3 read_imu.py [/dev/ttyACM0]")
            sys.exit(1)
    else:
        print(f"Found STM32 at: {port}")
    
    try:
        # Open serial port
        ser = serial.Serial(port, 115200, timeout=1)
        print(f"Connected to {port} at 115200 baud")
        print("Reading sensor data... (Ctrl+C to exit)\n")
        
        # Give it a moment to initialize
        time.sleep(0.5)
        
        while True:
            try:
                # Read line from serial
                line = ser.readline().decode('utf-8', errors='ignore').strip()
                
                if line:
                    print(line)
                    
            except UnicodeDecodeError:
                # Skip invalid UTF-8 data
                pass
                
    except serial.SerialException as e:
        print(f"Error opening serial port: {e}")
        print("Make sure:")
        print("  1. The board is connected via USB")
        print("  2. The firmware is flashed and running")
        print("  3. You have permission to access the serial port")
        print("     Run: sudo usermod -a -G dialout $USER")
        print("     Then log out and back in")
        sys.exit(1)
        
    except KeyboardInterrupt:
        print("\n\nExiting...")
        ser.close()
        sys.exit(0)

if __name__ == "__main__":
    main()
