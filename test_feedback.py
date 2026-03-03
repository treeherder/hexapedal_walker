#!/usr/bin/env python3
"""
Hexapod Sensor Suite - Data streaming utility
Reads IMU (accel, mag, gyro) and ADC feedback data
Auto-detects hexapod via USB VID:PID 0x16c0:0x27dd
"""

import serial
import serial.tools.list_ports
import time
import sys
import subprocess

HEXAPOD_VID = 0x16c0
HEXAPOD_PID = 0x27dd
HEXAPOD_PRODUCT = "Crawler Chassis"

def read_response(ser, timeout=1.0):
    """Read response from serial port with timeout"""
    lines = []
    end_time = time.time() + timeout
    while time.time() < end_time:
        if ser.in_waiting:
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            if line:
                lines.append(line)
        else:
            time.sleep(0.01)
    return '\n'.join(lines) if lines else None

def sensor_stream_mode(ser):
    """Sensor streaming mode - displays continuous IMU and ADC data"""
    print("\n=== Sensor Streaming Mode ===")
    print("Press 's' to START streaming...")
    
    # Toggle streaming on
    ser.write(b's')
    time.sleep(0.1)
    
    print("Streaming sensor data...")
    print("Format: A:ax,ay,az M:mx,my,mz G:gx,gy,gz F:ch0,ch1,ch2")
    print("Press Ctrl+C to stop\n")
    
    try:
        line_count = 0
        while True:
            if ser.in_waiting:
                line = ser.readline().decode('utf-8', errors='ignore').strip()
                if line:
                    print(line)
                    line_count += 1
            time.sleep(0.01)
    except KeyboardInterrupt:
        print("\n\nStopping sensor stream...")
        # Toggle streaming off
        ser.write(b's')
        time.sleep(0.1)
        print(f"Captured {line_count} sensor readings")

def find_hexapod():
    """Auto-detect hexapod USB serial port"""
    ports = serial.tools.list_ports.comports()
    
    for port in ports:
        if port.vid == HEXAPOD_VID and port.pid == HEXAPOD_PID:
            return port
    
    return None

def verify_with_dmesg(port_info):
    """Verify device identity using dmesg"""
    try:
        result = subprocess.run(['dmesg'], capture_output=True, text=True, timeout=2)
        dmesg_lines = result.stdout.split('\n')
        
        # Look for recent mentions of the product name
        for line in reversed(dmesg_lines[-100:]):  # Check last 100 lines
            if HEXAPOD_PRODUCT in line and 'cdc_acm' in line.lower():
                return True
        
        # If product name found anywhere, still accept
        for line in reversed(dmesg_lines[-100:]):
            if HEXAPOD_PRODUCT in line:
                return True
                
    except (subprocess.TimeoutExpired, FileNotFoundError):
        pass  # dmesg not available or timed out, skip verification
    
    return None  # Unable to verify (not False, just unknown)

def main():
    print("=== Hexapod Feedback Test ===")
    print("Auto-detecting hexapod USB device...")
    print(f"Looking for VID:PID {HEXAPOD_VID:04x}:{HEXAPOD_PID:04x} ({HEXAPOD_PRODUCT})\n")
    
    # Auto-detect with retry
    port_info = None
    for attempt in range(3):
        port_info = find_hexapod()
        if port_info:
            break
        if attempt < 2:
            print(f"Device not found, retrying in 2s... ({attempt+1}/3)")
            time.sleep(2)
    
    if not port_info:
        print("❌ Hexapod not found!")
        print("\nTroubleshooting:")
        print("  1. Check USB cable is connected")
        print("  2. Verify board is powered (LED on?)")
        print("  3. Flash firmware with: dfu-util -a 0 -s 0x08000000:leave -D hexapod.bin")
        print("  4. Check permissions: sudo usermod -a -G dialout $USER (then logout/login)")
        print("\nAvailable USB serial devices:")
        for p in serial.tools.list_ports.comports():
            print(f"  {p.device}: VID:PID {p.vid:04x}:{p.pid:04x} - {p.product or 'Unknown'}")
        return 1
    
    port = port_info.device
    print(f"✓ Found hexapod at: {port}")
    print(f"  Device: {port_info.product or 'Unknown'}")
    print(f"  Manufacturer: {port_info.manufacturer or 'Unknown'}")
    print(f"  Serial: {port_info.serial_number or 'Unknown'}")
    
    # Verify with dmesg if available
    dmesg_check = verify_with_dmesg(port_info)
    if dmesg_check is True:
        print(f"✓ Verified via dmesg: {HEXAPOD_PRODUCT}")
    elif dmesg_check is False:
        print(f"⚠ Warning: Device found but dmesg verification failed")
    
    print(f"\nConnecting to {port}...")
    
    try:
        ser = serial.Serial(port, 115200, timeout=1)
        time.sleep(0.5)  # Wait for connection
        
        print("Connected! Reading startup messages...\n")
        
        # Read initial messages
        for _ in range(10):
            if ser.in_waiting:
                line = ser.readline().decode('utf-8', errors='ignore').strip()
                if line:
                    print(line)
        
        print("\nCommands:")
        print("  s - Start/stop sensor streaming (continuous)")
        print("  h - Show help on device")
        print("  q - Quit")
        print()
        
        # Auto-start sensor streaming
        print("Starting sensor stream automatically...")
        sensor_stream_mode(ser)
        print()
        
        while True:
            try:
                cmd = input("Enter command (s=stream, h=help, q=quit): ").strip().lower()
            except EOFError:
                print("\nEOF received, exiting...")
                break
            
            if cmd == 'q':
                print("Exiting...")
                break
            elif cmd == 's':
                # Enter sensor streaming mode
                sensor_stream_mode(ser)
            elif cmd == 'h':
                try:
                    ser.write(b'h')
                    time.sleep(0.1)
                    response = read_response(ser, timeout=1.0)
                    if response:
                        print(response)
                except serial.SerialException as e:
                    print(f"⚠ Communication error: {e}")
                    print("Device may have been disconnected. Reconnect and restart.")
                    break
            else:
                print("Invalid command. Use: s (stream), h (help), or q (quit)")
        
        ser.close()
        
    except serial.SerialException as e:
        print(f"❌ Connection error: {e}")
        print("\nThe device was detected but connection failed.")
        print("This may be a permissions issue.")
        print("Try: sudo usermod -a -G dialout $USER")
        print("Then logout and login again.")
        return 1
    except KeyboardInterrupt:
        print("\n\nInterrupted by user")
        return 0

if __name__ == '__main__':
    sys.exit(main())
