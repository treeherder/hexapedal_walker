# Communication Protocol Specification

## Overview

Efficient binary protocol designed for low-bandwidth, low-latency communication between the main computer and STM32F401 locomotion controller.

## Design Goals

1. **Minimal bandwidth usage** - Binary encoding with scaled integers
2. **Fast parsing** - No float parsing, fixed packet sizes, simple state machine
3. **Error detection** - CRC8 checksums on all packets
4. **Deterministic** - Fixed packet lengths for predictable processing
5. **Low overhead** - Minimal CPU usage on STM32 side

## Protocol Format

All packets follow this structure:

```
[START] [CMD_ID] [PAYLOAD...] [CRC8]
```

- **START**: 0xAA - Packet start marker (1 byte)
- **CMD_ID**: Command/Response identifier (1 byte)
- **PAYLOAD**: Command-specific data (0-N bytes, fixed per command)
- **CRC8**: Checksum of CMD_ID + PAYLOAD (1 byte, polynomial 0x07)

## Command Packets (Host → STM32)

### Move Command (0x01)
Controls robot velocity in 3 axes.

**Packet Size**: 10 bytes

```
[0xAA] [0x01] [FWD_L] [FWD_H] [LAT_L] [LAT_H] [ROT_L] [ROT_H] [CRC8]
```

- **Forward**: i16 little-endian, range -1000 to +1000 (maps to -1.0 to +1.0)
- **Lateral**: i16 little-endian, range -1000 to +1000
- **Rotation**: i16 little-endian, range -1000 to +1000

**Efficiency**: 10 bytes vs 20-30 bytes for ASCII text version

### Set Gait Command (0x02)
Changes the walking gait pattern.

**Packet Size**: 4 bytes

```
[0xAA] [0x02] [GAIT_TYPE] [CRC8]
```

- **Gait Type**: u8 (0=tripod, 1=wave, 2=ripple, etc.)

### Stop Command (0x03)
Emergency stop - halts all movement immediately.

**Packet Size**: 3 bytes

```
[0xAA] [0x03] [CRC8]
```

### Get Status Command (0x04)
Requests status information from robot.

**Packet Size**: 3 bytes

```
[0xAA] [0x04] [CRC8]
```

### Calibrate Command (0x05)
Initiates servo calibration routine.

**Packet Size**: 3 bytes

```
[0xAA] [0x05] [CRC8]
```

## Response Packets (STM32 → Host)

### Status Response (0x80)
Returns comprehensive robot status.

**Packet Size**: 17 bytes

```
[0xAA] [0x80] [BATTERY_L] [BATTERY_H] [ROLL_L] [ROLL_H] [PITCH_L] [PITCH_H] 
[YAW_L] [YAW_H] [ALT_L] [ALT_H] [ERR_L] [ERR_H] [TEMP] [FLAGS] [CRC8]
```

**Fields**:
- **Battery**: u16 (millivolts, 0-65535 = 0.0-65.5V)
- **Roll**: i16 (milliradians × 1000, ±32.767 rad)
- **Pitch**: i16 (milliradians × 1000)
- **Yaw**: i16 (milliradians × 1000)
- **Altitude**: i16 (centimeters, ±327.67m)
- **Servo Errors**: u16 bitmap (bit per servo)
- **Temperature**: i8 (degrees Celsius)
- **Status Flags**: u8 bitmap (various status bits)

**Efficiency**: 17 bytes vs 60-100+ bytes for ASCII/JSON format

## Bandwidth Comparison

### Text-Based Protocol (Old):
```
Command: "M 0.500 -0.300 0.100\n"  = 23 bytes
Status:  "BAT:12.3,R:0.05,P:-0.02,Y:1.57,A:25.3,E:0,T:28,F:0x01\n" = ~60 bytes
Total per cycle: ~83 bytes
```

### Binary Protocol (New):
```
Command: [AA 01 F4 01 D4 FE 64 00 CRC]  = 10 bytes
Status:  [AA 80 ...17 bytes total...]    = 17 bytes
Total per cycle: 27 bytes
```

**Bandwidth Reduction**: 67% less data (83 → 27 bytes per request/response cycle)

## Processing Overhead Comparison

### Text Protocol:
- Float parsing (3× `atof()` calls) - **SLOW** on ARM Cortex-M without FPU helpers
- String scanning and validation
- ASCII to number conversions
- Variable packet lengths require buffering

### Binary Protocol:
- Fixed-size packets - **no buffering needed**
- Simple integer unpacking - **very fast**
- No float conversion - **direct integer scaling**
- CRC calculation - **minimal overhead** (~50 cycles for 10 bytes)

**Processing Time Estimate**:
- Text: ~5000-10000 CPU cycles
- Binary: ~200-500 CPU cycles

**Processing Speed**: ~20x faster parsing on STM32

## Error Detection

**CRC-8 with polynomial 0x07**:
- Detects all single-bit errors
- Detects all double-bit errors
- Detects burst errors up to 8 bits
- ~99.6% detection rate for random errors

## Implementation Notes

### STM32 Side (Rust)
- State machine with two states: WaitingForStart, ReceivingPacket
- Byte-by-byte processing in UART interrupt
- Zero-copy parsing directly from receive buffer
- Fast integer scaling: `velocity = (raw_value as f32) / 1000.0`

### Host Side (Python)
- `struct.pack()` for efficient encoding
- `struct.unpack()` for decoding
- Matching CRC8 implementation
- Simple packet framing

## Future Enhancements

Potential additions without breaking existing protocol:

1. **Extended Status** (0x81) - Additional sensor data (magnetometer, linear acceleration)
2. **Individual Servo Control** (0x10) - Direct servo position commands
3. **Configuration** (0x20) - Set parameters (PID gains, limits, etc.)
4. **Telemetry Stream** (0x82) - High-frequency IMU data
5. **Acknowledgments** - Optional ACK/NAK responses

## Protocol Validation

To validate the protocol implementation:

```python
# Test encoding/decoding
from hexapod_control import crc8
import struct

# Test move command
payload = struct.pack('<hhh', 500, -300, 100)
packet = bytes([0xAA, 0x01]) + payload
crc = crc8(packet[1:])
final_packet = packet + bytes([crc])

print(f"Move command: {final_packet.hex()}")
print(f"Packet size: {len(final_packet)} bytes")

# Verify efficiency
text_version = "M 0.500 -0.300 0.100\n"
print(f"Text version: {len(text_version)} bytes")
print(f"Savings: {len(text_version) - len(final_packet)} bytes ({100*(len(text_version)-len(final_packet))/len(text_version):.1f}%)")
```

## Timing Budget (at 115200 baud)

- Move command: 10 bytes = ~0.87ms transmission time
- Status response: 17 bytes = ~1.48ms transmission time
- Round-trip: ~2.35ms per control cycle

**Maximum Control Rate**: ~400 Hz (limited by processing, not bandwidth)
**Recommended Rate**: 50-100 Hz (20-10ms cycles)
