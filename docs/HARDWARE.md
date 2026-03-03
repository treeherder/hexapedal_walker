# Hardware Specifications

## Microcontroller: STM32F401CCU6

- **Core**: ARM Cortex-M4F
- **Clock**: Up to 84 MHz
- **Flash**: 256 KB
- **SRAM**: 64 KB
- **FPU**: Single precision (improves math performance)
- **Package**: UFQFPN48
- **Operating Voltage**: 1.8V to 3.6V

### Key Peripherals
- 3× SPI (up to 42 Mbps)
- 3× I2C (up to 400 kHz)
- 3× USART
- 1× USB 2.0 FS
- 16× ADC channels (12-bit, 1 μs conversion)
- 11× Timers
- 36× GPIO pins

## Communications Protocol

**Interface**: USB CDC (USB serial) or UART2 (PA2/PA3)

The hexapod uses a **binary protocol with CRC8 checksums** for efficient, reliable communication between the STM32 and host computer (Python control script).

### Key Features
- **Binary encoding**: Fixed-size packets eliminate parsing overhead
- **CRC8 error detection**: Dallas/Maxim polynomial (0x31) for data integrity
- **Command-response pattern**: Structured request/reply with status feedback
- **Bandwidth efficiency**: 57% reduction vs text protocol (~9 bytes vs ~21 bytes per move command)
- **Performance**: ~400 CPU cycles to parse/validate vs ~8000 for text protocol

### Available Commands
- `MOVE` (0x01): Set velocity vector (vx, vy, vθ) with rotation
- `STOP` (0x02): Emergency stop, zero all velocities
- `GET_STATUS` (0x03): Request IMU data and servo positions
- `SET_GAIT` (0x04): Change gait pattern (tripod, wave, ripple)
- `CALIBRATE` (0x05): Enter calibration mode for servo limits

### Packet Format
All packets: `[START (0xAA)] [LENGTH] [COMMAND] [DATA...] [CRC8]`

Example MOVE command: 9 bytes total
```
0xAA 0x09 0x01 [vx] [vy] [vtheta] [rotation] [CRC8]
```

**Full specification**: See [PROTOCOL.md](PROTOCOL.md) for complete packet definitions, examples, and implementation details.

**Performance analysis**: See [PROTOCOL_EFFICIENCY.md](PROTOCOL_EFFICIENCY.md) for bandwidth comparisons and benchmarks.

## PCA9685 PWM Driver

- **Interface**: I2C (up to 1 MHz)
- **Channels**: 16 per chip
- **Resolution**: 12-bit (4096 steps)
- **Frequency**: 24 Hz to 1526 Hz (we use 50 Hz for servos)
- **I2C Addresses**: 0x40 (chip 1), 0x41 (chip 2)
- **Supply Voltage**: 2.3V to 5.5V
- **Output Current**: 25 mA per pin

### Configuration
```
PCA9685 #1 (0x40):
  - Channel 0-8: Servos 0-8 (Legs 0, 1, 2)
  
PCA9685 #2 (0x41):
  - Channel 0-8: Servos 9-17 (Legs 3, 4, 5)
```

## MCP3008 ADC (Analog-to-Digital Converter)

- **Type**: 8-channel 10-bit ADC with SPI interface
- **Channels**: 8 single-ended or 4 differential inputs
- **Resolution**: 10-bit (0-1023)
- **Interface**: SPI (up to 3.6 MHz @ 5V, 1.35 MHz @ 2.7V)
- **Supply Voltage**: 2.7V to 5.5V (using 3.3V)
- **Reference Voltage**: VDD (3.3V = ~3.2 mV per ADC count)
- **Conversion Time**: ~10 μs typical
- **Input Range**: 0V to VREF

### Purpose
The MCP3008 chips read the **center tap** of each servo's internal potentiometer to provide **position feedback**. This enables:
- Closed-loop servo control
- Position verification after commanded moves
- Detection of physical obstructions (position doesn't match command)
- Calibration routines to map ADC values to angles

### Configuration
```
MCP3008 #1: Servos 0-5 potentiometer feedback
  - Channel 0-5: Active (servo pot taps)
  - Channel 6-7: Unused
  - CS → STM32 PA4

MCP3008 #2: Servos 6-11 potentiometer feedback
  - Channel 0-5: Active (servo pot taps)
  - Channel 6-7: Unused
  - CS → STM32 PA15

MCP3008 #3: Servos 12-17 potentiometer feedback
  - Channel 0-5: Active (servo pot taps)
  - Channel 6-7: Unused
  - CS → STM32 PB0

Shared SPI Lines (SPI1):
  - SCK → STM32 PA5
  - MISO → STM32 PA6
  - MOSI → STM32 PA7
```

## 9g Servo Motors

- **Type**: Micro analog servo
- **Torque**: ~1.8 kg·cm @ 4.8V
- **Speed**: ~0.12 sec/60° @ 4.8V
- **Operating Voltage**: 4.8V - 6V
- **Control Signal**: PWM, 50Hz
- **Pulse Width**: 
  - 500μs = 0° (minimum)
  - 1500μs = 90° (center)
  - 2500μs = 180° (maximum)
- **Potentiometer**: Internal 5kΩ pot (tapped for feedback)

### Wiring (per servo)
- Red: Power (5V)
- Brown/Black: Ground
- Orange/Yellow: PWM signal (from PCA9685)
- **White (tapped)**: Potentiometer center tap → MCP3008 input

## IMU (Inertial Measurement Unit)

**Module**: GY-80 10-DOF IMU Module

The GY-80 provides comprehensive motion sensing with 4 integrated sensors:

### ADXL345 - 3-Axis Accelerometer
- **I2C Address**: 0x53
- **Full Scale Range**: ±2g, ±4g, ±8g, **±16g** (configured)
- **Resolution**: 13-bit (±16g mode)
- **Output Data Rate**: Up to 3200 Hz
- **Features**:
  - 3-axis linear acceleration measurement
  - Gravity vector detection
  - Tilt sensing
  - Used for roll/pitch calculation and vibration detection

### L3G4200D - 3-Axis Gyroscope
- **I2C Address**: 0x69
- **Full Scale Range**: ±250°/s, ±500°/s, **±2000°/s** (configured)
- **Sensitivity**: 70 mdps/digit (±2000°/s mode)
- **Output Data Rate**: Up to 800 Hz
- **Features**:
  - 3-axis angular velocity measurement
  - High-speed rotation detection
  - Used for rate of change in orientation
  - Critical for complementary filter fusion

### HMC5883L - 3-Axis Magnetometer
- **I2C Address**: 0x1E
- **Full Scale Range**: **±8 gauss** (configured)
- **Resolution**: 12-bit
- **Output Data Rate**: Up to 75 Hz
- **Features**:
  - 3-axis magnetic field measurement
  - Compass heading (yaw reference)
  - Reduces gyro drift over time
  - Used for absolute orientation correction

### BMP085 - Barometric Pressure Sensor
- **I2C Address**: 0x77
- **Pressure Range**: 300-1100 hPa
- **Altitude Resolution**: ~0.25m
- **Temperature Range**: -40°C to +85°C
- **Features**:
  - Atmospheric pressure measurement
  - Altitude estimation
  - Temperature compensation
  - Can detect vertical motion

### Sensor Fusion
The firmware implements a **complementary filter** that combines:
- **Accelerometer**: Provides gravity vector for long-term roll/pitch stability
- **Gyroscope**: Provides short-term angular rate for responsive orientation tracking
- **Magnetometer**: Provides absolute heading reference (yaw drift correction)
- **Filter coefficient**: 0.98 gyro + 0.02 accel/mag blend

**Output Data**: Quaternion (w, x, y, z) + Euler angles (roll, pitch, yaw) + Linear acceleration (x, y, z without gravity)

**Update Rate**: 100 Hz nominal (10ms per sensor fusion cycle)

**Power Consumption**: ~20 mA total (all sensors active)

## Pin Assignments

| Peripheral | STM32 Pin | Function | Notes |
|------------|-----------|----------|-------|
| **I2C1** | | | |
| SCL | PB6 | I2C Clock | PCA9685 + IMU |
| SDA | PB7 | I2C Data | Pull-up resistors required |
| **SPI1 (MCP3008)** | | | |
| SCK | PA5 | SPI Clock | Shared by all 3 ADCs |
| MISO | PA6 | SPI Data In | Shared by all 3 ADCs |
| MOSI | PA7 | SPI Data Out | Shared by all 3 ADCs |
| CS1 | PA4 | Chip Select 1 | MCP3008 #1 (servos 0-5) |
| CS2 | PA15 | Chip Select 2 | MCP3008 #2 (servos 6-11) |
| CS3 | PB0 | Chip Select 3 | MCP3008 #3 (servos 12-17) |
| **USB (Primary)** | | | |
| D- | PA11 | USB D- | USB CDC virtual serial port |
| D+ | PA12 | USB D+ | Primary communication interface |
| **UART2 (Alternative)** | | | |
| TX | PA2 | UART TX | Alternative to USB (if needed) |
| RX | PA3 | UART RX | Alternative to USB (if needed) |
| **Status** | | | |
| LED | PC13 | Onboard LED | Active low |

**Communication Note**: The firmware is designed to use **USB CDC** (virtual COM port) as the primary communication interface. UART2 is available as an alternative but requires soldering connections to PA2/PA3.

## Power Requirements

| Component | Voltage | Current (typ) | Current (max) | Notes |
|-----------|---------|---------------|---------------|-------|
| STM32F401 | 3.3V | 50 mA | 100 mA | From 3.3V regulator |
| PCA9685 #1 | 3.3V | 10 mA | 40 mA | Logic power |
| PCA9685 #2 | 3.3V | 10 mA | 40 mA | Logic power |
| GY-80 IMU | 3.3V | 18-20 mA | 25 mA | All 4 sensors active |
| 18× Servos | 5V | ~180 mA | 2-3 A | Under load, per servo ~100-170mA |
| MCP3008 (3×) | 3.3V | ~1 mA | 3 mA | Active conversion |

### Power Supply Recommendations
- **Logic (3.3V)**: Onboard LDO regulator from USB/5V
- **Servos (5V)**: Separate 5V 5A+ supply (BEC or buck converter)
- **Battery**: 2S LiPo (7.4V) or 6× NiMH (7.2V)
  - Use 5V BEC for servo power
  - Ensure common ground with STM32

**Warning**: DO NOT power 18 servos from USB! Use dedicated power supply.

## Physical Dimensions (Reference)

Typical hexapod leg dimensions (adjust for your build):
- **Coxa length**: 25-30mm
- **Femur length**: 60-80mm
- **Tibia length**: 80-100mm
- **Body diameter**: ~120-150mm
- **Leg spread**: ~250-300mm

## Wiring Diagram

```
                    ┌─────────────┐
                    │  STM32F401  │
                    │  Blackpill  │
                    └─────┬───────┘
                          │
              ┌───────────┼───────────┐
              │ I2C1      │           │
    ┌─────────▼─┐   ┌─────▼─────┐   ┌▼──────────────┐
    │ PCA9685#1 │   │ PCA9685#2 │   │    GY-80 IMU  │
    │  (0x40)   │   │  (0x41)   │   │ 0x53/69/1E/77 │
    └─────┬─────┘   └─────┬─────┘   └───────────────┘
          │               │
    ┌─────┴─────┐   ┌─────┴─────┐
    │ Servos    │   │ Servos    │
    │ 0-8       │   │ 9-17      │
    │ (9 servos)│   │ (9 servos)│
    └─────┬─────┘   └─────┬─────┘
          │ Pot taps      │ Pot taps
    ┌─────▼─────┐   ┌─────▼─────┐   ┌───────────┐
    │ MCP3008#1 │   │ MCP3008#2 │   │ MCP3008#3 │
    │ (0-5)     │   │ (6-11)    │   │ (12-17)   │
    └─────┬─────┘   └─────┬─────┘   └─────┬─────┘
          └───────────────┴─────────────────┘
                          │
                  STM32 SPI1 (PA5/PA6/PA7)
                  + CS lines (PA4/PA15/PB0)
```

## Calibration Data (To Be Measured)

After hardware assembly, measure and record calibration data for accurate control and kinematics.

### Servo Ranges
For each servo, measure and record:
- **Minimum pulse width** (physical limit, typically ~500-600 μs)
- **Maximum pulse width** (physical limit, typically ~2400-2500 μs)
- **Safe operating range** (avoid mechanical stress)
- **Center position pulse width** (typically ~1500 μs)
- **Corresponding ADC values** at min, center, max positions

**Procedure**:
1. Use `CALIBRATE` command (0x05) to enter calibration mode
2. Manually move servo through full range
3. Record PWM pulse widths and corresponding ADC feedback values
4. Create linear mapping: `angle = (adc_value - adc_min) * scale_factor + angle_min`

### Feedback Calibration
For each servo (0-17), record ADC values at known positions:
- **0° position**: ADC value (e.g., ~150)
- **90° position**: ADC value (e.g., ~512)
- **180° position**: ADC value (e.g., ~870)

Create lookup table or **linear fit**: 
```
angle = (adc_value - adc_center) * (180.0 / adc_range) + 90.0
```

### Leg Dimensions
Measure actual assembled dimensions (in mm):
- **Coxa length**: Distance from body center to coxa-femur joint
- **Femur length**: Length of upper leg segment
- **Tibia length**: Length of lower leg segment
- **Joint offsets**: Any mounting angle offsets from ideal 0°

### Storage
Calibration data should be stored in:
- **Firmware**: `src/servo.rs` - servo limits, ADC-to-angle mappings
- **Python**: `hexapod_control.py` - high-level kinematics parameters
- **Config file**: Consider storing in JSON/TOML for easy updates without recompilation
