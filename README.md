# Hexapod Robot - STM32F401 Locomotion Controller

A bare-metal Rust embedded system for controlling a hexapod robot with closed-loop servo feedback and IMU-based motion control.

## 🤖 Hardware

- **Controller**: STM32F401CCU6 Blackpill (Cortex-M4F @ 84MHz)
- **Servo Drivers**: 2× PCA9685 16-channel PWM controllers (I2C)
- **Servos**: 18× 9g servos with tapped potentiometer feedback
- **Feedback System**: 3× MCP3008 10-bit SPI ADC chips for reading servo positions
- **Motion Sensor**: IMU (to be selected: MPU6050/BNO055/ICM20948)
- **Communication**: UART/USB to main pathfinding computer

## 🏗️ Architecture

```
┌─────────────────────┐
│  Main Computer      │  ← High-level pathfinding & navigation
│  (ROS/Python/etc)   │
└──────────┬──────────┘
           │ UART/USB Commands
           ▼
┌─────────────────────┐
│  STM32F401CCU6     │  ← Hexapod Chassis: Low-level locomotion and telemetry data
│  (This Controller)  │
└──────────┬──────────┘
           │ I2C
           ├──→ PCA9685 #1 (9 servos: legs 0-2)
           ├──→ PCA9685 #2 (9 servos: legs 3-5)
           ├──→ IMU
           │
           │ SPI (via MCP3008 ADCs)
           └──→ Servo position feedback (18 channels)
```

Each leg has 3 servos:
- **Coxa**: Hip rotation (horizontal)
- **Femur**: Upper leg joint
- **Tibia**: Lower leg joint

## 🚀 Using this Project 

### 1. Assemble Robot

- Tap the center leg of the potentiometer in each 9g servo used
- Print and assemble Chassis (I used bearings to distribute load and smooth motion)
- Assemble MCP3008s with low-pass filters on each input (may require voltage dividers for accurate readings but my servos maxed out under 3V )
- Ensure all circuits share a ground and that the motor power is separate from the microcontroller's power - and equally, stably distributed to both drivers.  

### 1. Install Prerequisites

```bash
# Install Rust (if not already installed)
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh

# Add ARM Cortex-M4F target
rustup target add thumbv7em-none-eabihf

# Install probe-rs for flashing and debugging
cargo install probe-rs --features cli

# Alternative: Install OpenOCD
# sudo apt install openocd  # On Ubuntu/Debian
```

### 2. Build the Project

```bash
cd /home/fiver/projects/hexapod

# Build for release (optimized)
cargo build --release

# Check for errors without flashing
cargo check
```

### 3. Flash to STM32

```bash
# Using probe-rs (recommended)
cargo run --release

# Or manually with probe-rs
probe-rs run --chip STM32F401CCUx target/thumbv7em-none-eabihf/release/hexapod-stm32
```

### 4. View Debug Logs

```bash
# RTT logging (via defmt)
probe-rs run --chip STM32F401CCUx

# Logs will appear in the terminal
```

## 📁 Project Structure

```
hexapod/
├── .cargo/
│   └── config.toml          # Rust target configuration
├── src/
│   ├── main.rs              # Entry point & main loop
│   ├── lib.rs               # Module declarations
│   ├── servo.rs             # PCA9685 servo control
│   ├── feedback.rs          # MCP3008 SPI ADC feedback
│   ├── imu.rs               # IMU interface
│   ├── gait.rs              # Walking gaits & kinematics
│   └── comms.rs             # Host communication
├── .clinerules              # AI agent context (important!)
├── Cargo.toml               # Dependencies & build config
├── memory.x                 # STM32F401 memory layout
├── build.rs                 # Build script
└── README.md                # This file
```

## 🧠 About .clinerules

The `.clinerules` file provides context for agentic vibes:
- Hardware architecture and pin assignments
- Project constraints (no_std, real-time requirements)
- Development guidelines and safety considerations
- Module responsibilities and interfaces

the assistant will automatically read this file to understand  project structure and make informed suggestions.

## 🎯 Development Roadmap

### Phase 1: Basic Initialization ✓
- [x] Project structure
- [x] Build configuration
- [x] Module interfaces

### Phase 2: Hardware Drivers
- [x] PCA9685 I2C communication
- [x] Servo PWM control
- [x] MCP3008 SPI communication
- [x] ADC reading for feedback
- [x] IMU driver integration

### Phase 3: Control Systems
- [ ] PID control for servo positioning
- [ ] Inverse kinematics implementation
- [ ] Gait pattern generation
- [ ] IMU-based balance

### Phase 4: Integration
- [x] Communication protocol
- [x] Command parsing
- [x] Status reporting
- [ ] Calibration routines

### Phase 5: Testing & Tuning
- [ ] Individual leg testing
- [ ] Full hexapod coordination
- [ ] Gait optimization
- [ ] Field testing

## 🔧 Implementation Notes

### Servo Control
- PWM frequency: 50Hz (20ms period)
- Pulse width: typically 500-2500μs
- PCA9685 provides 12-bit resolution (4096 steps)

### Feedback System
- 3 MCP3008 ADC chips handle 18 servo feedbacks (6 channels each)
- SPI interface with individual chip select lines
- 10-bit resolution (0-1023)
- May require low-pass filters and voltage dividers on inputs

### Real-Time Constraints
- Servo update rate: 50Hz minimum
- IMU sampling: 100-200Hz recommended
- Main control loop: 50-100Hz
- Keep ISRs short and deterministic

### Memory Management
- No heap allocation (no_std)
- Use `heapless` for fixed-size collections
- Stack size: ~8KB typical
- Watch for stack overflow in recursion

## 🛠️ Common Commands

```bash
# Build for debugging
cargo build

# Build optimized for size
cargo build --release --profile release

# Check code without building
cargo check

# Format code
cargo fmt

# Run linter
cargo clippy

# Clean build artifacts
cargo clean

# Update dependencies
cargo update
```

## 📡 Communication Protocol

### Binary Protocol (Implemented)

Efficient binary protocol optimized for embedded systems with CRC8 error detection.

**Key Features:**
- ✅ **Error detection** with CRC8 checksum on every packet
- 📏 **Fixed-size packets** for deterministic processing
- 🔄 **200+ Hz capable** control rate at 115200 baud

### Packet Format

All packets follow: `[START:0xAA][CMD_ID][PAYLOAD][CRC8]`

### Commands (Host → STM32)

| Command | ID | Size | Payload | Description |
|---------|-----|------|---------|-------------|
| **Move** | 0x01 | 10B | 3× i16 (fwd, lat, rot) | Set velocity (-1.0 to +1.0) |
| **SetGait** | 0x02 | 4B | u8 gait_type | Change gait (0=tripod, 1=wave, 2=ripple) |
| **Stop** | 0x03 | 3B | none | Emergency stop |
| **GetStatus** | 0x04 | 3B | none | Request status update |
| **Calibrate** | 0x05 | 3B | none | Run calibration routine |

### Status Response (STM32 → Host)

**Response ID:** 0x80 | **Size:** 17 bytes

Contains comprehensive robot state:
- Battery voltage (u16, millivolts)
- IMU orientation: roll, pitch, yaw (i16, milliradians × 1000)
- Altitude (i16, centimeters)
- Servo error flags (u16 bitmap)
- Temperature (i8, °C)
- Status flags (u8 bitmap)

### Protocol Efficiency

```
Text Protocol (Old):   "M 0.500 -0.300 0.100\n"  = 21 bytes
Binary Protocol (New): [AA 01 F4 01 D4 FE 64 00 52] = 9 bytes

Status Text (Old):     ~60 bytes
Status Binary (New):   17 bytes

Per Control Cycle:     Text: 81 bytes → Binary: 26 bytes (68% reduction)
```

### Example Usage (Python)

```python
from hexapod_control import HexapodController

# Connect to robot
robot = HexapodController()
robot.connect()

# Send move command (binary protocol)
robot.move(forward=0.5, lateral=-0.3, rotation=0.1)  # 10 bytes transmitted

# Get status
status = robot.get_status()  # Returns 17-byte response
print(f"Battery: {status['battery_voltage']}V")
print(f"IMU Roll: {status['imu']['roll']:.2f} rad")
```

### Documentation

- 📄 **Complete Specification**: See [docs/PROTOCOL.md](docs/PROTOCOL.md)
- 📊 **Performance Analysis**: See [docs/PROTOCOL_EFFICIENCY.md](docs/PROTOCOL_EFFICIENCY.md)
- 🧪 **Benchmark Script**: Run `python3 test_protocol_efficiency.py`

## 📚 Resources

- [Embedded Rust Book](https://rust-embedded.github.io/book/)
- [STM32F401 Datasheet](https://www.st.com/resource/en/datasheet/stm32f401cc.pdf)
- [STM32F4 HAL Docs](https://docs.rs/stm32f4xx-hal/latest/stm32f4xx_hal/)
- [PCA9685 Datasheet](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf)
- [MCP3008 Datasheet](https://ww1.microchip.com/downloads/en/DeviceDoc/21295d.pdf)


## 📝 License

MIT?

## 🤝 Contributing

This is a personal robotics project. Feel free to fork and adapt for your own hexapod!

## 📧 Contact

b.d.reddybest@gmail.com
