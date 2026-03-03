/// Communication module for receiving commands from main computer
/// 
/// Binary Protocol Design:
/// - Fixed-size packets for predictable parsing
/// - Binary encoding with scaled integers (no float parsing overhead)
/// - CRC8 checksum for error detection
/// - Minimal bandwidth usage
/// 
/// Packet Format:
/// [START] [CMD_ID] [PAYLOAD...] [CRC8]
/// 
/// START: 0xAA (packet start marker)
/// CMD_ID: Command identifier (1 byte)
/// PAYLOAD: Command-specific data (fixed size per command)
/// CRC8: Checksum of CMD_ID + PAYLOAD

use core::option::Option;
use heapless::Vec;

/// Packet start marker
pub const PACKET_START: u8 = 0xAA;

/// Maximum packet length
pub const MAX_PACKET_LEN: usize = 32;

/// Command IDs
pub const CMD_MOVE: u8 = 0x01;
pub const CMD_SET_GAIT: u8 = 0x02;
pub const CMD_STOP: u8 = 0x03;
pub const CMD_GET_STATUS: u8 = 0x04;
pub const CMD_CALIBRATE: u8 = 0x05;

/// Status response ID
pub const RESP_STATUS: u8 = 0x80;

/// Velocity scale factor (converts to -1.0 to +1.0)
const VELOCITY_SCALE: f32 = 1000.0;

/// Command types from main computer
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Command {
    /// Move with velocity (forward, lateral, rotation)
    /// Values are normalized -1.0 to +1.0
    Move { forward: f32, lateral: f32, rotation: f32 },
    /// Set gait type (0=tripod, 1=wave, 2=ripple, etc.)
    SetGait(u8),
    /// Emergency stop
    Stop,
    /// Request status
    GetStatus,
    /// Calibrate servos
    Calibrate,
    /// Unknown/invalid command
    Unknown,
}

/// Status information to send to main computer
/// Packed into 16 bytes for efficient transmission
#[derive(Debug, Clone, Copy)]
pub struct Status {
    pub battery_voltage: f32,     // Volts (4 bytes)
    pub imu_roll: f32,            // Radians (4 bytes)
    pub imu_pitch: f32,           // Radians (4 bytes)
    pub imu_yaw: f32,             // Radians (4 bytes)
    pub altitude: f32,            // Meters (4 bytes)
    pub servo_errors: u16,        // Error flags bitmap (2 bytes)
    pub temperature: i8,          // Degrees C (1 byte)
    pub status_flags: u8,         // Status bitmap (1 byte)
}

/// Communication protocol handler
pub struct CommsHandler {
    rx_buffer: Vec<u8, MAX_PACKET_LEN>,
    sync_state: SyncState,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum SyncState {
    WaitingForStart,
    ReceivingPacket { expected_len: usize },
}

impl CommsHandler {
    pub fn new() -> Self {
        Self {
            rx_buffer: Vec::new(),
            sync_state: SyncState::WaitingForStart,
        }
    }

    /// Process incoming byte and return command if packet is complete
    pub fn process_byte(&mut self, byte: u8) -> Option<Command> {
        match self.sync_state {
            SyncState::WaitingForStart => {
                if byte == PACKET_START {
                    self.rx_buffer.clear();
                    let _ = self.rx_buffer.push(byte);
                    self.sync_state = SyncState::ReceivingPacket { expected_len: 0 };
                }
                None
            }
            SyncState::ReceivingPacket { expected_len } => {
                let _ = self.rx_buffer.push(byte);
                
                // After receiving START + CMD_ID, we know the packet length
                if self.rx_buffer.len() == 2 {
                    let cmd_id = self.rx_buffer[1];
                    let packet_len = self.get_packet_length(cmd_id);
                    self.sync_state = SyncState::ReceivingPacket { expected_len: packet_len };
                } else if expected_len > 0 && self.rx_buffer.len() == expected_len {
                    // Packet complete, try to parse
                    let cmd = self.parse_packet();
                    self.sync_state = SyncState::WaitingForStart;
                    return cmd;
                }
                None
            }
        }
    }

    /// Get expected packet length for a command ID
    fn get_packet_length(&self, cmd_id: u8) -> usize {
        match cmd_id {
            CMD_MOVE => 10,       // START + CMD + 6 bytes payload + CRC
            CMD_SET_GAIT => 4,    // START + CMD + 1 byte payload + CRC
            CMD_STOP => 3,        // START + CMD + CRC
            CMD_GET_STATUS => 3,  // START + CMD + CRC
            CMD_CALIBRATE => 3,   // START + CMD + CRC
            _ => 3,               // Unknown, minimal packet
        }
    }

    /// Parse complete packet from buffer
    fn parse_packet(&self) -> Option<Command> {
        if self.rx_buffer.len() < 3 {
            return None;
        }

        // Verify start marker
        if self.rx_buffer[0] != PACKET_START {
            return None;
        }

        let cmd_id = self.rx_buffer[1];
        let payload_end = self.rx_buffer.len() - 1;
        let crc_received = self.rx_buffer[payload_end];

        // Calculate CRC on CMD_ID + PAYLOAD
        let crc_calculated = crc8(&self.rx_buffer[1..payload_end]);
        
        if crc_received != crc_calculated {
            // CRC mismatch
            return None;
        }

        // Parse command based on ID
        match cmd_id {
            CMD_MOVE => self.parse_move_command(),
            CMD_SET_GAIT => self.parse_gait_command(),
            CMD_STOP => Some(Command::Stop),
            CMD_GET_STATUS => Some(Command::GetStatus),
            CMD_CALIBRATE => Some(Command::Calibrate),
            _ => Some(Command::Unknown),
        }
    }

    /// Parse move command payload
    fn parse_move_command(&self) -> Option<Command> {
        if self.rx_buffer.len() < 10 {
            return None;
        }

        // Payload: 3x i16 (little-endian) for forward, lateral, rotation
        let forward_raw = i16::from_le_bytes([self.rx_buffer[2], self.rx_buffer[3]]);
        let lateral_raw = i16::from_le_bytes([self.rx_buffer[4], self.rx_buffer[5]]);
        let rotation_raw = i16::from_le_bytes([self.rx_buffer[6], self.rx_buffer[7]]);

        // Convert from scaled integers to floats (-1000 to +1000 -> -1.0 to +1.0)
        let forward = (forward_raw as f32) / VELOCITY_SCALE;
        let lateral = (lateral_raw as f32) / VELOCITY_SCALE;
        let rotation = (rotation_raw as f32) / VELOCITY_SCALE;

        Some(Command::Move { forward, lateral, rotation })
    }

    /// Parse gait command payload
    fn parse_gait_command(&self) -> Option<Command> {
        if self.rx_buffer.len() < 4 {
            return None;
        }
        Some(Command::SetGait(self.rx_buffer[2]))
    }

    /// Encode status for transmission (binary format)
    /// Returns packet: [START][RESP_ID][PAYLOAD...][CRC]
    pub fn encode_status(&self, status: &Status) -> Vec<u8, MAX_PACKET_LEN> {
        let mut buffer = Vec::new();
        
        // Start marker
        let _ = buffer.push(PACKET_START);
        let _ = buffer.push(RESP_STATUS);
        
        // Encode battery voltage as u16 (0-65535 = 0.0-65.535V, resolution 0.001V)
        let battery_mv = (status.battery_voltage * 1000.0) as u16;
        let _ = buffer.extend_from_slice(&battery_mv.to_le_bytes());
        
        // Encode IMU angles as i16 (scaled by 1000, ±32.767 radians)
        let roll_scaled = (status.imu_roll * 1000.0) as i16;
        let pitch_scaled = (status.imu_pitch * 1000.0) as i16;
        let yaw_scaled = (status.imu_yaw * 1000.0) as i16;
        let _ = buffer.extend_from_slice(&roll_scaled.to_le_bytes());
        let _ = buffer.extend_from_slice(&pitch_scaled.to_le_bytes());
        let _ = buffer.extend_from_slice(&yaw_scaled.to_le_bytes());
        
        // Encode altitude as i16 (meters, ±32.767m)
        let altitude_scaled = (status.altitude * 100.0) as i16;
        let _ = buffer.extend_from_slice(&altitude_scaled.to_le_bytes());
        
        // Servo errors and flags
        let _ = buffer.extend_from_slice(&status.servo_errors.to_le_bytes());
        let _ = buffer.push(status.temperature as u8);
        let _ = buffer.push(status.status_flags);
        
        // Calculate and append CRC
        let crc = crc8(&buffer[1..]);
        let _ = buffer.push(crc);
        
        buffer
    }
}

/// CRC-8 calculation (polynomial 0x07)
fn crc8(data: &[u8]) -> u8 {
    let mut crc: u8 = 0;
    for &byte in data {
        crc ^= byte;
        for _ in 0..8 {
            if crc & 0x80 != 0 {
                crc = (crc << 1) ^ 0x07;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

impl Default for CommsHandler {
    fn default() -> Self {
        Self::new()
    }
}
