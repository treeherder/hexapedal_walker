use embedded_hal::i2c::I2c;

/// Servo identifiers for each leg joint
#[derive(Debug, Clone, Copy, PartialEq)]
#[repr(u8)]
pub enum ServoId {
    // Right side (starboard) - PCA9685 #1 at 0x40
    RrCoxa = 0,   RrFemur = 1,   RrTibia = 2,   // Rear (stern)
    MrCoxa = 3,   MrFemur = 4,   MrTibia = 5,   // Middle
    FrCoxa = 6,   FrFemur = 7,   FrTibia = 8,   // Front (bow)
    
    // Left side (port) - PCA9685 #2 at 0x41
    RlCoxa = 9,   RlFemur = 10,  RlTibia = 11,  // Rear (stern)
    MlCoxa = 12,  MlFemur = 13,  MlTibia = 14,  // Middle
    FlCoxa = 15,  FlFemur = 16,  FlTibia = 17,  // Front (bow)
}

/// PCA9685 registers
const MODE1: u8 = 0x00;
const MODE2: u8 = 0x01;
const PRESCALE: u8 = 0xFE;
const LED0_ON_L: u8 = 0x06;

/// PCA9685 I2C addresses
const PCA9685_ADDR_RIGHT: u8 = 0x40;  // Right side servos (0-8)
const PCA9685_ADDR_LEFT: u8 = 0x41;   // Left side servos (9-17)

/// Total number of servos
pub const TOTAL_SERVOS: usize = 18;

/// Servo controller managing two PCA9685 boards
pub struct ServoController<I2C> {
    i2c: I2C,
    positions: [u16; TOTAL_SERVOS],
}

impl<I2C, E> ServoController<I2C>
where
    I2C: I2c<Error = E>,
{
    /// Create and initialize servo controller
    pub fn new(mut i2c: I2C) -> Result<Self, E> {
        // Initialize both PCA9685 controllers
        Self::init_pca9685(&mut i2c, PCA9685_ADDR_RIGHT)?;
        Self::init_pca9685(&mut i2c, PCA9685_ADDR_LEFT)?;
        
        Ok(Self {
            i2c,
            positions: [1500; TOTAL_SERVOS], // Center all servos initially
        })
    }
    
    /// Initialize a PCA9685 controller
    fn init_pca9685(i2c: &mut I2C, addr: u8) -> Result<(), E> {
        // Sleep mode to set prescaler
        i2c.write(addr, &[MODE1, 0x10])?;
        
        // Set PWM frequency to 50Hz for servos
        // Prescale = round(25MHz / (4096 * 50Hz)) - 1 = 121
        i2c.write(addr, &[PRESCALE, 121])?;
        
        // Wake up, enable auto-increment
        i2c.write(addr, &[MODE1, 0x20])?;
        
        // Set MODE2: output logic state (not inverted), totem pole
        i2c.write(addr, &[MODE2, 0x04])?;
        
        Ok(())
    }
    
    /// Set servo position in microseconds (typically 500-2500µs)
    pub fn set_position(&mut self, servo_id: ServoId, pulse_us: u16) -> Result<(), E> {
        let id = servo_id as u8;
        self.positions[id as usize] = pulse_us;
        
        // Determine which PCA9685 and local channel
        let (addr, channel) = if id < 9 {
            (PCA9685_ADDR_RIGHT, id)
        } else {
            (PCA9685_ADDR_LEFT, id - 9)
        };
        
        // Convert microseconds to 12-bit PWM value
        // At 50Hz, each tick is 1/50s / 4096 = 4.88µs
        let ticks = (pulse_us as u32 * 4096) / 20000; // 20000µs = 20ms period
        let ticks = ticks.min(4095) as u16;
        
        // Set PWM: always start at 0, end at ticks
        let register = LED0_ON_L + (4 * channel);
        self.i2c.write(addr, &[
            register,
            0,              // LED_ON_L
            0,              // LED_ON_H
            (ticks & 0xFF) as u8,         // LED_OFF_L
            ((ticks >> 8) & 0x0F) as u8,  // LED_OFF_H
        ])?;
        
        Ok(())
    }
    
    /// Set multiple servos at once
    pub fn set_positions(&mut self, positions: &[(ServoId, u16)]) -> Result<(), E> {
        for &(servo_id, pulse_us) in positions {
            self.set_position(servo_id, pulse_us)?;
        }
        Ok(())
    }
    
    /// Get current position of a servo
    pub fn get_position(&self, servo_id: ServoId) -> u16 {
        self.positions[servo_id as u8 as usize]
    }
    
    /// Disable all servos (stop PWM)
    pub fn disable_all(&mut self) -> Result<(), E> {
        // Set all channels to 0 (full off)
        for addr in [PCA9685_ADDR_RIGHT, PCA9685_ADDR_LEFT] {
            for channel in 0..9 {
                let register = LED0_ON_L + (4 * channel);
                self.i2c.write(addr, &[register, 0, 0, 0, 0])?;
            }
        }
        Ok(())
    }
    
    /// Center all servos (1500µs)
    pub fn center_all(&mut self) -> Result<(), E> {
        for id in 0..TOTAL_SERVOS {
            let servo_id = unsafe { core::mem::transmute::<u8, ServoId>(id as u8) };
            self.set_position(servo_id, 1500)?;
        }
        Ok(())
    }
}
