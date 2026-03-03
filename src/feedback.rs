use embedded_hal::spi::SpiDevice;

/// MCP3008 8-channel 10-bit ADC for servo feedback
/// 
/// With 18 servos, we need 3 MCP3008 chips (6 channels per chip).
/// However, for initial implementation, we'll support 1-2 chips.

const MCP3008_START_BIT: u8 = 0b00000001;
const MCP3008_SINGLE_ENDED: u8 = 0b10000000;

/// Number of feedback channels (18 servos total)
pub const TOTAL_FEEDBACK_CHANNELS: usize = 18;

/// Feedback reader using MCP3008 ADC
pub struct FeedbackReader<SPI> {
    spi: SPI,
    /// Cached feedback values (10-bit ADC readings 0-1023)
    values: [u16; TOTAL_FEEDBACK_CHANNELS],
}

impl<SPI, E> FeedbackReader<SPI>
where
    SPI: SpiDevice<Error = E>,
{
    /// Create a new feedback reader
    pub fn new(spi: SPI) -> Self {
        Self {
            spi,
            values: [0; TOTAL_FEEDBACK_CHANNELS],
        }
    }
    
    /// Read a single channel from MCP3008 (0-7)
    /// Returns 10-bit ADC value (0-1023)
    fn read_channel(&mut self, channel: u8) -> Result<u16, E> {
        if channel > 7 {
            // Invalid channel, return 0
            return Ok(0);
        }
        
        // MCP3008 protocol: send 3 bytes, receive 3 bytes
        // Byte 1: Start bit (0x01)
        // Byte 2: Config byte: 1xxx0000 (single-ended, channel select)
        //         bit 7=1 (single-ended), bits 6-4 = channel
        // Byte 3: Don't care (receive continues)
        
        let config = MCP3008_SINGLE_ENDED | ((channel & 0x07) << 4);
        let tx_buf = [MCP3008_START_BIT, config, 0x00];
        let mut rx_buf = [0u8; 3];
        
        self.spi.transfer(&mut rx_buf, &tx_buf)?;
        
        // Result is in last 10 bits of returned data
        // rx_buf[1] contains bits 9-8 (in lower 2 bits)
        // rx_buf[2] contains bits 7-0
        let value = (((rx_buf[1] & 0x03) as u16) << 8) | (rx_buf[2] as u16);
        
        Ok(value)
    }
    
    /// Read all feedback channels
    /// Note: With 18 servos on 3 MCP3008 chips, you'll need to manage
    /// separate CS lines or use an I2C GPIO expander for CS selection
    pub fn read_all(&mut self) -> Result<(), E> {
        // For now, read first 8 channels from single MCP3008
        // TODO: Implement multi-chip support with CS switching
        for channel in 0..8 {
            self.values[channel as usize] = self.read_channel(channel)?;
        }
        Ok(())
    }
    
    /// Read a specific servo feedback (0-17)
    pub fn read_servo(&mut self, servo_id: u8) -> Result<u16, E> {
        if servo_id >= TOTAL_FEEDBACK_CHANNELS as u8 {
            return Ok(0);
        }
        
        // Determine which MCP3008 chip and which channel
        let chip = servo_id / 8;  // 0, 1, or 2
        let channel = servo_id % 8;
        
        // TODO: Switch CS line based on chip number
        // For now, only support chip 0 (first 8 servos)
        if chip == 0 {
            let value = self.read_channel(channel)?;
            self.values[servo_id as usize] = value;
            Ok(value)
        } else {
            Ok(self.values[servo_id as usize])
        }
    }
    
    /// Get cached feedback value for a servo (0-17)
    pub fn get_value(&self, servo_id: u8) -> u16 {
        if servo_id < TOTAL_FEEDBACK_CHANNELS as u8 {
            self.values[servo_id as usize]
        } else {
            0
        }
    }
    
    /// Convert raw ADC value (0-1023) to approximate angle in degrees
    /// Assumes linear potentiometer with ~270° range
    pub fn adc_to_angle(adc_value: u16) -> f32 {
        // Map 0-1023 to 0-270 degrees (typical servo range)
        (adc_value as f32 / 1023.0) * 270.0
    }
    
    /// Convert raw ADC value to servo pulse width (microseconds)
    /// Assumes feedback pot is coupled to servo output
    pub fn adc_to_pulse_us(adc_value: u16) -> u16 {
        // Map 0-1023 to 500-2500µs (typical servo range)
        500 + ((adc_value as u32 * 2000) / 1023) as u16
    }
}
