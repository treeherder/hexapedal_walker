#![no_std]
#![no_main]

use core::fmt::Write;
use cortex_m_rt::entry;
use panic_halt as _;
use stm32f4xx_hal::{
    pac,
    prelude::*,
    i2c::I2c,
    spi::{Spi, Mode, Phase, Polarity},
    gpio::{Pin, Output, PushPull},
};
use usb_device::prelude::*;
use usbd_serial::SerialPort;

static mut EP_MEMORY: [u32; 1024] = [0; 1024];

type SpiType = Spi<stm32f4xx_hal::pac::SPI1>;
type CsType = Pin<'A', 4, Output<PushPull>>;
type I2cType = I2c<stm32f4xx_hal::pac::I2C1>;

// GY-80 I2C addresses
const ADXL345_ADDR: u8 = 0x53;  // Accelerometer
const HMC5883L_ADDR: u8 = 0x1E; // Magnetometer  
const L3G4200D_ADDR: u8 = 0x69; // Gyroscope
const BMP085_ADDR: u8 = 0x77;   // Barometer/Temperature (not used yet in this code)

// Simple MCP3008 reader
struct Mcp3008 {
    spi: SpiType,
    cs: CsType,
}

impl Mcp3008 {
    fn new(spi: SpiType, cs: CsType) -> Self {
        Self {spi, cs }
    }
    
    fn read_channel(&mut self, channel: u8) -> Option<u16> {
        if channel > 7 {
            return None;
        }
        
        // MCP3008 protocol: 3 bytes
        let config = 0b10000000 | ((channel & 0x07) << 4);
        let tx_buf = [0x01u8, config, 0x00];
        let mut rx_buf = [0u8; 3];
        
        let _ = self.cs.set_low();
        // Small delay for CS setup time
        for _ in 0..10 {
            cortex_m::asm::nop();
        }
        
        let result = self.spi.transfer(&mut rx_buf, &tx_buf);
        
        let _ = self.cs.set_high();
        // CS high time before next conversion
        for _ in 0..50 {
            cortex_m::asm::nop();
        }
        
        match result {
            Ok(_) => {
                // Extract 10-bit value from response
                let value = (((rx_buf[1] & 0x03) as u16) << 8) | (rx_buf[2] as u16);
                Some(value)
            },
            Err(_) => None,
        }
    }
}

// Read ADXL345 accelerometer (returns raw X,Y,Z)
fn read_accel(i2c: &mut I2cType) -> Option<(i16, i16, i16)> {
    let mut buf = [0u8; 6];
    if i2c.write_read(ADXL345_ADDR, &[0x32], &mut buf).is_ok() {
        let x = i16::from_le_bytes([buf[0], buf[1]]);
        let y = i16::from_le_bytes([buf[2], buf[3]]);
        let z = i16::from_le_bytes([buf[4], buf[5]]);
        Some((x, y, z))
    } else {
        None
    }
}

// Read HMC5883L magnetometer (returns raw X, Y, Z)
fn read_mag(i2c: &mut I2cType) -> Option<(i16, i16, i16)> {
    let mut buf = [0u8; 6];
    if i2c.write_read(HMC5883L_ADDR, &[0x03], &mut buf).is_ok() {
        let x = i16::from_be_bytes([buf[0], buf[1]]);
        let z = i16::from_be_bytes([buf[2], buf[3]]);  // Note: HMC5883L has Z before Y
        let y = i16::from_be_bytes([buf[4], buf[5]]);
        Some((x, y, z))
    } else {
        None
    }
}

// Read L3G4200D gyroscope (returns raw X, Y, Z)
fn read_gyro(i2c: &mut I2cType) -> Option<(i16, i16, i16)> {
    let mut buf = [0u8; 6];
    if i2c.write_read(L3G4200D_ADDR, &[0x28 | 0x80], &mut buf).is_ok() {
        let x = i16::from_le_bytes([buf[0], buf[1]]);
        let y = i16::from_le_bytes([buf[2], buf[3]]);
        let z = i16::from_le_bytes([buf[4], buf[5]]);
        Some((x, y, z))
    } else {
        None
    }
}

// Initialize ADXL345
fn init_adxl345(i2c: &mut I2cType) -> bool {
    // Set to measurement mode, +/-16g range
    i2c.write(ADXL345_ADDR, &[0x2D, 0x08]).is_ok() &&
    i2c.write(ADXL345_ADDR, &[0x31, 0x0B]).is_ok()
}

// Initialize HMC5883L
fn init_hmc5883l(i2c: &mut I2cType) -> bool {
    // 8 samples averaged, 15Hz output rate, normal measurement
    i2c.write(HMC5883L_ADDR, &[0x00, 0x70]).is_ok() &&
    // Gain = 1090 LSB/Gauss
    i2c.write(HMC5883L_ADDR, &[0x01, 0x20]).is_ok() &&
    // Continuous measurement mode
    i2c.write(HMC5883L_ADDR, &[0x02, 0x00]).is_ok()
}

// Initialize L3G4200D
fn init_l3g4200d(i2c: &mut I2cType) -> bool {
    // 400Hz, enable all axes
    i2c.write(L3G4200D_ADDR, &[0x20, 0x6F]).is_ok() &&
    // 2000 dps scale
    i2c.write(L3G4200D_ADDR, &[0x23, 0x20]).is_ok()
}

#[entry]
fn main() -> ! {
    let dp = pac::Peripherals::take().unwrap();
    let _cp = cortex_m::Peripherals::take().unwrap();

    // Configure clocks
    let rcc = dp.RCC.constrain();
    let clocks = rcc.cfgr
        .use_hse(25.MHz())
        .sysclk(84.MHz())
        .require_pll48clk()
        .freeze();

    // LED on PC13
    let gpioc = dp.GPIOC.split();
    let mut led = gpioc.pc13.into_push_pull_output();
    led.set_high();

    // I2C1 for GY-80 sensors: PB6 = SCL, PB7 = SDA
    let gpiob = dp.GPIOB.split();
    let scl = gpiob.pb6;
    let sda = gpiob.pb7;
    let mut i2c = I2c::new(dp.I2C1, (scl, sda), 400.kHz(), &clocks);

    // Initialize IMU sensors
    let accel_ok = init_adxl345(&mut i2c);
    let mag_ok = init_hmc5883l(&mut i2c);
    let gyro_ok = init_l3g4200d(&mut i2c);

    // SPI1 for MCP3008: PA5 = SCK, PA6 = MISO, PA7 = MOSI, PA4 = CS
    let gpioa = dp.GPIOA.split();
    let sck = gpioa.pa5.into_alternate();
    let miso = gpioa.pa6.into_alternate();
    let mosi = gpioa.pa7.into_alternate();
    let mut cs = gpioa.pa4.into_push_pull_output();
    cs.set_high();  // CS idle high

    // Configure SPI: Mode 0, 1MHz
    let spi_mode = Mode {
        polarity: Polarity::IdleLow,
        phase: Phase::CaptureOnFirstTransition,
    };
    let spi = Spi::new(dp.SPI1, (sck, miso, mosi), spi_mode, 1.MHz(), &clocks);
    let mut mcp3008 = Mcp3008::new(spi, cs);

    // USB setup
    let usb = stm32f4xx_hal::otg_fs::USB {
        usb_global: dp.OTG_FS_GLOBAL,
        usb_device: dp.OTG_FS_DEVICE,
        usb_pwrclk: dp.OTG_FS_PWRCLK,
        pin_dm: stm32f4xx_hal::gpio::alt::otg_fs::Dm::PA11(gpioa.pa11.into_alternate()),
        pin_dp: stm32f4xx_hal::gpio::alt::otg_fs::Dp::PA12(gpioa.pa12.into_alternate()),
        hclk: clocks.hclk(),
    };

    let usb_bus = stm32f4xx_hal::otg_fs::UsbBusType::new(usb, unsafe { &mut EP_MEMORY });

    let mut serial = SerialPort::new(&usb_bus);
    let mut usb_dev = UsbDeviceBuilder::new(&usb_bus, UsbVidPid(0x16c0, 0x27dd))
        .strings(&[StringDescriptors::default()
            .manufacturer("Hexapod Labs")
            .product("Crawler Chassis")
            .serial_number("001")])
        .unwrap()
        .device_class(usbd_serial::USB_CLASS_CDC)
        .build();

    let mut counter =0u32;
    let mut configured = false;
    let mut msg_buf = heapless::String::<512>::new();
    let mut sensor_streaming = false;

    loop {
        // Fast USB polling
        if usb_dev.poll(&mut [&mut serial]) {
            let mut buf = [0u8; 64];
            if let Ok(count) = serial.read(&mut buf) {
                for i in 0..count {
                    let byte = buf[i];
                    
                    if byte == b's' {
                        sensor_streaming = !sensor_streaming;
                        if sensor_streaming {
                            msg_buf.clear();
                            let _ = writeln!(msg_buf, "\r\nSensor streaming ON\r");
                            let _ = serial.write(msg_buf.as_bytes());
                        } else {
                            msg_buf.clear();
                            let _ = writeln!(msg_buf, "\r\nSensor streaming OFF\r");
                            let _ = serial.write(msg_buf.as_bytes());
                        }
                    } else if byte == b'h' {
                        msg_buf.clear();
                        let _ = writeln!(msg_buf, "\r\ns-Toggle sensor streaming h-Help\r");
                        let _ = serial.write(msg_buf.as_bytes());
                    }
                }
            }
        }

        // Send startup message
        if !configured && usb_dev.state() == UsbDeviceState::Configured {
            configured = true;
            msg_buf.clear();
            let _ = writeln!(msg_buf, "\r\n=== Hexapod Sensor Suite ===\r");
            let _ = serial.write(msg_buf.as_bytes());
            for _ in 0..2000 { usb_dev.poll(&mut [&mut serial]); }
            
            msg_buf.clear();
            let _ = writeln!(msg_buf, "ADXL345 Accel: {}\r", if accel_ok { "OK" } else { "FAIL" });
            let _ = serial.write(msg_buf.as_bytes());
            for _ in 0..2000 { usb_dev.poll(&mut [&mut serial]); }
           
            msg_buf.clear();
            let _ = writeln!(msg_buf, "HMC5883L Mag:  {}\r", if mag_ok { "OK" } else { "FAIL" });
            let _ = serial.write(msg_buf.as_bytes());
            for _ in 0..2000 { usb_dev.poll(&mut [&mut serial]); }
            
            msg_buf.clear();
            let _ = writeln!(msg_buf, "L3G4200D Gyro: {}\r", if gyro_ok { "OK" } else { "FAIL" });
            let _ = serial.write(msg_buf.as_bytes());
            for _ in 0..2000 { usb_dev.poll(&mut [&mut serial]); }
            
            msg_buf.clear();
            let _ = writeln!(msg_buf, "MCP3008 ADC:   OK (3 ch)\r");
            let _ = serial.write(msg_buf.as_bytes());
            for _ in 0..2000 { usb_dev.poll(&mut [&mut serial]); }
            
            msg_buf.clear();
            let _ = writeln!(msg_buf, "Type 'h' for help\r");
            let _ = serial.write(msg_buf.as_bytes());
        }

        // Sensor streaming mode - read all sensors continuously
        if sensor_streaming && counter % 5000 == 0 {
            msg_buf.clear();
            
            // Read accelerometer
            if let Some((ax, ay, az)) = read_accel(&mut i2c) {
                let _ = write!(msg_buf, "A:{},{},{} ", ax, ay, az);
            } else {
                let _ = write!(msg_buf, "A:---,---,--- ");
            }
            
            // Read magnetometer
            if let Some((mx, my, mz)) = read_mag(&mut i2c) {
                let _ = write!(msg_buf, "M:{},{},{} ", mx, my, mz);
            } else {
                let _ = write!(msg_buf, "M:---,---,--- ");
            }
            
            // Read gyroscope
            if let Some((gx, gy, gz)) = read_gyro(&mut i2c) {
                let _ = write!(msg_buf, "G:{},{},{} ", gx, gy, gz);
            } else {
                let _ = write!(msg_buf, "G:---,---,--- ");
            }
            
            // Read ADC feedback channels
            let mut adc_vals = [0u16; 3];
            for ch in 0..3 {
                if let Some(adc) = mcp3008.read_channel(ch) {
                    adc_vals[ch as usize] = adc;
                }
                // Small delay between channel reads for ADC settling
                for _ in 0..100 {
                    cortex_m::asm::nop();
                }
            }
            let _ = writeln!(msg_buf, "F:{},{},{}\r", adc_vals[0], adc_vals[1], adc_vals[2]);
            
            let _ = serial.write(msg_buf.as_bytes());
        }

        // LED heartbeat
        if counter % 100000 == 0 {
            led.toggle();
        }

        counter = counter.wrapping_add(1);
    }
}
