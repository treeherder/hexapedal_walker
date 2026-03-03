/// IMU interface module for GY-80 10DOF sensor module.
///
/// The GY-80 contains:
/// - ADXL345: 3-axis accelerometer (±16g)
/// - L3G4200D: 3-axis gyroscope (±2000°/s)
/// - HMC5883L: 3-axis magnetometer (±8 gauss)
/// - BMP085: Barometric pressure/temperature sensor
///
/// 10 Degrees of Freedom:
/// - 3-axis accelerometer (3 DOF)
/// - 3-axis gyroscope (3 DOF)
/// - 3-axis magnetometer (3 DOF)
/// - Barometric altitude (1 DOF)

use core::result::Result;
use embedded_hal::i2c::I2c;

// GY-80 I2C addresses
const ADXL345_ADDR: u8 = 0x53;      // Accelerometer
const L3G4200D_ADDR: u8 = 0x69;     // Gyroscope
const HMC5883L_ADDR: u8 = 0x1E;     // Magnetometer
const BMP085_ADDR: u8 = 0x77;       // Barometer

// ADXL345 registers
const ADXL345_POWER_CTL: u8 = 0x2D;
const ADXL345_DATA_FORMAT: u8 = 0x31;
const ADXL345_DATAX0: u8 = 0x32;
const ADXL345_BW_RATE: u8 = 0x2C;

// L3G4200D registers
const L3G4200D_CTRL_REG1: u8 = 0x20;
const L3G4200D_CTRL_REG4: u8 = 0x23;
const L3G4200D_OUT_X_L: u8 = 0x28;

// HMC5883L registers
const HMC5883L_CONFIG_A: u8 = 0x00;
const HMC5883L_CONFIG_B: u8 = 0x01;
const HMC5883L_MODE: u8 = 0x02;
const HMC5883L_DATA_X_MSB: u8 = 0x03;

// BMP085 registers
const BMP085_CONTROL: u8 = 0xF4;
const BMP085_RESULT: u8 = 0xF6;
const BMP085_TEMP_CMD: u8 = 0x2E;
const BMP085_PRESSURE_CMD: u8 = 0x34;

/// 3D vector for accelerometer, gyroscope, magnetometer data
#[derive(Debug, Clone, Copy)]
pub struct Vector3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Vector3 {
    pub fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }

    pub fn zero() -> Self {
        Self { x: 0.0, y: 0.0, z: 0.0 }
    }
}

/// Euler angles for orientation representation (in radians)
#[derive(Debug, Clone, Copy)]
pub struct EulerAngles {
    pub roll: f32,   // Rotation around X-axis (rad)
    pub pitch: f32,  // Rotation around Y-axis (rad)
    pub yaw: f32,    // Rotation around Z-axis / heading (rad)
}

impl EulerAngles {
    pub fn new(roll: f32, pitch: f32, yaw: f32) -> Self {
        Self { roll, pitch, yaw }
    }

    pub fn zero() -> Self {
        Self { roll: 0.0, pitch: 0.0, yaw: 0.0 }
    }
}

/// Quaternion for orientation representation
#[derive(Debug, Clone, Copy)]
pub struct Quaternion {
    pub w: f32,
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Quaternion {
    pub fn new(w: f32, x: f32, y: f32, z: f32) -> Self {
        Self { w, x, y, z }
    }

    pub fn identity() -> Self {
        Self { w: 1.0, x: 0.0, y: 0.0, z: 0.0 }
    }

    /// Convert quaternion to Euler angles (roll, pitch, yaw)
    pub fn to_euler(&self) -> EulerAngles {
        let roll = libm::atan2f(
            2.0 * (self.w * self.x + self.y * self.z),
            1.0 - 2.0 * (self.x * self.x + self.y * self.y),
        );
        let pitch = libm::asinf(2.0 * (self.w * self.y - self.z * self.x));
        let yaw = libm::atan2f(
            2.0 * (self.w * self.z + self.x * self.y),
            1.0 - 2.0 * (self.y * self.y + self.z * self.z),
        );
        EulerAngles::new(roll, pitch, yaw)
    }
}

/// Complete IMU data structure with all 10-DOF sensor data
#[derive(Debug, Clone, Copy)]
pub struct ImuData {
    // Raw sensor data
    pub accel: Vector3,       // Raw acceleration in m/s² (includes gravity)
    pub gyro: Vector3,        // Angular velocity in rad/s
    pub mag: Vector3,         // Magnetic field in µT (microtesla)
    pub altitude: f32,        // Altitude in meters (from barometer)
    
    // Computed orientation
    pub orientation: Quaternion,  // Orientation quaternion
    pub euler: EulerAngles,       // Euler angles (roll, pitch, yaw) in radians
    
    // Derived data
    pub linear_accel: Vector3,    // Linear acceleration (gravity compensated) in m/s²
    pub heading: f32,             // Compass heading in radians (0 = North, clockwise)
}

/// Generic IMU interface
pub trait Imu {
    type Error;

    /// Read complete sensor data (all 10-DOF)
    fn read_all(&mut self) -> Result<ImuData, Self::Error>;

    /// Read only accelerometer data
    fn read_accel(&mut self) -> Result<Vector3, Self::Error>;

    /// Read only gyroscope data
    fn read_gyro(&mut self) -> Result<Vector3, Self::Error>;

    /// Read only magnetometer data
    fn read_mag(&mut self) -> Result<Vector3, Self::Error>;

    /// Read altitude from barometer
    fn read_altitude(&mut self) -> Result<f32, Self::Error>;

    /// Calibrate the IMU (collect offsets for accel, gyro, mag)
    fn calibrate(&mut self) -> Result<(), Self::Error>;

    /// Reset the orientation to current position
    fn reset_orientation(&mut self) -> Result<(), Self::Error>;

    /// Set magnetic declination for accurate heading (in radians)
    fn set_magnetic_declination(&mut self, declination: f32);
}

/// GY-80 IMU controller implementation
pub struct ImuController<I2C> {
    i2c: I2C,
    data: ImuData,
    magnetic_declination: f32,
    accel_offset: Vector3,
    gyro_offset: Vector3,
    mag_offset: Vector3,
    mag_scale: Vector3,
    bmp085_calibration: Bmp085Cal,
    sea_level_pressure: f32,  // Reference pressure in Pa for altitude calculation
}

#[derive(Clone, Copy)]
struct Bmp085Cal {
    ac1: i16,
    ac2: i16,
    ac3: i16,
    ac4: u16,
    ac5: u16,
    ac6: u16,
    b1: i16,
    b2: i16,
    mb: i16,
    mc: i16,
    md: i16,
}

impl Default for Bmp085Cal {
    fn default() -> Self {
        Self {
            ac1: 0, ac2: 0, ac3: 0, ac4: 0, ac5: 0, ac6: 0,
            b1: 0, b2: 0, mb: 0, mc: 0, md: 0,
        }
    }
}

impl<I2C, E> ImuController<I2C>
where
    I2C: I2c<Error = E>,
{
    /// Create a new GY-80 controller and initialize all sensors
    pub fn new(mut i2c: I2C) -> Result<Self, E> {
        let mut controller = Self {
            i2c,
            data: ImuData::zero(),
            magnetic_declination: 0.0,
            accel_offset: Vector3::zero(),
            gyro_offset: Vector3::zero(),
            mag_offset: Vector3::zero(),
            mag_scale: Vector3::new(1.0, 1.0, 1.0),
            bmp085_calibration: Bmp085Cal::default(),
            sea_level_pressure: 101325.0, // Standard sea level pressure in Pa
        };

        controller.init_adxl345()?;
        controller.init_l3g4200d()?;
        controller.init_hmc5883l()?;
        controller.init_bmp085()?;

        Ok(controller)
    }

    /// Initialize ADXL345 accelerometer
    fn init_adxl345(&mut self) -> Result<(), E> {
        // Set to measurement mode
        self.i2c.write(ADXL345_ADDR, &[ADXL345_POWER_CTL, 0x08])?;
        
        // Set data format: full resolution, ±16g
        self.i2c.write(ADXL345_ADDR, &[ADXL345_DATA_FORMAT, 0x0B])?;
        
        // Set data rate to 100 Hz
        self.i2c.write(ADXL345_ADDR, &[ADXL345_BW_RATE, 0x0A])?;
        
        Ok(())
    }

    /// Initialize L3G4200D gyroscope
    fn init_l3g4200d(&mut self) -> Result<(), E> {
        // Enable all axes, 200 Hz, 50 Hz cutoff
        self.i2c.write(L3G4200D_ADDR, &[L3G4200D_CTRL_REG1, 0x6F])?;
        
        // Set scale to 2000 dps
        self.i2c.write(L3G4200D_ADDR, &[L3G4200D_CTRL_REG4, 0x20])?;
        
        Ok(())
    }

    /// Initialize HMC5883L magnetometer
    fn init_hmc5883l(&mut self) -> Result<(), E> {
        // Set to 8 samples averaged, 75 Hz output rate
        self.i2c.write(HMC5883L_ADDR, &[HMC5883L_CONFIG_A, 0x78])?;
        
        // Set gain to ±1.3 Ga (default)
        self.i2c.write(HMC5883L_ADDR, &[HMC5883L_CONFIG_B, 0x20])?;
        
        // Set continuous measurement mode
        self.i2c.write(HMC5883L_ADDR, &[HMC5883L_MODE, 0x00])?;
        
        Ok(())
    }

    /// Initialize BMP085 barometer and read calibration data
    fn init_bmp085(&mut self) -> Result<(), E> {
        // Read calibration coefficients
        let mut cal_data = [0u8; 22];
        self.i2c.write_read(BMP085_ADDR, &[0xAA], &mut cal_data)?;
        
        self.bmp085_calibration.ac1 = i16::from_be_bytes([cal_data[0], cal_data[1]]);
        self.bmp085_calibration.ac2 = i16::from_be_bytes([cal_data[2], cal_data[3]]);
        self.bmp085_calibration.ac3 = i16::from_be_bytes([cal_data[4], cal_data[5]]);
        self.bmp085_calibration.ac4 = u16::from_be_bytes([cal_data[6], cal_data[7]]);
        self.bmp085_calibration.ac5 = u16::from_be_bytes([cal_data[8], cal_data[9]]);
        self.bmp085_calibration.ac6 = u16::from_be_bytes([cal_data[10], cal_data[11]]);
        self.bmp085_calibration.b1 = i16::from_be_bytes([cal_data[12], cal_data[13]]);
        self.bmp085_calibration.b2 = i16::from_be_bytes([cal_data[14], cal_data[15]]);
        self.bmp085_calibration.mb = i16::from_be_bytes([cal_data[16], cal_data[17]]);
        self.bmp085_calibration.mc = i16::from_be_bytes([cal_data[18], cal_data[19]]);
        self.bmp085_calibration.md = i16::from_be_bytes([cal_data[20], cal_data[21]]);
        
        Ok(())
    }

    /// Read ADXL345 accelerometer (returns m/s²)
    fn read_adxl345(&mut self) -> Result<Vector3, E> {
        let mut data = [0u8; 6];
        self.i2c.write_read(ADXL345_ADDR, &[ADXL345_DATAX0], &mut data)?;
        
        let x = i16::from_le_bytes([data[0], data[1]]);
        let y = i16::from_le_bytes([data[2], data[3]]);
        let z = i16::from_le_bytes([data[4], data[5]]);
        
        // ADXL345 in full resolution mode: 4mg/LSB (0.0039 m/s² per LSB)
        const SCALE: f32 = 0.0039 * GRAVITY;
        
        Ok(Vector3::new(
            x as f32 * SCALE - self.accel_offset.x,
            y as f32 * SCALE - self.accel_offset.y,
            z as f32 * SCALE - self.accel_offset.z,
        ))
    }

    /// Read L3G4200D gyroscope (returns rad/s)
    fn read_l3g4200d(&mut self) -> Result<Vector3, E> {
        let mut data = [0u8; 6];
        // Auto-increment register address
        self.i2c.write_read(L3G4200D_ADDR, &[L3G4200D_OUT_X_L | 0x80], &mut data)?;
        
        let x = i16::from_le_bytes([data[0], data[1]]);
        let y = i16::from_le_bytes([data[2], data[3]]);
        let z = i16::from_le_bytes([data[4], data[5]]);
        
        // L3G4200D at 2000 dps: 70 mdps/LSB
        const SCALE: f32 = 0.070 * DEG_TO_RAD;
        
        Ok(Vector3::new(
            x as f32 * SCALE - self.gyro_offset.x,
            y as f32 * SCALE - self.gyro_offset.y,
            z as f32 * SCALE - self.gyro_offset.z,
        ))
    }

    /// Read HMC5883L magnetometer (returns µT)
    fn read_hmc5883l(&mut self) -> Result<Vector3, E> {
        let mut data = [0u8; 6];
        self.i2c.write_read(HMC5883L_ADDR, &[HMC5883L_DATA_X_MSB], &mut data)?;
        
        // Note: HMC5883L has X, Z, Y order
        let x = i16::from_be_bytes([data[0], data[1]]);
        let z = i16::from_be_bytes([data[2], data[3]]);
        let y = i16::from_be_bytes([data[4], data[5]]);
        
        // HMC5883L at ±1.3 Ga gain: 1090 LSB/Ga = 0.92 µT/LSB
        const SCALE: f32 = 0.92;
        
        Ok(Vector3::new(
            (x as f32 * SCALE - self.mag_offset.x) * self.mag_scale.x,
            (y as f32 * SCALE - self.mag_offset.y) * self.mag_scale.y,
            (z as f32 * SCALE - self.mag_offset.z) * self.mag_scale.z,
        ))
    }

    /// Read BMP085 pressure and calculate altitude (returns meters)
    /// Note: This is a simplified implementation without proper delays
    fn read_bmp085_altitude(&mut self) -> Result<f32, E> {
        // Request temperature
        self.i2c.write(BMP085_ADDR, &[BMP085_CONTROL, BMP085_TEMP_CMD])?;
        // TODO: Add proper delay for conversion (4.5ms)
        
        // Read raw temperature
        let mut temp_data = [0u8; 2];
        self.i2c.write_read(BMP085_ADDR, &[BMP085_RESULT], &mut temp_data)?;
        let ut = u16::from_be_bytes(temp_data) as i32;
        
        // Request pressure (oversampling = 0)
        self.i2c.write(BMP085_ADDR, &[BMP085_CONTROL, BMP085_PRESSURE_CMD])?;
        // TODO: Add proper delay for conversion (4.5ms for oss=0)
        
        // Read raw pressure
        let mut press_data = [0u8; 3];
        self.i2c.write_read(BMP085_ADDR, &[BMP085_RESULT], &mut press_data)?;
        let up = ((press_data[0] as i32) << 16 | (press_data[1] as i32) << 8 | press_data[2] as i32) >> 8;
        
        // Calculate true temperature
        let cal = &self.bmp085_calibration;
        let x1 = ((ut - cal.ac6 as i32) * cal.ac5 as i32) >> 15;
        let x2 = (cal.mc as i32 * 2048) / (x1 + cal.md as i32);
        let b5 = x1 + x2;
        
        // Calculate true pressure
        let b6 = b5 - 4000;
        let mut x1 = (cal.b2 as i32 * ((b6 * b6) >> 12)) >> 11;
        let mut x2 = (cal.ac2 as i32 * b6) >> 11;
        let x3 = x1 + x2;
        let b3 = (((cal.ac1 as i32 * 4 + x3) << 0) + 2) / 4;
        x1 = (cal.ac3 as i32 * b6) >> 13;
        x2 = (cal.b1 as i32 * ((b6 * b6) >> 12)) >> 16;
        let x3 = ((x1 + x2) + 2) >> 2;
        let b4 = (cal.ac4 as u32 * (x3 as u32 + 32768)) >> 15;
        let b7 = ((up - b3) as u32) * (50000 >> 0);
        
        let p = if b7 < 0x80000000 {
            ((b7 * 2) / b4) as i32
        } else {
            ((b7 / b4) * 2) as i32
        };
        
        x1 = (p >> 8) * (p >> 8);
        x1 = (x1 * 3038) >> 16;
        x2 = (-7357 * p) >> 16;
        let pressure = p + ((x1 + x2 + 3791) >> 4);
        
        // Calculate altitude from pressure
        // h = 44330 * (1 - (p/p0)^(1/5.255))
        let altitude = 44330.0 * (1.0 - libm::powf(
            pressure as f32 / self.sea_level_pressure,
            1.0 / 5.255,
        ));
        
        Ok(altitude)
    }

    /// Update sensor fusion and compute orientation
    /// This is a simplified complementary filter
    /// dt: time delta in seconds since last update
    fn update_orientation(&mut self, dt: f32) {
        // Simple complementary filter for roll and pitch from accel and gyro
        let accel_roll = libm::atan2f(self.data.accel.y, self.data.accel.z);
        let accel_pitch = libm::atan2f(
            -self.data.accel.x,
            libm::sqrtf(self.data.accel.y * self.data.accel.y + self.data.accel.z * self.data.accel.z),
        );
        
        // Integrate gyro
        let alpha = 0.98; // Complementary filter coefficient
        self.data.euler.roll = alpha * (self.data.euler.roll + self.data.gyro.x * dt) 
            + (1.0 - alpha) * accel_roll;
        self.data.euler.pitch = alpha * (self.data.euler.pitch + self.data.gyro.y * dt)
            + (1.0 - alpha) * accel_pitch;
        
        // Calculate yaw from magnetometer (tilt compensated)
        let cos_roll = libm::cosf(self.data.euler.roll);
        let sin_roll = libm::sinf(self.data.euler.roll);
        let cos_pitch = libm::cosf(self.data.euler.pitch);
        let sin_pitch = libm::sinf(self.data.euler.pitch);
        
        let mag_x = self.data.mag.x * cos_pitch 
            + self.data.mag.y * sin_roll * sin_pitch 
            + self.data.mag.z * cos_roll * sin_pitch;
        let mag_y = self.data.mag.y * cos_roll - self.data.mag.z * sin_roll;
        
        self.data.euler.yaw = libm::atan2f(-mag_y, mag_x);
        self.data.heading = self.data.euler.yaw;
        
        // Convert Euler to quaternion
        let cy = libm::cosf(self.data.euler.yaw * 0.5);
        let sy = libm::sinf(self.data.euler.yaw * 0.5);
        let cp = libm::cosf(self.data.euler.pitch * 0.5);
        let sp = libm::sinf(self.data.euler.pitch * 0.5);
        let cr = libm::cosf(self.data.euler.roll * 0.5);
        let sr = libm::sinf(self.data.euler.roll * 0.5);
        
        self.data.orientation.w = cr * cp * cy + sr * sp * sy;
        self.data.orientation.x = sr * cp * cy - cr * sp * sy;
        self.data.orientation.y = cr * sp * cy + sr * cp * sy;
        self.data.orientation.z = cr * cp * sy - sr * sp * cy;
        
        // Calculate linear acceleration (remove gravity)
        let gx = 2.0 * (self.data.orientation.x * self.data.orientation.z - self.data.orientation.w * self.data.orientation.y);
        let gy = 2.0 * (self.data.orientation.w * self.data.orientation.x + self.data.orientation.y * self.data.orientation.z);
        let gz = self.data.orientation.w * self.data.orientation.w - self.data.orientation.x * self.data.orientation.x 
            - self.data.orientation.y * self.data.orientation.y + self.data.orientation.z * self.data.orientation.z;
        
        self.data.linear_accel.x = self.data.accel.x - gx * GRAVITY;
        self.data.linear_accel.y = self.data.accel.y - gy * GRAVITY;
        self.data.linear_accel.z = self.data.accel.z - gz * GRAVITY;
    }

    /// Read all sensors and update complete IMU data with sensor fusion
    pub fn update(&mut self, dt: f32) -> Result<(), E> {
        self.data.accel = self.read_adxl345()?;
        self.data.gyro = self.read_l3g4200d()?;
        self.data.mag = self.read_hmc5883l()?;
        self.data.altitude = self.read_bmp085_altitude()?;
        
        self.update_orientation(dt);
        
        Ok(())
    }

    /// Get the latest IMU data
    pub fn get_data(&self) -> &ImuData {
        &self.data
    }

    /// Get current orientation as Euler angles
    pub fn get_euler(&self) -> EulerAngles {
        self.data.euler
    }

    /// Get current heading (corrected for magnetic declination)
    pub fn get_heading(&self) -> f32 {
        self.data.heading + self.magnetic_declination
    }

    /// Check if the robot is level (within tolerance in radians)
    pub fn is_level(&self, tolerance: f32) -> bool {
        libm::fabsf(self.data.euler.roll) < tolerance
            && libm::fabsf(self.data.euler.pitch) < tolerance
    }

    /// Get tilt magnitude (combined roll and pitch)
    pub fn get_tilt_magnitude(&self) -> f32 {
        libm::sqrtf(
            self.data.euler.roll * self.data.euler.roll
                + self.data.euler.pitch * self.data.euler.pitch,
        )
    }

    /// Set magnetic declination for accurate heading (in radians)
    pub fn set_magnetic_declination(&mut self, declination: f32) {
        self.magnetic_declination = declination;
    }

    /// Set sea level pressure reference for altitude calculation (in Pa)
    pub fn set_sea_level_pressure(&mut self, pressure: f32) {
        self.sea_level_pressure = pressure;
    }

    /// Calibrate sensors by collecting offsets
    /// Device should be stationary and level during calibration
    pub fn calibrate(&mut self, samples: u16) -> Result<(), E> {
        let mut accel_sum = Vector3::zero();
        let mut gyro_sum = Vector3::zero();
        
        // Collect samples
        for _ in 0..samples {
            let accel = self.read_adxl345()?;
            let gyro = self.read_l3g4200d()?;
            
            accel_sum.x += accel.x;
            accel_sum.y += accel.y;
            accel_sum.z += accel.z;
            
            gyro_sum.x += gyro.x;
            gyro_sum.y += gyro.y;
            gyro_sum.z += gyro.z;
        }
        
        let n = samples as f32;
        
        // Calculate offsets
        self.gyro_offset.x = gyro_sum.x / n;
        self.gyro_offset.y = gyro_sum.y / n;
        self.gyro_offset.z = gyro_sum.z / n;
        
        // For accelerometer, Z should be +1g when level
        self.accel_offset.x = accel_sum.x / n;
        self.accel_offset.y = accel_sum.y / n;
        self.accel_offset.z = (accel_sum.z / n) - GRAVITY;
        
        Ok(())
    }

    /// Calibrate magnetometer (hard iron offset and soft iron scale)
    /// Rotate the sensor in all directions during calibration
    pub fn calibrate_magnetometer(&mut self, _samples: u16) -> Result<(), E> {
        // TODO: Implement full magnetometer calibration
        // This requires collecting min/max values while rotating the sensor
        // For now, just reset to defaults
        self.mag_offset = Vector3::zero();
        self.mag_scale = Vector3::new(1.0, 1.0, 1.0);
        Ok(())
    }

    /// Reset orientation to current position (level)
    pub fn reset_orientation(&mut self) {
        self.data.euler = EulerAngles::zero();
        self.data.orientation = Quaternion::identity();
    }
}

// Implement the Imu trait
impl<I2C, E> Imu for ImuController<I2C>
where
    I2C: I2c<Error = E>,
{
    type Error = E;

    fn read_all(&mut self) -> Result<ImuData, Self::Error> {
        self.data.accel = self.read_adxl345()?;
        self.data.gyro = self.read_l3g4200d()?;
        self.data.mag = self.read_hmc5883l()?;
        self.data.altitude = self.read_bmp085_altitude()?;
        Ok(self.data)
    }

    fn read_accel(&mut self) -> Result<Vector3, Self::Error> {
        self.read_adxl345()
    }

    fn read_gyro(&mut self) -> Result<Vector3, Self::Error> {
        self.read_l3g4200d()
    }

    fn read_mag(&mut self) -> Result<Vector3, Self::Error> {
        self.read_hmc5883l()
    }

    fn read_altitude(&mut self) -> Result<f32, Self::Error> {
        self.read_bmp085_altitude()
    }

    fn calibrate(&mut self) -> Result<(), Self::Error> {
        self.calibrate(100) // Use 100 samples for calibration
    }

    fn reset_orientation(&mut self) -> Result<(), Self::Error> {
        self.reset_orientation();
        Ok(())
    }

    fn set_magnetic_declination(&mut self, declination: f32) {
        self.set_magnetic_declination(declination);
    }
}

// Useful constants
pub const GRAVITY: f32 = 9.80665; // Standard gravity in m/s²
pub const DEG_TO_RAD: f32 = 0.017453292519943295; // π/180
pub const RAD_TO_DEG: f32 = 57.29577951308232; // 180/π

impl ImuData {
    /// Create a new ImuData with zero/default values
    pub fn zero() -> Self {
        Self {
            accel: Vector3::zero(),
            gyro: Vector3::zero(),
            mag: Vector3::zero(),
            altitude: 0.0,
            orientation: Quaternion::identity(),
            euler: EulerAngles::zero(),
            linear_accel: Vector3::zero(),
            heading: 0.0,
        }
    }

    /// Get magnitude of acceleration vector
    pub fn accel_magnitude(&self) -> f32 {
        libm::sqrtf(
            self.accel.x * self.accel.x
                + self.accel.y * self.accel.y
                + self.accel.z * self.accel.z,
        )
    }

    /// Get magnitude of gyroscope vector (total angular velocity)
    pub fn gyro_magnitude(&self) -> f32 {
        libm::sqrtf(
            self.gyro.x * self.gyro.x + self.gyro.y * self.gyro.y + self.gyro.z * self.gyro.z,
        )
    }

    /// Get magnitude of magnetic field vector
    pub fn mag_magnitude(&self) -> f32 {
        libm::sqrtf(self.mag.x * self.mag.x + self.mag.y * self.mag.y + self.mag.z * self.mag.z)
    }
}

impl Vector3 {
    /// Get magnitude of the vector
    pub fn magnitude(&self) -> f32 {
        libm::sqrtf(self.x * self.x + self.y * self.y + self.z * self.z)
    }

    /// Normalize the vector (make unit length)
    pub fn normalize(&self) -> Self {
        let mag = self.magnitude();
        if mag > 0.0 {
            Self {
                x: self.x / mag,
                y: self.y / mag,
                z: self.z / mag,
            }
        } else {
            *self
        }
    }

    /// Dot product with another vector
    pub fn dot(&self, other: &Vector3) -> f32 {
        self.x * other.x + self.y * other.y + self.z * other.z
    }

    /// Cross product with another vector
    pub fn cross(&self, other: &Vector3) -> Self {
        Self {
            x: self.y * other.z - self.z * other.y,
            y: self.z * other.x - self.x * other.z,
            z: self.x * other.y - self.y * other.x,
        }
    }
}

impl EulerAngles {
    /// Convert degrees to radians
    pub fn from_degrees(roll_deg: f32, pitch_deg: f32, yaw_deg: f32) -> Self {
        Self {
            roll: roll_deg * DEG_TO_RAD,
            pitch: pitch_deg * DEG_TO_RAD,
            yaw: yaw_deg * DEG_TO_RAD,
        }
    }

    /// Convert to degrees
    pub fn to_degrees(&self) -> (f32, f32, f32) {
        (
            self.roll * RAD_TO_DEG,
            self.pitch * RAD_TO_DEG,
            self.yaw * RAD_TO_DEG,
        )
    }
}

