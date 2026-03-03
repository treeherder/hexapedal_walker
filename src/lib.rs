#![no_std]

// Hexapod library modules - work in progress
// Uncomment as we develop and test each module

// Servo controller module
// Manages 18 servos via two PCA9685 PWM drivers
pub mod servo;

// Analog feedback module
// Reads servo potentiometer feedback via MCP3008 ADC
pub mod feedback;

// IMU interface module
// Handles motion sensing and orientation
// pub mod imu;

// Gait controller module
// Implements hexapod walking gaits and motion control
// pub mod gait;

// Communication module
// Handles commands from the main computer
// pub mod comms;
