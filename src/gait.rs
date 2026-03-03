/// Gait controller for hexapod locomotion
use crate::servo::{NUM_LEGS, SERVOS_PER_LEG};

/// Leg position in 3D space (inverse kinematics result)
#[derive(Debug, Clone, Copy)]
pub struct LegPosition {
    pub x: f32, // Forward/backward
    pub y: f32, // Left/right (lateral)
    pub z: f32, // Up/down (vertical)
}

/// Joint angles for one leg (coxa, femur, tibia)
#[derive(Debug, Clone, Copy)]
pub struct LegAngles {
    pub coxa: f32,  // Hip rotation (degrees)
    pub femur: f32, // Upper leg angle (degrees)
    pub tibia: f32, // Lower leg angle (degrees)
}

/// Hexapod gait types
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum GaitType {
    Tripod,     // 3 legs move at once (fast, less stable)
    Wave,       // One leg at a time (slow, very stable)
    Ripple,     // Two tripods with overlap
}

/// Gait controller
pub struct GaitController {
    gait_type: GaitType,
    leg_positions: [LegPosition; NUM_LEGS],
    leg_angles: [LegAngles; NUM_LEGS],
    step_height: f32,
    stride_length: f32,
}

impl GaitController {
    /// Create a new gait controller with default neutral stance
    pub fn new() -> Self {
        Self {
            gait_type: GaitType::Tripod,
            leg_positions: [LegPosition { x: 0.0, y: 0.0, z: -10.0 }; NUM_LEGS],
            leg_angles: [LegAngles { coxa: 0.0, femur: 45.0, tibia: -90.0 }; NUM_LEGS],
            step_height: 2.0,
            stride_length: 5.0,
        }
    }

    /// Set the gait type
    pub fn set_gait(&mut self, gait: GaitType) {
        self.gait_type = gait;
    }

    /// Update gait cycle
    /// velocity: (forward, lateral, rotation) velocities
    /// dt: time step in seconds
    pub fn update(&mut self, velocity: (f32, f32, f32), dt: f32) {
        // TODO: Implement gait state machine
        // - Track phase for each leg
        // - Calculate leg trajectories
        // - Apply inverse kinematics
        // - Update leg_angles
    }

    /// Get joint angles for a specific leg
    pub fn get_leg_angles(&self, leg_id: usize) -> Option<&LegAngles> {
        if leg_id < NUM_LEGS {
            Some(&self.leg_angles[leg_id])
        } else {
            None
        }
    }

    /// Inverse kinematics for one leg
    /// pos: Target position in leg coordinate frame
    /// Returns joint angles
    pub fn inverse_kinematics(&self, pos: &LegPosition) -> LegAngles {
        // TODO: Implement proper IK for your leg dimensions
        // This is a placeholder
        
        // Typical hexapod leg segment lengths (in cm, adjust for your robot)
        let coxa_length = 2.5;
        let femur_length = 6.0;
        let tibia_length = 8.0;

        // Simple 2D IK in the leg plane
        let horizontal_dist = (pos.x * pos.x + pos.y * pos.y).sqrt();
        let coxa_angle = pos.y.atan2(pos.x).to_degrees();
        
        let adjusted_horizontal = horizontal_dist - coxa_length;
        let height = pos.z.abs();
        
        // Two-segment IK
        let reach = (adjusted_horizontal * adjusted_horizontal + height * height).sqrt();
        let reach_clamped = reach.min(femur_length + tibia_length).max((femur_length - tibia_length).abs());
        
        let cos_elbow = (femur_length * femur_length + tibia_length * tibia_length - reach_clamped * reach_clamped) 
            / (2.0 * femur_length * tibia_length);
        let elbow_angle = cos_elbow.clamp(-1.0, 1.0).acos();
        
        let angle_to_target = height.atan2(adjusted_horizontal);
        let cos_shoulder = (femur_length * femur_length + reach_clamped * reach_clamped - tibia_length * tibia_length)
            / (2.0 * femur_length * reach_clamped);
        let shoulder_offset = cos_shoulder.clamp(-1.0, 1.0).acos();
        
        LegAngles {
            coxa: coxa_angle,
            femur: (angle_to_target + shoulder_offset).to_degrees(),
            tibia: -(180.0 - elbow_angle.to_degrees()),
        }
    }
}

impl Default for GaitController {
    fn default() -> Self {
        Self::new()
    }
}
