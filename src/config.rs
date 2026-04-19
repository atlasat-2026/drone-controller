use nalgebra::{vector, Vector3};
use serde::Deserialize;

#[repr(C)]
#[derive(Debug, Deserialize, Clone)]
pub struct ControllerStackConfig {
    /// PID for the rotation (angle → angular rate) layer
    #[serde(default)]
    pub rotation_pid: PidConfig,

    #[serde(default)]
    pub linvel_pid: PidConfig,

    #[serde(default)]
    pub position_pid: PidConfig,

    /// PID for the angular rate (angular rate → torque) layer
    pub rate_pid: PidConfig,

    /// Maximum angular rate (rad/s) that joystick input maps to
    pub max_rate: f32,
    pub max_linvel: f32,
}

#[repr(C)]
pub struct ControllerConfig {
    pub stack: ControllerStackConfig,

    // For each motor, [Roll, Pitch, Yaw] (Rotation around x,y,z)
    pub motor_map: [[f32; 3]; 4],

    pub mass: f32,

    // Per Motor
    pub max_thrust: f32,

    // Per Motor
    pub max_torque: f32,
}

#[repr(C)]
#[derive(Default, Debug, Deserialize, Clone)]
pub struct PidConfig {
    pub kp: [f32; 3],
    pub ki: [f32; 3],
    pub kd: [f32; 3],
    pub frequency: f32,
}

impl PidConfig {
    pub fn p_vec(&self) -> Vector3<f32> {
        vector![self.kp[0], self.kp[1], self.kp[2]]
    }
    pub fn i_vec(&self) -> Vector3<f32> {
        vector![self.ki[0], self.ki[1], self.ki[2]]
    }
    pub fn d_vec(&self) -> Vector3<f32> {
        vector![self.kd[0], self.kd[1], self.kd[2]]
    }
}
