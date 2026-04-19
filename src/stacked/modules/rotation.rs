use nalgebra::UnitQuaternion;

use crate::stacked::modules::*;

pub struct RotationController {
    pub pid: PidProcessor,
}
impl RotationController {
    pub fn new(pid: PidProcessor) -> Self {
        Self { pid }
    }
}

impl ControllerModule for RotationController {
    type Input = Rotation;
    type Output = AngularRate;

    fn process(&mut self, input: Rotation, state: &DroneState, dt: f32) -> AngularRate {
        let target_rot = UnitQuaternion::from_scaled_axis(input.0);

        let error_quat = state.rotation.rotation_to(&target_rot);

        let error_vector = error_quat.scaled_axis();

        let output = self.pid.update(error_vector, na::Vector3::zeros(), dt);

        AngularRate(state.rotation.inverse_transform_vector(&output))
    }
}
