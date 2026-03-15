use crate::stacked::modules::*;

pub struct AccelerationController {
    max_throttle: f32,
    min_throttle: f32,
    throttle_thrust_multiplier: f32,
}

impl AccelerationController {
    pub fn new(max_throttle: f32, min_throttle: f32, throttle_thrust_multiplier: f32) -> Self {
        Self {
            max_throttle,
            min_throttle,
            throttle_thrust_multiplier,
        }
    }
}

impl ControllerModule for AccelerationController {
    type Input = Acceleration;
    type Output = (Rotation, Throttle);

    fn process(
        &mut self,
        input: Acceleration,
        state: &DroneState,
        _dt: f32,
    ) -> (Rotation, Throttle) {
        // Thrust is on the Body Up direction
        let body_up = na::Vector3::z();

        let gravity_compensation = na::vector![0.0, 0.0, 9.8];
        // F=ma
        let desired_force_vec = (input.0 + gravity_compensation) * state.mass;

        // 3. Find rotation to align Body-Z with Desired-Thrust-Vector
        let rotation =
            na::UnitQuaternion::rotation_between(&body_up, &desired_force_vec.normalize())
                .unwrap_or(state.rotation);

        let total_max_thrust = self.throttle_thrust_multiplier * 4.0;
        let throttle = (desired_force_vec.norm() / total_max_thrust)
            .clamp(self.min_throttle, self.max_throttle);

        (Rotation(rotation.scaled_axis()), Throttle(throttle))
    }
}
