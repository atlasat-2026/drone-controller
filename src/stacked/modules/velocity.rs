use crate::stacked::modules::*;

pub struct VelocityController {
    pub pid: PidProcessor,
}

impl VelocityController {
    pub fn new(pid: PidProcessor) -> Self {
        Self { pid }
    }
}

impl ControllerModule for VelocityController {
    type Input = Velocity;
    type Output = Acceleration;

    fn process(&mut self, input: Velocity, state: &DroneState, dt: f32) -> Acceleration {
        let target_rate = input.0;

        let output = self.pid.update(target_rate, state.linvel, dt);
        Acceleration(output)
    }
}
