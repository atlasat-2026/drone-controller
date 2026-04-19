use crate::stacked::modules::*;

pub struct PositionController {
    pub pid: PidProcessor,
    pub max_linvel: f32,
}

impl PositionController {
    pub fn new(pid: PidProcessor, max_linvel: f32) -> Self {
        Self { pid, max_linvel }
    }
}

impl ControllerModule for PositionController {
    type Input = Position;
    type Output = Velocity;

    fn process(&mut self, input: Position, state: &DroneState, dt: f32) -> Velocity {
        let target_rate = input.0;

        let output: na::Vector3<f32> = self.pid.update(target_rate, state.position, dt);
        let norm = output.norm().clamp(0.0, self.max_linvel);

        Velocity(output.normalize() * norm)
    }
}
