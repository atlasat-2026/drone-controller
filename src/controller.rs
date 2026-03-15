use nalgebra as na;
use std::any::Any;

pub trait DroneController {
    // Allow downcast of trait -> class.
    //
    // This gives us the ability to have a Box<dyn DroneController>
    // And transform it into a pointer to its class.
    fn as_any(&self) -> &dyn Any;
    fn as_mut_any(&mut self) -> &mut dyn Any;

    /*
     * Methods called by Drone, to transmit information to the controller.
     */
    fn set_rotation(&mut self, _rotation: nalgebra::Unit<nalgebra::Quaternion<f32>>) {}
    fn set_angular_velocity(&mut self, _angvel: nalgebra::Vector3<f32>) {}

    fn set_linvel(&mut self, _vel: na::Vector3<f32>) {}
    fn set_pos(&mut self, _pos: na::Vector3<f32>) {}
    fn set_time(&mut self, _time: f32) {}
    fn set_motor_characteristics(&self, _motor_characteristics: &MotorCharacteristics) {}

    /*
     * Throttle should be between 0 and 1. Values will be by the Drone class.
     */
    fn get_motor_throttles(&mut self) -> [f32; 4];
}

/*
* DefaultController just sets throttle to motor_throttle, a parameter passed to it on its contructor
*/
pub struct DefaultController {
    motor_throttle: f32,
}

impl DefaultController {
    pub fn new(motor_speed: f32) -> DefaultController {
        return DefaultController {
            motor_throttle: motor_speed,
        };
    }
}

impl DroneController for DefaultController {
    fn set_time(&mut self, _time: f32) {}
    fn set_motor_characteristics(&self, _motor_characteristics: &MotorCharacteristics) {}
    fn get_motor_throttles(&mut self) -> [f32; 4] {
        return [self.motor_throttle; 4];
    }

    /*
     * These should be implemented like this for all the classes that implement DroneController
     * Works as an example implementation
     */
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn as_mut_any(&mut self) -> &mut dyn Any {
        self
    }
}

pub struct MotorCharacteristics {
    pub relative_motor_positions: [na::OPoint<f32, na::Const<3>>; 4],
    pub max_thrust: f32,
    pub max_torque: f32,
    pub time_constant: f32,
}

impl Default for MotorCharacteristics {
    fn default() -> Self {
        Self {
            /*
             * Motor position indices
             *    ^ - Front
             *    |
             *    |
             * 1 --- 0
             * |     |
             * |     |
             * 2 --- 3
             */
            relative_motor_positions: [
                na::point![5.0, 5.0, 0.0],
                na::point![5.0, -5.0, 0.0],
                na::point![-5.0, -5.0, 0.0],
                na::point![-5.0, 5.0, 0.0],
            ],
            max_thrust: 2.6,
            max_torque: 0.5,
            time_constant: 0.01,
        }
    }
}
