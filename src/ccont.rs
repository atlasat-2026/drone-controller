use crate::*;
use nalgebra as na;

#[unsafe(no_mangle)]
pub extern "C" fn create(c: config::ControllerConfig) -> *mut StackedController {
    return Box::into_raw(Box::new(StackedController::new(c)));
}


#[unsafe(no_mangle)]
pub unsafe extern "C" fn destroy(ptr: *mut StackedController) {
    assert!(!ptr.is_null());
    let _x = unsafe { Box::from_raw(ptr) };
}

#[repr(C)]
pub struct MotorThrottles {
    pub values: [f32; 4],
}




#[unsafe(no_mangle)]
pub extern "C" fn get_throttles(ptr: *mut StackedController) -> MotorThrottles {
    let controller = unsafe {
        assert!(!ptr.is_null());
        &mut *ptr
    };

    return MotorThrottles {
        values: controller.get_motor_throttles(),
    };
}

#[unsafe(no_mangle)]
pub extern "C" fn set_cur_time(ptr: *mut StackedController, time: f32) {
    let controller = unsafe {
        assert!(!ptr.is_null());
        &mut *ptr
    };

    controller.set_time(time);
}

#[unsafe(no_mangle)]
pub extern "C" fn set_input(ptr: *mut StackedController, inp: Input) {
    let controller = unsafe {
        assert!(!ptr.is_null());
        &mut *ptr
    };

    controller.set_input(inp);
}


#[unsafe(no_mangle)]
pub extern "C" fn set_max_linvel(ptr: *mut StackedController, max_linvel: f32) {
    let controller = unsafe {
        assert!(!ptr.is_null());
        &mut *ptr
    };

    controller.set_max_linvel(max_linvel);
}

#[unsafe(no_mangle)]
pub extern "C" fn set_cur_rot(ptr: *mut StackedController, rot: QuatC) {
    let controller = unsafe {
        assert!(!ptr.is_null());
        &mut *ptr
    };

    controller.set_rotation(rot.into());
}

#[unsafe(no_mangle)]
pub extern "C" fn set_cur_angvel(ptr: *mut StackedController, angvel: Vec3C) {
    let controller = unsafe {
        assert!(!ptr.is_null());
        &mut *ptr
    };

    controller.set_angular_velocity(angvel.into());
}

#[unsafe(no_mangle)]
pub extern "C" fn set_cur_linvel(ptr: *mut StackedController, vel: Vec3C) {
    let controller = unsafe {
        assert!(!ptr.is_null());
        &mut *ptr
    };

    controller.set_linvel(vel.into());
}

#[unsafe(no_mangle)]
pub extern "C" fn set_cur_pos(ptr: *mut StackedController, pos: Vec3C) {
    let controller = unsafe {
        assert!(!ptr.is_null());
        &mut *ptr
    };

    controller.set_pos(pos.into());
}

#[unsafe(no_mangle)]
pub extern "C" fn reset_pid_states(ptr: *mut StackedController){
    let controller = unsafe {
        assert!(!ptr.is_null());
        &mut *ptr
    };
    controller.angvel_rt.module.pid.reset_state();
    controller.rotation_rt.module.pid.reset_state();
    // controller.linaccel_rt.module.pid.reset_state();
    controller.linvel_rt.module.pid.reset_state();
    controller.position_rt.module.pid.reset_state();

}
