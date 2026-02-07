use crate::DEBUG_MODE;
use crate::Vehicle;
use crate::intersection::is_in_intersection;

pub fn log_close_call(vehicle1: &Vehicle, vehicle2: &Vehicle, distance: f32) {
    if unsafe { DEBUG_MODE } {

        if is_in_intersection(vehicle1) || is_in_intersection(vehicle2) {
            println!(
                "Close call between vehicles at positions ({}, {}) and ({}, {}) with distance {:.2}",
                vehicle1.x, vehicle1.y, vehicle2.x, vehicle2.y, distance
            );
        }
    }
}
