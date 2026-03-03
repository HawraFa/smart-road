use crate::intersection::{INTERSECTION_BOTTOM, INTERSECTION_LEFT, INTERSECTION_RIGHT, INTERSECTION_TOP};
use crate::vehicle::{Vehicle, VehicleState};

fn gradual_move(current: i32, target: i32, velocity: i32) -> i32 {
    let diff = target - current;
    if diff.abs() <= velocity {
        target
    } else {
        current + diff.signum() * velocity
    }
}

pub fn approach_intersection(vehicle: &mut Vehicle) {
    if vehicle.velocity == 0 {
        return;
    }

    match vehicle.direction {
        'n' => {
            let next_y = vehicle.y + vehicle.velocity;
            if next_y >= INTERSECTION_TOP {
                vehicle.y = INTERSECTION_TOP;
                vehicle.state = VehicleState::InIntersection;
                vehicle.sync_movement_direction_for_state();
            } else {
                vehicle.y = next_y;
            }
        }
        's' => {
            let next_y = vehicle.y - vehicle.velocity;
            if next_y <= INTERSECTION_BOTTOM {
                vehicle.y = INTERSECTION_BOTTOM;
                vehicle.state = VehicleState::InIntersection;
                vehicle.sync_movement_direction_for_state();
            } else {
                vehicle.y = next_y;
            }
        }
        'e' => {
            let next_x = vehicle.x - vehicle.velocity;
            if next_x <= INTERSECTION_RIGHT {
                vehicle.x = INTERSECTION_RIGHT;
                vehicle.state = VehicleState::InIntersection;
                vehicle.sync_movement_direction_for_state();
            } else {
                vehicle.x = next_x;
            }
        }
        'w' => {
            let next_x = vehicle.x + vehicle.velocity;
            if next_x >= INTERSECTION_LEFT {
                vehicle.x = INTERSECTION_LEFT;
                vehicle.state = VehicleState::InIntersection;
                vehicle.sync_movement_direction_for_state();
            } else {
                vehicle.x = next_x;
            }
        }
        _ => {}
    }
}

pub fn navigate_intersection(vehicle: &mut Vehicle) {
    match (vehicle.direction, vehicle.route, vehicle.x, vehicle.y) {
        // North approach, right turn
        ('n', 'r', _x, y) if y >= 225 && _x > 50 => {
            vehicle.current_movement_direction = 'w';
            vehicle.y = gradual_move(vehicle.y, 225, vehicle.velocity);
            if vehicle.y == 225 {
                vehicle.x -= vehicle.velocity;
            }
        }
        ('n', 'r', _x, y) if _x <= 50 && y >= 225 => {
            record_crossing_duration(vehicle);
            vehicle.direction = 'w';
            vehicle.current_movement_direction = 'w';
            vehicle.x = 50.max(vehicle.x - vehicle.velocity);
            vehicle.y = 225;
            vehicle.state = VehicleState::Exiting;
        }
        // North, straight
        ('n', 's', _x, y) if y < 550 => {
            vehicle.y = (550).min(vehicle.y + vehicle.velocity);
            vehicle.x = 355;
        }
        ('n', 's', _x, y) if y >= 550 => {
            record_crossing_duration(vehicle);
            vehicle.direction = 's';
            vehicle.x = 355;
            vehicle.y = 550;
            vehicle.state = VehicleState::Exiting;
        }
        // North, left turn
        ('n', 'l', _x, y) if y < 315 => {
            vehicle.y = (315).min(vehicle.y + vehicle.velocity);
            if vehicle.y == 315 {
                vehicle.current_movement_direction = 'e';
            }
        }
        ('n', 'l', _x, y) if y >= 315 && _x < 750 => {
            vehicle.current_movement_direction = 'e';
            vehicle.y = 315;
            vehicle.x += vehicle.velocity;
        }
        ('n', 'l', _x, y) if _x >= 750 && y >= 315 => {
            record_crossing_duration(vehicle);
            vehicle.direction = 'e';
            vehicle.current_movement_direction = 'e';
            vehicle.x = 750;
            vehicle.y = 315;
            vehicle.state = VehicleState::Exiting;
        }
        // South, right turn
        ('s', 'r', _x, y) if y > 375 => {
            vehicle.y = (375).max(vehicle.y - vehicle.velocity);
            if vehicle.y == 375 {
                vehicle.current_movement_direction = 'e';
                vehicle.x = 478;
            }
        }
        ('s', 'r', _x, y) if y <= 375 && _x < 750 => {
            vehicle.current_movement_direction = 'e';
            vehicle.y = 375;
            vehicle.x += vehicle.velocity;
        }
        ('s', 'r', _x, y) if _x >= 750 && y <= 375 => {
            record_crossing_duration(vehicle);
            vehicle.direction = 'e';
            vehicle.current_movement_direction = 'e';
            vehicle.x = 750;
            vehicle.y = 375;
            vehicle.state = VehicleState::Exiting;
        }
        // South, straight
        ('s', 's', _x, y) if y > 50 => {
            vehicle.y = (50).max(vehicle.y - vehicle.velocity);
            vehicle.x = 445;
        }
        ('s', 's', _x, y) if y <= 50 => {
            record_crossing_duration(vehicle);
            vehicle.direction = 'n';
            vehicle.x = 445;
            vehicle.y = 50;
            vehicle.state = VehicleState::Exiting;
        }
        // South, left turn
        ('s', 'l', _x, y) if y > 285 => {
            vehicle.y = (285).max(vehicle.y - vehicle.velocity);
            if vehicle.y == 285 {
                vehicle.current_movement_direction = 'w';
            }
        }
        ('s', 'l', _x, y) if y <= 285 && _x > 50 => {
            vehicle.current_movement_direction = 'w';
            vehicle.y = 285;
            vehicle.x -= vehicle.velocity;
        }
        ('s', 'l', _x, y) if _x <= 50 && y <= 285 => {
            record_crossing_duration(vehicle);
            vehicle.direction = 'w';
            vehicle.current_movement_direction = 'w';
            vehicle.x = 50;
            vehicle.y = 285;
            vehicle.state = VehicleState::Exiting;
        }
        // West, left turn
        ('w', 'l', x, _y) if x < 415 => {
            vehicle.x = (415).min(vehicle.x + vehicle.velocity);
            if vehicle.x == 415 {
                vehicle.current_movement_direction = 'n';
            }
        }
        ('w', 'l', x, _y) if x >= 415 && _y > 50 => {
            vehicle.current_movement_direction = 'n';
            vehicle.x = 415;
            vehicle.y = (50).max(vehicle.y - vehicle.velocity);
        }
        ('w', 'l', x, _y) if x >= 415 && _y <= 50 => {
            record_crossing_duration(vehicle);
            vehicle.direction = 'n';
            vehicle.current_movement_direction = 'n';
            vehicle.x = 415;
            vehicle.y = 50;
            vehicle.state = VehicleState::Exiting;
        }
        // West, straight
        ('w', 's', x, _y) if x < 750 => {
            vehicle.x = (750).min(vehicle.x + vehicle.velocity);
            vehicle.y = 345;
        }
        ('w', 's', x, _y) if x >= 750 => {
            record_crossing_duration(vehicle);
            vehicle.direction = 'e';
            vehicle.x = 750;
            vehicle.y = 345;
            vehicle.state = VehicleState::Exiting;
        }
        // West, right turn
        ('w', 'r', x, _y) if x < 325 => {
            vehicle.x = (325).min(vehicle.x + vehicle.velocity);
            if vehicle.x == 325 {
                vehicle.current_movement_direction = 's';
            }
        }
        ('w', 'r', x, _y) if x >= 325 && _y < 550 => {
            vehicle.current_movement_direction = 's';
            vehicle.x = 325;
            vehicle.y = (550).min(vehicle.y + vehicle.velocity);
        }
        ('w', 'r', x, _y) if x >= 325 && _y >= 550 => {
            record_crossing_duration(vehicle);
            vehicle.direction = 's';
            vehicle.current_movement_direction = 's';
            vehicle.x = 325;
            vehicle.y = 550;
            vehicle.state = VehicleState::Exiting;
        }
        // East, left turn
        ('e', 'l', x, _y) if x > 385 => {
            vehicle.x = (385).max(vehicle.x - vehicle.velocity);
            if vehicle.x == 385 {
                vehicle.current_movement_direction = 's';
            }
        }
        ('e', 'l', x, _y) if x <= 385 && _y < 550 => {
            vehicle.current_movement_direction = 's';
            vehicle.x = 385;
            vehicle.y = (550).min(vehicle.y + vehicle.velocity);
        }
        ('e', 'l', x, _y) if x <= 385 && _y >= 550 => {
            record_crossing_duration(vehicle);
            vehicle.direction = 's';
            vehicle.current_movement_direction = 's';
            vehicle.x = 385;
            vehicle.y = 550;
            vehicle.state = VehicleState::Exiting;
        }
        // East, straight
        ('e', 's', x, _y) if x > 50 => {
            vehicle.x = (50).max(vehicle.x - vehicle.velocity);
            vehicle.y = 255;
        }
        ('e', 's', x, _y) if x <= 50 => {
            record_crossing_duration(vehicle);
            vehicle.direction = 'w';
            vehicle.x = 50;
            vehicle.y = 255;
            vehicle.state = VehicleState::Exiting;
        }
        // East, right turn
        ('e', 'r', x, _y) if x > 475 => {
            vehicle.x = (475).max(vehicle.x - vehicle.velocity);
            if vehicle.x == 475 {
                vehicle.current_movement_direction = 'n';
            }
        }
        ('e', 'r', x, _y) if x <= 475 && _y > 50 => {
            vehicle.current_movement_direction = 'n';
            vehicle.x = 475;
            vehicle.y = (50).max(vehicle.y - vehicle.velocity);
        }
        ('e', 'r', x, _y) if x <= 475 && _y <= 50 => {
            record_crossing_duration(vehicle);
            vehicle.direction = 'n';
            vehicle.current_movement_direction = 'n';
            vehicle.x = 475;
            vehicle.y = 50;
            vehicle.state = VehicleState::Exiting;
        }
        _ => match vehicle.current_movement_direction {
            'n' => vehicle.y = vehicle.y.saturating_sub(vehicle.velocity),
            's' => vehicle.y = vehicle.y.saturating_add(vehicle.velocity),
            'e' => vehicle.x = vehicle.x.saturating_add(vehicle.velocity),
            'w' => vehicle.x = vehicle.x.saturating_sub(vehicle.velocity),
            _ => {}
        },
    }
}

pub fn exit_intersection(vehicle: &mut Vehicle) {
    match vehicle.direction {
        'n' => {
            vehicle.y -= vehicle.velocity;
            if vehicle.y < 0 {
                vehicle.state = VehicleState::Exited;
                vehicle.is_in_collision = false;
            }
        }
        's' => {
            vehicle.y += vehicle.velocity;
            if vehicle.y > 600 {
                vehicle.state = VehicleState::Exited;
                vehicle.is_in_collision = false;
            }
        }
        'e' => {
            vehicle.x += vehicle.velocity;
            if vehicle.x > 800 {
                vehicle.state = VehicleState::Exited;
                vehicle.is_in_collision = false;
            }
        }
        'w' => {
            vehicle.x -= vehicle.velocity;
            if vehicle.x < 0 {
                vehicle.state = VehicleState::Exited;
                vehicle.is_in_collision = false;
            }
        }
        _ => {}
    }
}

fn record_crossing_duration(vehicle: &mut Vehicle) {
    if let Some(start) = vehicle.intersection_entry_time {
        vehicle.crossing_duration = Some(start.elapsed());
    }
    vehicle.is_in_collision = false;
}
