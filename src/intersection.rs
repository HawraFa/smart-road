use crate::stats::log_close_call;
use crate::vehicle::{Vehicle, VehicleState};
pub fn violates_safety_distance(
vehicle1: &Vehicle,
vehicle2: &Vehicle,
safety_distance: i32,
) -> bool {
if vehicle1.direction != vehicle2.direction || vehicle1.route != vehicle2.route {
    return false;
}
let dx = vehicle1.x - vehicle2.x;
let dy = vehicle1.y - vehicle2.y;
let distance_sq = dx * dx + dy * dy;
let safety_distance_sq = safety_distance * safety_distance;
let tol = 12;

let is_ahead = match vehicle1.direction {
    'n' => vehicle2.y  > vehicle1.y  && (vehicle2.x - vehicle1.x).abs()  < tol,
    's' => vehicle2.y  < vehicle1.y  && (vehicle2.x - vehicle1.x).abs()  < tol,
    'e' => vehicle2.x  < vehicle1.x  && (vehicle2.y - vehicle1.y).abs()  < tol,
    'w' => vehicle2.x  > vehicle1.x  && (vehicle2.y - vehicle1.y).abs()  < tol,
    _ => false,
};


is_ahead  && distance_sq  < safety_distance_sq
}
pub fn can_move(vehicle: &Vehicle, vehicles: &[Vehicle], safety_distance: i32) -> bool {
if vehicle.state == VehicleState::WaitingAtIntersection {
    return false;
}


!vehicles.iter().any(|other| {
    other as *const _ != vehicle as *const _ && blocks_movement(vehicle, other, safety_distance)
})
}
fn blocks_movement(vehicle: &Vehicle, other: &Vehicle, safety_distance: i32) -> bool {
if std::ptr::eq(vehicle, other) {
return false;
}
let tol = 12;
let dx = vehicle.x - other.x;
let dy = vehicle.y - other.y;
let distance_sq = dx * dx + dy * dy;
let safety_distance_sq = safety_distance * safety_distance;
if vehicle.direction == other.direction  && vehicle.route == other.route {
    let is_ahead = match vehicle.direction {
        'n' => other.y  > vehicle.y  && (other.x - vehicle.x).abs()  < tol,
        's' => other.y  < vehicle.y  && (other.x - vehicle.x).abs()  < tol,
        'e' => other.x  < vehicle.x  && (other.y - vehicle.y).abs()  < tol,
        'w' => other.x  > vehicle.x  && (other.y - vehicle.y).abs()  < tol,
        _ => false,
    };
    return is_ahead  && distance_sq  < safety_distance_sq;
}
false
}
pub fn vehicle_distance(v1: &Vehicle, v2: &Vehicle) -> f32 {
let dx = (v1.x - v2.x) as f32;
let dy = (v1.y - v2.y) as f32;
(dx * dx + dy * dy).sqrt()
}
pub fn average_velocity(vehicle: &Vehicle) -> f32 {
if vehicle.time > 0 {
vehicle.distance / (vehicle.time as f32)
} else {
0.0
}
}
fn is_perpendicular(dir1: char, dir2: char) -> bool {
match (dir1, dir2) {
('n', 'e')
| ('n', 'w')
| ('s', 'e')
| ('s', 'w')
| ('e', 'n')
| ('e', 's')
| ('w', 'n')
| ('w', 's') => true,
_ => false,
}
}
pub fn is_in_intersection(vehicle: &Vehicle) -> bool {
vehicle.x >= 350 && vehicle.x <= 450 && vehicle.y >= 350 && vehicle.y <= 450
}
fn is_intersection_entry_blocked(vehicle: &Vehicle, vehicles: &[Vehicle]) -> bool {
    let entry_safety_zone = 40;
    vehicles.iter().any(|other| {
        if std::ptr::eq(vehicle, other) {
            return false;
        }

        match other.state {
            VehicleState::InIntersection => {
                let dx = (vehicle.x - other.x).abs();
                let dy = (vehicle.y - other.y).abs();

                let potentially_conflicting =
                    match (vehicle.direction, other.current_movement_direction) {
                        ('n', 'e')
                        | ('n', 'w')
                        | ('s', 'e')
                        | ('s', 'w')
                        | ('e', 'n')
                        | ('e', 's')
                        | ('w', 'n')
                        | ('w', 's') => true,

                        ('n', 's') | ('s', 'n') | ('e', 'w') | ('w', 'e') => true,

                        (a, b) if a == b && vehicle.route != other.route => true,
                        _ => false,
                    };

                potentially_conflicting && dx < entry_safety_zone && dy < entry_safety_zone
            }
            VehicleState::WaitingAtIntersection => {
                let dx = (vehicle.x - other.x).abs();
                let dy = (vehicle.y - other.y).abs();
                dx < entry_safety_zone && dy < entry_safety_zone
            }
            VehicleState::Approaching => {
                // Check if another vehicle is approaching from a perpendicular direction
                // and is close to the intersection entry point
                let dominated = is_perpendicular(vehicle.direction, other.direction);
                if !dominated {
                    return false;
                }

                // Check if the other vehicle is close to entering the intersection
                let other_near_intersection = match other.direction {
                    'n' => other.y >= 220 && other.y <= 280,
                    's' => other.y >= 320 && other.y <= 380,
                    'e' => other.x >= 420 && other.x <= 480,
                    'w' => other.x >= 320 && other.x <= 380,
                    _ => false,
                };

                // Priority: give priority to vehicles that are closer to their entry point
                let my_distance_to_entry = match vehicle.direction {
                    'n' => (250 - vehicle.y).abs(),
                    's' => (350 - vehicle.y).abs(),
                    'e' => (450 - vehicle.x).abs(),
                    'w' => (350 - vehicle.x).abs(),
                    _ => 1000,
                };

                let other_distance_to_entry = match other.direction {
                    'n' => (250 - other.y).abs(),
                    's' => (350 - other.y).abs(),
                    'e' => (450 - other.x).abs(),
                    'w' => (350 - other.x).abs(),
                    _ => 1000,
                };

                // Block if other is approaching from perpendicular direction,
                // is near the intersection, and is closer or has priority
                other_near_intersection && other_distance_to_entry <= my_distance_to_entry
            }
            _ => false,
        }
    })
}
pub fn auto_adjust_velocity(
vehicle: &mut Vehicle,
vehicles: &[Vehicle],
min_speed: i32,
max_speed: i32,
safety_distance: i32,
) {
if vehicle.state == VehicleState::WaitingAtIntersection {
    vehicle.velocity = 0;
    return;
}

let mut closest_dist = None;
let tol = 12;
for other in vehicles {
    if std::ptr::eq(vehicle, other) {
        continue;
    }
    if vehicle.direction != other.direction || vehicle.route != other.route {
        continue;
    }
    
    let dist = match vehicle.direction {
        'n' if other.y  > vehicle.y  && (other.x - vehicle.x).abs()  < tol => other.y - vehicle.y,
        's' if other.y  < vehicle.y  && (other.x - vehicle.x).abs()  < tol => vehicle.y - other.y,
        'e' if other.x  < vehicle.x  && (other.y - vehicle.y).abs()  < tol => vehicle.x - other.x,
        'w' if other.x  > vehicle.x  && (other.y - vehicle.y).abs()  < tol => other.x - vehicle.x,
        _ => continue,
    };
    if closest_dist.map_or(true, |d| dist  < d) {
        closest_dist = Some(dist);
    }
}


let approach_buffer = 60;
let is_approaching_intersection = match vehicle.direction {
    'n' => vehicle.y  <= 250 + approach_buffer  && vehicle.y  > 250,
    's' => vehicle.y  >= 350 - approach_buffer  && vehicle.y  < 350,
    'e' => vehicle.x  >= 450 - approach_buffer  && vehicle.x  < 450,
    'w' => vehicle.x  <= 350 + approach_buffer  && vehicle.x  > 350,
    _ => false,
};


let intersection_blocked =
    is_approaching_intersection  && is_intersection_entry_blocked(vehicle, vehicles);


if let Some(dist) = closest_dist {

    if dist  < safety_distance {
        vehicle.velocity = 0;
    } else if dist  < safety_distance * 2 {
        vehicle.velocity = min_speed;
    } else if dist  < safety_distance * 4 {
        vehicle.velocity = (min_speed + max_speed) / 2;
    } else {
        vehicle.velocity = if intersection_blocked {
            max_speed / 2
         } else {
            max_speed
        }
    }
} else {

    vehicle.velocity = if intersection_blocked {
        max_speed / 2
    } else {
        max_speed
    }
}
vehicle.velocity_history.push(vehicle.velocity);
}
/// Determines which vehicle has priority in a collision situation.
/// Returns true if vehicle1 has priority over vehicle2.
fn has_priority(v1: &Vehicle, v2: &Vehicle) -> bool {
    // Priority rules:
    // 1. Vehicle further along in the intersection has priority (closer to exit)
    // 2. North/South traffic has priority over East/West (like a main road)
    // 3. If same priority, the one that entered earlier (lower y for 'n', higher y for 's', etc.)

    let v1_progress = get_intersection_progress(v1);
    let v2_progress = get_intersection_progress(v2);

    // If one vehicle is significantly further along, it has priority
    if v1_progress > v2_progress + 20 {
        return true;
    }
    if v2_progress > v1_progress + 20 {
        return false;
    }

    // North/South has priority over East/West
    let v1_is_ns = v1.direction == 'n' || v1.direction == 's';
    let v2_is_ns = v2.direction == 'n' || v2.direction == 's';

    if v1_is_ns && !v2_is_ns {
        return true;
    }
    if v2_is_ns && !v1_is_ns {
        return false;
    }

    // Same axis - whoever is further along has priority
    v1_progress >= v2_progress
}

/// Calculate how far along a vehicle is in its journey through the intersection.
/// Higher value = further along = closer to exiting.
fn get_intersection_progress(v: &Vehicle) -> i32 {
    match v.direction {
        'n' => v.y,           // Going south, higher y = further along
        's' => 600 - v.y,     // Going north, lower y = further along
        'e' => 800 - v.x,     // Going west, lower x = further along
        'w' => v.x,           // Going east, higher x = further along
        _ => 0,
    }
}

pub fn detect_close_calls(vehicles: &mut [Vehicle], safety_distance: i32) {
    let len = vehicles.len();

    // Reset collision flags
    for i in 0..len {
        vehicles[i].is_in_collision = false;
    }

    // Early warning distance - detect potential collisions before they happen
    let warning_distance = (safety_distance as f32) * 1.5;

    for i in 0..len {
        for j in i + 1..len {
            let distance = vehicle_distance(&vehicles[i], &vehicles[j]);
            let was_in_collision1 = vehicles[i].is_in_collision;
            let was_in_collision2 = vehicles[j].is_in_collision;

            if distance <= safety_distance as f32 {
                // Actual close call - determine who yields
                let v1_has_priority = has_priority(&vehicles[i], &vehicles[j]);

                if v1_has_priority {
                    // Vehicle j yields (stops), vehicle i continues
                    vehicles[j].is_in_collision = true;
                    // Don't set vehicles[i].is_in_collision - let it continue
                } else {
                    // Vehicle i yields (stops), vehicle j continues
                    vehicles[i].is_in_collision = true;
                    // Don't set vehicles[j].is_in_collision - let it continue
                }

                if !was_in_collision1 && !was_in_collision2 {
                    log_close_call(&vehicles[i], &vehicles[j], distance);
                    vehicles[i].close_call_count += 1;
                    vehicles[j].close_call_count += 1;
                }
            } else if distance <= warning_distance {
                // Early warning - slow down the lower priority vehicle
                let v1_has_priority = has_priority(&vehicles[i], &vehicles[j]);

                if v1_has_priority {
                    vehicles[j].is_in_collision = true;  // j slows/stops
                } else {
                    vehicles[i].is_in_collision = true;  // i slows/stops
                }
            } else if distance >= warning_distance + 10.0 {
                // Clear - reset flags
                vehicles[i].is_in_collision = false;
                vehicles[j].is_in_collision = false;
            }
        }
    }
}
pub fn update_all_vehicles(vehicles: &mut [Vehicle], safety_distance: i32) {
let mut indices: Vec<usize> = (0..vehicles.len()).collect();
indices.sort_by_key(|&i| {
    let v = &vehicles[i];
    match v.direction {
        'n' => -v.y,
        's' => v.y,
        'e' => v.x,
        'w' => -v.x,
        _ => 0,
    }
});

let snapshot = vehicles.to_vec();


for &i in &indices {
    let v = &mut vehicles[i];
    if can_move(v, &snapshot, safety_distance) {
        auto_adjust_velocity(v, &snapshot, 2, 4, safety_distance);
    } else {
        v.velocity = 0;
    }
}


for v in vehicles.iter_mut() {
    if v.velocity  > 0 || v.state == VehicleState::WaitingAtIntersection {
        v.move_vehicle();
    }
}


detect_close_calls(vehicles, safety_distance);
}