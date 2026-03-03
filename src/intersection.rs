use crate::vehicle::{Vehicle, VehicleState};
use std::collections::HashSet;

#[derive(Clone, Copy, Debug)]
pub struct AABB {
    pub left: i32,
    pub top: i32,
    pub right: i32,
    pub bottom: i32,
}

impl AABB {
    pub fn overlaps(&self, other: &AABB) -> bool {
        self.left < other.right
            && self.right > other.left
            && self.top < other.bottom
            && self.bottom > other.top
    }

    pub fn separation(&self, other: &AABB) -> i32 {
        let dx = if self.right <= other.left {
            other.left - self.right
        } else if other.right <= self.left {
            self.left - other.right
        } else {
            0
        };
        let dy = if self.bottom <= other.top {
            other.top - self.bottom
        } else if other.bottom <= self.top {
            self.top - other.bottom
        } else {
            0
        };
        if dx == 0 && dy == 0 { return 0; }
        dx.max(dy)
    }
    
    pub fn overlap_percentage(&self, other: &AABB) -> f32 {
        if !self.overlaps(other) {
            return 0.0;
        }

        // Calculate intersection rectangle
        let overlap_left = self.left.max(other.left);
        let overlap_right = self.right.min(other.right);
        let overlap_top = self.top.max(other.top);
        let overlap_bottom = self.bottom.min(other.bottom);

        let overlap_width = (overlap_right - overlap_left).max(0);
        let overlap_height = (overlap_bottom - overlap_top).max(0);
        let overlap_area = (overlap_width * overlap_height) as f32;

        // Calculate areas of both boxes
        let self_width = (self.right - self.left) as f32;
        let self_height = (self.bottom - self.top) as f32;
        let self_area = self_width * self_height;

        let other_width = (other.right - other.left) as f32;
        let other_height = (other.bottom - other.top) as f32;
        let other_area = other_width * other_height;

        // Return percentage of smaller box that overlaps
        let smaller_area = self_area.min(other_area);
        if smaller_area == 0.0 {
            return 0.0;
        }
        (overlap_area / smaller_area) * 100.0
    }
}

pub fn get_vehicle_bbox(vehicle: &Vehicle) -> AABB {
    let half_size = 22; 
    AABB {
        left: vehicle.x - half_size,
        top: vehicle.y - half_size,
        right: vehicle.x + half_size,
        bottom: vehicle.y + half_size,
    }
}

pub const INTERSECTION_LEFT: i32 = 325;
pub const INTERSECTION_RIGHT: i32 = 475;
pub const INTERSECTION_TOP: i32 = 225;
pub const INTERSECTION_BOTTOM: i32 = 375;

pub fn is_in_intersection(vehicle: &Vehicle) -> bool {
    vehicle.x >= INTERSECTION_LEFT
        && vehicle.x <= INTERSECTION_RIGHT
        && vehicle.y >= INTERSECTION_TOP
        && vehicle.y <= INTERSECTION_BOTTOM
}

fn paths_conflict(dir1: char, route1: char, dir2: char, route2: char) -> bool {
    if dir1 == dir2 { return false; }
    
    if route1 == 'r' || route2 == 'r' { return false; }
    
    let opposite = matches!(
        (dir1, dir2),
        ('n', 's') | ('s', 'n') | ('e', 'w') | ('w', 'e')
    );
    
    if opposite {
        if route1 == 's' && route2 == 's' { return false; }
        return true;
    }
    
    true
}

const APPROACH_WINDOW: i32 = 50;

fn near_stop_line(v: &Vehicle) -> bool {
    if v.state != VehicleState::Approaching { return false; }
    match v.direction {
        'n' => v.y >= (INTERSECTION_TOP - APPROACH_WINDOW) && v.y < INTERSECTION_TOP,
        's' => v.y <= (INTERSECTION_BOTTOM + APPROACH_WINDOW) && v.y > INTERSECTION_BOTTOM,
        'e' => v.x <= (INTERSECTION_RIGHT + APPROACH_WINDOW) && v.x > INTERSECTION_RIGHT,
        'w' => v.x >= (INTERSECTION_LEFT - APPROACH_WINDOW) && v.x < INTERSECTION_LEFT,
        _ => false,
    }
}

fn can_enter_intersection(requesting: &Vehicle, vehicles: &[Vehicle]) -> bool {
    for other in vehicles {
        if std::ptr::eq(requesting, other) { continue; }
        if other.state == VehicleState::Exited { continue; }
        
        if !paths_conflict(requesting.direction, requesting.route, other.direction, other.route) {
            continue;
        }
        
        if (other.state == VehicleState::InIntersection || other.state == VehicleState::Exiting)
            && is_in_intersection(other) {
            return false;
        }
    }
    true
}

fn is_same_lane_ahead(vehicle: &Vehicle, other: &Vehicle) -> bool {
    if vehicle.state != VehicleState::Approaching { return false; }
    if vehicle.direction != other.direction || vehicle.route != other.route { return false; }
    if other.state == VehicleState::Exited { return false; }
    match vehicle.direction {
        'n' => other.y > vehicle.y,
        's' => other.y < vehicle.y,
        'e' => other.x < vehicle.x,
        'w' => other.x > vehicle.x,
        _ => false,
    }
}

fn intersection_progress(v: &Vehicle) -> i32 {
    match v.direction {
        'n' => v.y,
        's' => 600 - v.y,
        'e' => 800 - v.x,
        'w' => v.x,
        _ => 0,
    }
}

pub fn auto_adjust_velocity(
    vehicle: &mut Vehicle,
    vehicles: &[Vehicle],
    min_speed: i32,
    max_speed: i32,
    _safety_distance: i32,
) {
    if vehicle.state == VehicleState::Exited {
        return;
    }

    let multiplier = unsafe { crate::SPEED_MULTIPLIER };
    let min_speed = (min_speed as f32 * multiplier) as i32;
    let max_speed = (max_speed as f32 * multiplier) as i32;

    if vehicle.state == VehicleState::InIntersection 
        || vehicle.state == VehicleState::Exiting 
    {
        if vehicle.velocity <= 0 {
            vehicle.velocity = min_speed.max(1);
        }
        return;
    }

    if near_stop_line(vehicle) && !can_enter_intersection(vehicle, vehicles) {
        vehicle.velocity = 0;
        return;
    }

    let my_bbox = get_vehicle_bbox(vehicle);
    let mut closest_ahead: Option<(i32, i32)> = None;

    for other in vehicles {
        if std::ptr::eq(vehicle, other) { continue; }
        if other.state == VehicleState::Exited { continue; }
        if !is_same_lane_ahead(vehicle, other) { continue; }

        let gap = my_bbox.separation(&get_vehicle_bbox(other));
        
        if closest_ahead.is_none() || gap < closest_ahead.unwrap().0 {
            closest_ahead = Some((gap, other.velocity));
        }
    }

    if let Some((gap, ahead_velocity)) = closest_ahead {
        let max_allowed = ahead_velocity;
        
        let target = if gap < 6 {
            ahead_velocity.min(min_speed)
        } else if gap < 20 {
            ahead_velocity
        } else if gap < 45 {
            (ahead_velocity + max_speed) / 2
        } else {
            ahead_velocity.max(max_speed - 1).min(max_speed)
        };
        
        vehicle.velocity = target.max(0);
    } else {
        vehicle.velocity = max_speed;
    }
}

pub fn bbox_overlaps_intersection(bbox: &AABB) -> bool {
    bbox.right > INTERSECTION_LEFT
        && bbox.left < INTERSECTION_RIGHT
        && bbox.bottom > INTERSECTION_TOP
        && bbox.top < INTERSECTION_BOTTOM
}

pub fn update_all_vehicles(vehicles: &mut [Vehicle], safety_distance: i32) {
    let snapshot = vehicles.to_vec();
    
    for i in 0..vehicles.len() {
        if vehicles[i].state != VehicleState::Exited {
            auto_adjust_velocity(&mut vehicles[i], &snapshot, 2, 4, safety_distance);
        }
    }

    let mut order: Vec<usize> = (0..vehicles.len()).collect();
    order.sort_by(|&a, &b| {
        intersection_progress(&vehicles[b]).cmp(&intersection_progress(&vehicles[a]))
    });

    let mut _moved_this_frame: HashSet<usize> = HashSet::new();

    for &i in &order {
        if vehicles[i].state == VehicleState::Exited { 
            continue; 
        }
        
        if vehicles[i].state == VehicleState::InIntersection 
            || vehicles[i].state == VehicleState::Exiting 
        {
            if vehicles[i].velocity > 0 {
                vehicles[i].move_vehicle();
                _moved_this_frame.insert(i);
            }
            continue;
        }

        if vehicles[i].velocity == 0 {
            continue;
        }

        if near_stop_line(&vehicles[i]) && !can_enter_intersection(&vehicles[i], vehicles) {
            vehicles[i].velocity = 0;
            continue;
        }

        let saved = vehicles[i].clone();
        let mut temp_vehicle = saved.clone();
        temp_vehicle.move_vehicle();
        
        let temp_bbox = get_vehicle_bbox(&temp_vehicle);
        let creates_overlap = (0..vehicles.len()).any(|j| {
            if j == i || vehicles[j].state == VehicleState::Exited {
                return false;
            }
            
            let other = &vehicles[j];
            let other_bbox = get_vehicle_bbox(other);
            
            let same_lane = is_same_lane_ahead(&temp_vehicle, other) || 
                           is_same_lane_ahead(other, &temp_vehicle);
            let conflicting_paths = paths_conflict(
                temp_vehicle.direction, 
                temp_vehicle.route, 
                other.direction, 
                other.route
            );
            
            if same_lane || conflicting_paths {
                return temp_bbox.overlaps(&other_bbox);
            }
            
            false
        });

        if !creates_overlap {
            vehicles[i] = temp_vehicle;
            _moved_this_frame.insert(i);
        } else {
            vehicles[i].velocity = 0;
        }
    }

    for i in 0..vehicles.len() {
        if vehicles[i].state != VehicleState::Exited {
            vehicles[i].velocity_history.push(vehicles[i].velocity);
        }
    }

    crate::stats::detect_close_calls(vehicles, safety_distance);
}