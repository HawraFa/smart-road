use crate::vehicle::{Vehicle, VehicleState};
use std::collections::HashSet; // FIX 1: Changed from HashMap to HashSet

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
    
    pub fn near(&self, other: &AABB, padding: i32) -> bool {
        let expanded = AABB {
            left: self.left - padding,
            top: self.top - padding,
            right: self.right + padding,
            bottom: self.bottom + padding,
        };
        expanded.overlaps(other)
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
    // Use conservative square bbox to avoid orientation mismatches during turns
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

// ✅ FIXED: Correct conflict matrix
fn paths_conflict(dir1: char, route1: char, dir2: char, route2: char) -> bool {
    if dir1 == dir2 { return false; }
    
    // Right turns never conflict - outer corner exit
    if route1 == 'r' || route2 == 'r' { return false; }
    
    let opposite = matches!(
        (dir1, dir2),
        ('n', 's') | ('s', 'n') | ('e', 'w') | ('w', 'e')
    );
    
    if opposite {
        // Opposite directions:
        // s vs s: parallel lanes = safe
        if route1 == 's' && route2 == 's' { return false; }
        // Any left turn vs anything = CONFLICT (they cross in center)
        return true;
    }
    
    // Perpendicular non-right turns always cross in center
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
        
        // Block if conflicting vehicle is inside conflict zone
        if (other.state == VehicleState::InIntersection || other.state == VehicleState::Exiting)
            && is_in_intersection(other) {
            return false;
        }
    }
    true
}

const CONFLICT_MARGIN: i32 = 20;

fn in_conflict_zone(v: &Vehicle) -> bool {
    v.x >= INTERSECTION_LEFT + CONFLICT_MARGIN
        && v.x <= INTERSECTION_RIGHT - CONFLICT_MARGIN
        && v.y >= INTERSECTION_TOP + CONFLICT_MARGIN
        && v.y <= INTERSECTION_BOTTOM - CONFLICT_MARGIN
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

// FIX 2: Added missing intersection_progress function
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

    // Apply speed multiplier to min/max speeds
    let multiplier = unsafe { crate::SPEED_MULTIPLIER };
    let min_speed = (min_speed as f32 * multiplier) as i32;
    let max_speed = (max_speed as f32 * multiplier) as i32;

    // CRITICAL: Vehicles inside intersection NEVER stop
    if vehicle.state == VehicleState::InIntersection 
        || vehicle.state == VehicleState::Exiting 
    {
        if vehicle.velocity <= 0 {
            vehicle.velocity = min_speed.max(1);
        }
        vehicle.velocity_history.push(vehicle.velocity);
        return;
    }

    // Approaching vehicles: check reservation gate
    if near_stop_line(vehicle) && !can_enter_intersection(vehicle, vehicles) {
        vehicle.velocity = 0;
        vehicle.velocity_history.push(0);
        return;
    }

    // Same-lane following: find closest car ahead
    let my_bbox = get_vehicle_bbox(vehicle);
    let mut closest_ahead: Option<(i32, i32)> = None; // (gap, their_velocity)

    for other in vehicles {
        if std::ptr::eq(vehicle, other) { continue; }
        if other.state == VehicleState::Exited { continue; }
        if !is_same_lane_ahead(vehicle, other) { continue; }

        let gap = my_bbox.separation(&get_vehicle_bbox(other));
        
        // Track the closest car ahead
        if closest_ahead.is_none() || gap < closest_ahead.unwrap().0 {
            closest_ahead = Some((gap, other.velocity));
        }
    }

    // If there's a car ahead in the same lane, we cannot go faster than them
    if let Some((gap, ahead_velocity)) = closest_ahead {
        // CONSTRAINT: Cannot exceed the car in front
        let max_allowed = ahead_velocity;
        
        let target = if gap < 6 {
            // Too close: must match their speed or go slower
            ahead_velocity.min(min_speed)
        } else if gap < 20 {
            // Close: move cautiously, don't exceed their speed
            ahead_velocity
        } else if gap < 45 {
            // Moderate distance: can accelerate but not past them
            (ahead_velocity + max_speed) / 2
        } else {
            // Safe distance: can reach max but not exceed ahead car
            ahead_velocity.max(max_speed - 1).min(max_speed)
        };
        
        vehicle.velocity = target.max(0);
    } else {
        // No car ahead: free to accelerate to max
        vehicle.velocity = max_speed;
    }
    
    vehicle.velocity_history.push(vehicle.velocity);
}

pub fn detect_close_calls(vehicles: &mut [Vehicle], safety_distance: i32) {
    const MIN_OVERLAP_PERCENTAGE: f32 = 15.0;

    for i in 0..vehicles.len() {
        // Only count close calls if vehicle is IN the intersection
        if !is_in_intersection(&vehicles[i]) {
            continue;
        }

        for j in (i + 1)..vehicles.len() {
            // Only count close calls if BOTH vehicles are IN the intersection
            if !is_in_intersection(&vehicles[j]) {
                continue;
            }

            let bbox_i = get_vehicle_bbox(&vehicles[i]);
            let bbox_j = get_vehicle_bbox(&vehicles[j]);

            // Only count if boxes overlap
            if !bbox_i.overlaps(&bbox_j) {
                continue;
            }

            // Skip if same lane (same direction and route)
            if vehicles[i].direction == vehicles[j].direction 
                && vehicles[i].route == vehicles[j].route {
                continue;
            }

            // Skip if bidirectional (opposite directions) - that's expected behavior
            if (vehicles[i].direction == 'n' && vehicles[j].direction == 's') ||
               (vehicles[i].direction == 's' && vehicles[j].direction == 'n') ||
               (vehicles[i].direction == 'e' && vehicles[j].direction == 'w') ||
               (vehicles[i].direction == 'w' && vehicles[j].direction == 'e') {
                continue;
            }

            // Calculate overlap percentage
            let overlap_pct = bbox_i.overlap_percentage(&bbox_j);

            // Only count if overlap exceeds threshold
            if overlap_pct < MIN_OVERLAP_PERCENTAGE {
                continue;
            }

            // Count this pair only once
            if !vehicles[i].close_call_partners.contains(&j) {
                vehicles[i].close_call_count += 1;
                vehicles[j].close_call_count += 1;
                vehicles[i].close_call_partners.insert(j);
                vehicles[j].close_call_partners.insert(i);
                
                // Debug output with velocities
                unsafe {
                    if crate::DEBUG_MODE {
                        println!("CLOSE CALL detected: Vehicle {} (vel: {}) and Vehicle {} (vel: {}) - overlap: {:.1}%", 
                            vehicles[i].id, vehicles[i].velocity,
                            vehicles[j].id, vehicles[j].velocity,
                            overlap_pct);
                    }
                }
            }
            vehicles[i].is_in_collision = true;
            vehicles[j].is_in_collision = true;
        }
    }
}

pub fn update_all_vehicles(vehicles: &mut [Vehicle], safety_distance: i32) {
    let snapshot = vehicles.to_vec();
    
    // Step 1: Compute velocities
    for i in 0..vehicles.len() {
        if vehicles[i].state != VehicleState::Exited {
            auto_adjust_velocity(&mut vehicles[i], &snapshot, 2, 4, safety_distance);
        }
    }

    // Step 2: Move vehicles - PREDICTIVE pattern (like friend's code)
    // Process in order: vehicles furthest into intersection move first
    let mut order: Vec<usize> = (0..vehicles.len()).collect();
    order.sort_by(|&a, &b| {
        intersection_progress(&vehicles[b]).cmp(&intersection_progress(&vehicles[a]))
    });

    // Track which vehicles moved this frame
    let mut moved_this_frame: HashSet<usize> = HashSet::new();

    for &i in &order {
        if vehicles[i].state == VehicleState::Exited { 
            continue; 
        }
        
        // CRITICAL: Vehicles inside intersection MUST move if velocity > 0
        // No rollback allowed once committed!
        if vehicles[i].state == VehicleState::InIntersection 
            || vehicles[i].state == VehicleState::Exiting 
        {
            if vehicles[i].velocity > 0 {
                vehicles[i].move_vehicle();
                moved_this_frame.insert(i);
            }
            continue; // Skip all collision checks for committed vehicles
        }

        // For Approaching vehicles: use predictive move (friend's pattern)
        if vehicles[i].velocity == 0 {
            continue;
        }

        // Check reservation BEFORE moving
        if near_stop_line(&vehicles[i]) && !can_enter_intersection(&vehicles[i], vehicles) {
            vehicles[i].velocity = 0;
            continue;
        }

        // Predictive check: simulate move and check for overlaps
        let saved = vehicles[i].clone();
        let mut temp_vehicle = saved.clone();
        temp_vehicle.move_vehicle();
        
        let temp_bbox = get_vehicle_bbox(&temp_vehicle);
        let creates_overlap = (0..vehicles.len()).any(|j| {
            if j == i || vehicles[j].state == VehicleState::Exited {
                return false;
            }
            
            // FIX 4: Only check against vehicles that have moved if they're in the same lane
            let other = &vehicles[j];
            let other_bbox = get_vehicle_bbox(other);
            
            // Only consider vehicles in the same lane or conflicting paths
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

        // Only commit if no overlap
        if !creates_overlap {
            vehicles[i] = temp_vehicle;
            moved_this_frame.insert(i);
        } else {
            // Don't move, set velocity to 0
            vehicles[i].velocity = 0;
        }
    }

    // Step 3: Statistics
    detect_close_calls(vehicles, safety_distance);
}