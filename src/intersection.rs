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
        return;
    }

    // Approaching vehicles: check reservation gate
    if near_stop_line(vehicle) && !can_enter_intersection(vehicle, vehicles) {
        vehicle.velocity = 0;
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
}

fn are_bidirectional(dir1: char, dir2: char) -> bool {
    // Bidirectional = opposite directions (parallel but going towards each other)
    matches!(
        (dir1, dir2),
        ('n', 's') | ('s', 'n') | ('e', 'w') | ('w', 'e')
    )
}

// ✅ CONDITION 8: Check if car is going vertical (up/down)
fn is_vertical_direction(dir: char) -> bool {
    matches!(dir, 'n' | 's')
}

// ✅ CONDITION 8: Check if car is going horizontal (left/right)
fn is_horizontal_direction(dir: char) -> bool {
    matches!(dir, 'e' | 'w')
}

// ✅ CONDITION 6: Check if ANY PART of bounding box overlaps intersection
fn bbox_overlaps_intersection(bbox: &AABB) -> bool {
    bbox.right > INTERSECTION_LEFT
        && bbox.left < INTERSECTION_RIGHT
        && bbox.bottom > INTERSECTION_TOP
        && bbox.top < INTERSECTION_BOTTOM
}

pub fn detect_close_calls(vehicles: &mut [Vehicle], safety_distance: i32) {
    // Track which pairs were in close call LAST frame
    let previous_pairs: std::collections::HashSet<(u32, u32)> = vehicles
        .iter()
        .flat_map(|v| {
            v.close_call_partners.iter().map(move |&partner_id| {
                if v.id < partner_id {
                    (v.id, partner_id)
                } else {
                    (partner_id, v.id)
                }
            })
        })
        .collect();

    // Clear current close call tracking
    for vehicle in vehicles.iter_mut() {
        vehicle.is_in_collision = false;
        vehicle.close_call_partners.clear();
    }

    // Collect close call events FIRST (without borrowing vehicles)
    let mut close_call_pairs: std::collections::HashSet<(u32, u32)> = std::collections::HashSet::new();
    let mut new_close_calls: std::collections::HashSet<(u32, u32)> = std::collections::HashSet::new();

    for i in 0..vehicles.len() {
        for j in (i + 1)..vehicles.len() {
            let v1 = &vehicles[i];
            let v2 = &vehicles[j];

            let bbox1 = get_vehicle_bbox(v1);
            let bbox2 = get_vehicle_bbox(v2);

            // ✅ CONDITION 1 & 6: Both bounding boxes must touch intersection
            if !bbox_overlaps_intersection(&bbox1) || !bbox_overlaps_intersection(&bbox2) {
                continue;
            }

            // ✅ CONDITION 3: ONE must have velocity = 0, other must be moving
            let is_v1_stopped = v1.velocity == 0;
            let is_v2_stopped = v2.velocity == 0;
            let is_v1_moving = v1.velocity > 0;
            let is_v2_moving = v2.velocity > 0;

            // Must have exactly ONE stopped car and ONE moving car
            if !((is_v1_stopped && is_v2_moving) || (is_v2_stopped && is_v1_moving)) {
                continue;
            }

            // Determine which is stopped and which is moving
            let (stopped, moving) = if is_v1_stopped { (v1, v2) } else { (v2, v1) };

            // ✅ Use ACTUAL MOVEMENT DIRECTION, not entry direction
            let stopped_move_dir = stopped.get_current_movement_direction();
            let moving_move_dir = moving.get_current_movement_direction();

            // ✅ CONDITION 4: Must NOT be bidirectional (opposite directions)
            if are_bidirectional(stopped_move_dir, moving_move_dir) {
                continue;
            }

            // ✅ CONDITION 7: Must NOT come from same direction
            if stopped_move_dir == moving_move_dir {
                continue;
            }

            // ✅ CONDITION 8: Stopped car MUST be vertical (n/s) AND Moving car MUST be horizontal (e/w)
            if !is_vertical_direction(stopped_move_dir) {
                continue;
            }
            if !is_horizontal_direction(moving_move_dir) {
                continue;
            }

            // ✅ CONDITION 2: Check overlap > 15% OR safety distance violated
            let overlap_pct = bbox1.overlap_percentage(&bbox2);
            let dx = (stopped.x - moving.x) as f32;
            let dy = (stopped.y - moving.y) as f32;
            let distance = (dx * dx + dy * dy).sqrt();

            let is_overlap_violation = overlap_pct > 15.0;
            let is_distance_violation = distance < safety_distance as f32;

            if is_overlap_violation || is_distance_violation {
                // Create canonical pair (smaller id first)
                let pair = if v1.id < v2.id {
                    (v1.id, v2.id)
                } else {
                    (v2.id, v1.id)
                };
                close_call_pairs.insert(pair);
                
                // Track if this is NEW (wasn't in previous frame)
                if !previous_pairs.contains(&pair) {
                    new_close_calls.insert(pair);
                }

                unsafe {
                    if crate::DEBUG_MODE {
                        println!(
                            "🚨 CLOSE CALL: V{} (vel={}, move_dir={}, VERTICAL-STOPPED) vs V{} (vel={}, move_dir={}, HORIZONTAL-MOVING) | overlap: {:.1}%, distance: {:.1}, safety_dist: {}",
                            v1.id, v1.velocity, stopped_move_dir, v2.id, v2.velocity, moving_move_dir, overlap_pct, distance, safety_distance
                        );
                    }
                }
            }
        }
    }

    // Apply changes and update stat board
    for (i, j) in close_call_pairs.iter() {
        // Find vehicle indices by ID
        let idx_i = vehicles.iter().position(|v| v.id == *i);
        let idx_j = vehicles.iter().position(|v| v.id == *j);

        if let (Some(idx_i), Some(idx_j)) = (idx_i, idx_j) {
            // ✅ CONDITION 5: Only set is_in_collision = true when close call happens
            vehicles[idx_i].is_in_collision = true;
            vehicles[idx_j].is_in_collision = true;

            vehicles[idx_i].close_call_partners.insert(*j);
            vehicles[idx_j].close_call_partners.insert(*i);
        }
    }

    // ✅ Increment counter ONLY for NEW close calls (first frame detected)
    for (i, j) in new_close_calls.iter() {
        let idx_i = vehicles.iter().position(|v| v.id == *i);
        let idx_j = vehicles.iter().position(|v| v.id == *j);

        if let (Some(idx_i), Some(idx_j)) = (idx_i, idx_j) {
            vehicles[idx_i].close_call_count += 1;
            vehicles[idx_j].close_call_count += 1;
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

    // Step 2: Move vehicles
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

    // Step 3: Record velocity history ONCE per frame, after all adjustments
    for i in 0..vehicles.len() {
        if vehicles[i].state != VehicleState::Exited {
            vehicles[i].velocity_history.push(vehicles[i].velocity);
        }
    }

    // Step 4: Detect close calls with ALL conditions enforced
    detect_close_calls(vehicles, safety_distance);
}