#[derive(Clone)]
pub struct Vehicle {
    pub id: u32,  // Unique identifier for each vehicle
    pub x: i32,
    pub y: i32,
    pub route: char,     
    pub direction: char, 
    pub velocity: i32,   
    pub state: VehicleState,
    pub distance: f32,                    
    pub time: u32,                        
    pub velocity_history: Vec<i32>,       
    pub current_movement_direction: char, 
    pub stopped_at_intersection: bool,    
    pub wait_time: u32,                   
    pub intersection_entry_time: Option<std::time::Instant>, 
    pub crossing_duration: Option<std::time::Duration>,      
    pub close_call_count: u32,                               
    pub is_in_collision: bool, 
    pub collision_partner_ids: std::collections::HashSet<usize>, // NEW: Track which vehicles we've already counted with
    pub inner_circle_radius: i32,
    pub in_intersection: bool,
    pub was_touching_previous: bool,  // Track if boxes were touching last frame
    pub was_overlapping_previous: bool,  // Track if boxes were overlapping last frame
}

#[derive(Clone, PartialEq)]
pub enum VehicleState {
    Approaching,
    WaitingAtIntersection, 
    InIntersection,
    Exiting,
    Exited,
}

impl Vehicle {
    pub fn new(x: i32, y: i32, direction: char, route: char, velocity: i32) -> Self {
        unsafe {
            static mut VEHICLE_COUNTER: u32 = 0;
            VEHICLE_COUNTER += 1;
            let id = VEHICLE_COUNTER;
            
            Self {
                id,
                x,
                y,
                route,
                direction,
                velocity,
                state: VehicleState::Approaching,
                distance: 0.0,
                time: 0,
                velocity_history: vec![velocity],
                current_movement_direction: match direction {
                    'n' => 's',
                    's' => 'n',
                    'e' => 'w',
                    'w' => 'e',
                    _ => direction,
                },
                stopped_at_intersection: false,
                wait_time: 0,
                intersection_entry_time: None,
                crossing_duration: None,
                close_call_count: 0,
                is_in_collision: false,
                collision_partner_ids: std::collections::HashSet::new(), // NEW
                inner_circle_radius: 10,
                in_intersection: false,
                was_touching_previous: false,
                was_overlapping_previous: false,
            }
        }
    }

    
    
    pub fn auto_adjust_velocity(
        &mut self,
        vehicles: &[Vehicle],
        min_speed: i32,
        max_speed: i32,
        safety_distance: i32,
    ) {
        crate::intersection::auto_adjust_velocity(
            self,
            vehicles,
            min_speed,
            max_speed,
            safety_distance,
        );
    }

    pub fn get_current_movement_direction(&self) -> char {
        self.current_movement_direction
    }

    /// Keep `current_movement_direction` consistent with the vehicle's motion.
    ///
    /// Important: while Approaching, `direction` means the approach side
    /// (where the vehicle comes from). Inside the intersection, movement
    /// direction is managed by `navigate_intersection()`.
    pub fn sync_movement_direction_for_state(&mut self) {
        if self.state != VehicleState::Approaching && self.state != VehicleState::WaitingAtIntersection {
            return;
        }

        // Approaching motion is always toward the intersection box.
        // We use conventional movement directions here:
        //   n: up (-y), s: down (+y), e: right (+x), w: left (-x)
        self.current_movement_direction = match self.direction {
            'n' => 's',
            's' => 'n',
            'e' => 'w',
            'w' => 'e',
            _ => self.current_movement_direction,
        };
    }


    pub fn move_vehicle(&mut self) {
        // Velocity is set exclusively by auto_adjust_velocity before move_vehicle
        // is called.  Never override it here — doing so can freeze vehicles
        // inside the intersection causing permanent deadlocks.
        let (old_x, old_y) = (self.x, self.y);

        match self.state {
            VehicleState::Approaching => {
                self.approach_intersection();
            }
            VehicleState::WaitingAtIntersection => {
                // We don't actively use this state anymore; velocity gating is
                // handled in intersection.rs. Keep a safe no-op.
                if self.velocity > 0 {
                    self.state = VehicleState::Approaching;
                }
            }
            VehicleState::InIntersection => {
                self.navigate_intersection();
            }
            VehicleState::Exiting => {
                self.exit_intersection();
            }
            VehicleState::Exited => {}
        }

        
        if self.state != VehicleState::Exited {
            let dx = (self.x - old_x) as f32;
            let dy = (self.y - old_y) as f32;
            self.distance += (dx * dx + dy * dy).sqrt();
            self.time += 1;
        }

        
        if self.state == VehicleState::WaitingAtIntersection {
            self.wait_time += 1;
        }

        
        if self.state == VehicleState::InIntersection {
            if self.intersection_entry_time.is_none() {
                self.intersection_entry_time = Some(std::time::Instant::now());
            }
        }
    }

    fn approach_intersection(&mut self) {
        use crate::intersection::{INTERSECTION_BOTTOM, INTERSECTION_LEFT, INTERSECTION_RIGHT, INTERSECTION_TOP};

        // Do not advance the vehicle when stopped.
        if self.velocity == 0 {
            return;
        }

        // Pure straight-line approach to the stop line. No diagonals, no teleports.
        match self.direction {
            // From north -> moving down (+y)
            'n' => {
                let next_y = self.y + self.velocity;
                if next_y >= INTERSECTION_TOP {
                    self.y = INTERSECTION_TOP;
                    self.state = VehicleState::InIntersection;
                    self.sync_movement_direction_for_state();
                } else {
                    self.y = next_y;
                }
            }
            // From south -> moving up (-y)
            's' => {
                let next_y = self.y - self.velocity;
                if next_y <= INTERSECTION_BOTTOM {
                    self.y = INTERSECTION_BOTTOM;
                    self.state = VehicleState::InIntersection;
                    self.sync_movement_direction_for_state();
                } else {
                    self.y = next_y;
                }
            }
            // From east -> moving left (-x)
            'e' => {
                let next_x = self.x - self.velocity;
                if next_x <= INTERSECTION_RIGHT {
                    self.x = INTERSECTION_RIGHT;
                    self.state = VehicleState::InIntersection;
                    self.sync_movement_direction_for_state();
                } else {
                    self.x = next_x;
                }
            }
            // From west -> moving right (+x)
            'w' => {
                let next_x = self.x + self.velocity;
                if next_x >= INTERSECTION_LEFT {
                    self.x = INTERSECTION_LEFT;
                    self.state = VehicleState::InIntersection;
                    self.sync_movement_direction_for_state();
                } else {
                    self.x = next_x;
                }
            }
            _ => {}
        }
    }

    // Replace your navigate_intersection with this gradual-movement version:

fn navigate_intersection(&mut self) {
    // Helper: gradual approach to target coordinate
    fn gradual_move(current: i32, target: i32, velocity: i32) -> i32 {
        let diff = target - current;
        if diff.abs() <= velocity {
            target  // Snap only when very close
        } else {
            current + diff.signum() * velocity
        }
    }
    
    match (self.direction, self.route, self.x, self.y) {
        // North approach, right turn
        ('n', 'r', x, y) if y >= 225 && x > 50 => {
            self.current_movement_direction = 'w';
            // Gradual approach to turn point
            self.y = gradual_move(self.y, 225, self.velocity);
            if self.y == 225 {
                self.x -= self.velocity;
            }
        }
        ('n', 'r', x, y) if x <= 50 && y >= 225 => {
            self.record_crossing_duration();
            self.direction = 'w';
            self.current_movement_direction = 'w';
            self.x = 50.max(self.x - self.velocity);
            self.y = 225;
            self.state = VehicleState::Exiting;
        }

        // North, straight
        ('n', 's', _x, y) if y < 550 => {
            self.y = (550).min(self.y + self.velocity);
            self.x = 355;
        }
        ('n', 's', _x, y) if y >= 550 => {
            self.record_crossing_duration();
            self.direction = 's';
            self.x = 355;
            self.y = 550;
            self.state = VehicleState::Exiting;
        }

        // North, left turn
        ('n', 'l', x, y) if y < 315 => {
            self.y = (315).min(self.y + self.velocity);
            if self.y == 315 {
                self.current_movement_direction = 'e';
            }
        }
        ('n', 'l', x, y) if y >= 315 && x < 750 => {
            self.current_movement_direction = 'e';
            self.y = 315;
            self.x += self.velocity;
        }
        ('n', 'l', x, y) if x >= 750 && y >= 315 => {
            self.record_crossing_duration();
            self.direction = 'e';
            self.current_movement_direction = 'e';
            self.x = 750;
            self.y = 315;
            self.state = VehicleState::Exiting;
        }

        // South, right turn
        ('s', 'r', x, y) if y > 375 => {
            self.y = (375).max(self.y - self.velocity);
            if self.y == 375 {
                self.current_movement_direction = 'e';
                self.x = 478;
            }
        }
        ('s', 'r', x, y) if y <= 375 && x < 750 => {
            self.current_movement_direction = 'e';
            self.y = 375;
            self.x += self.velocity;
        }
        ('s', 'r', x, y) if x >= 750 && y <= 375 => {
            self.record_crossing_duration();
            self.direction = 'e';
            self.current_movement_direction = 'e';
            self.x = 750;
            self.y = 375;
            self.state = VehicleState::Exiting;
        }

        // South, straight
        ('s', 's', _x, y) if y > 50 => {
            self.y = (50).max(self.y - self.velocity);
            self.x = 445;
        }
        ('s', 's', _x, y) if y <= 50 => {
            self.record_crossing_duration();
            self.direction = 'n';
            self.x = 445;
            self.y = 50;
            self.state = VehicleState::Exiting;
        }

        // South, left turn
        ('s', 'l', x, y) if y > 285 => {
            self.y = (285).max(self.y - self.velocity);
            if self.y == 285 {
                self.current_movement_direction = 'w';
            }
        }
        ('s', 'l', x, y) if y <= 285 && x > 50 => {
            self.current_movement_direction = 'w';
            self.y = 285;
            self.x -= self.velocity;
        }
        ('s', 'l', x, y) if x <= 50 && y <= 285 => {
            self.record_crossing_duration();
            self.direction = 'w';
            self.current_movement_direction = 'w';
            self.x = 50;
            self.y = 285;
            self.state = VehicleState::Exiting;
        }

        // West approach patterns (similar gradual pattern)...
        ('w', 'l', x, y) if x < 415 => {
            self.x = (415).min(self.x + self.velocity);
            if self.x == 415 {
                self.current_movement_direction = 'n';
            }
        }
        ('w', 'l', x, y) if x >= 415 && y > 50 => {
            self.current_movement_direction = 'n';
            self.x = 415;
            self.y = (50).max(self.y - self.velocity);
        }
        ('w', 'l', x, y) if x >= 415 && y <= 50 => {
            self.record_crossing_duration();
            self.direction = 'n';
            self.current_movement_direction = 'n';
            self.x = 415;
            self.y = 50;
            self.state = VehicleState::Exiting;
        }

        ('w', 's', x, y) if x < 750 => {
            self.x = (750).min(self.x + self.velocity);
            self.y = 345;
        }
        ('w', 's', x, y) if x >= 750 => {
            self.record_crossing_duration();
            self.direction = 'e';
            self.x = 750;
            self.y = 345;
            self.state = VehicleState::Exiting;
        }

        ('w', 'r', x, y) if x < 325 => {
            self.x = (325).min(self.x + self.velocity);
            if self.x == 325 {
                self.current_movement_direction = 's';
            }
        }
        ('w', 'r', x, y) if x >= 325 && y < 550 => {
            self.current_movement_direction = 's';
            self.x = 325;
            self.y = (550).min(self.y + self.velocity);
        }
        ('w', 'r', x, y) if x >= 325 && y >= 550 => {
            self.record_crossing_duration();
            self.direction = 's';
            self.current_movement_direction = 's';
            self.x = 325;
            self.y = 550;
            self.state = VehicleState::Exiting;
        }

        // East approach patterns...
        ('e', 'l', x, y) if x > 385 => {
            self.x = (385).max(self.x - self.velocity);
            if self.x == 385 {
                self.current_movement_direction = 's';
            }
        }
        ('e', 'l', x, y) if x <= 385 && y < 550 => {
            self.current_movement_direction = 's';
            self.x = 385;
            self.y = (550).min(self.y + self.velocity);
        }
        ('e', 'l', x, y) if x <= 385 && y >= 550 => {
            self.record_crossing_duration();
            self.direction = 's';
            self.current_movement_direction = 's';
            self.x = 385;
            self.y = 550;
            self.state = VehicleState::Exiting;
        }

        ('e', 's', x, y) if x > 50 => {
            self.x = (50).max(self.x - self.velocity);
            self.y = 255;
        }
        ('e', 's', x, y) if x <= 50 => {
            self.record_crossing_duration();
            self.direction = 'w';
            self.x = 50;
            self.y = 255;
            self.state = VehicleState::Exiting;
        }

        ('e', 'r', x, y) if x > 475 => {
            self.x = (475).max(self.x - self.velocity);
            if self.x == 475 {
                self.current_movement_direction = 'n';
            }
        }
        ('e', 'r', x, y) if x <= 475 && y > 50 => {
            self.current_movement_direction = 'n';
            self.x = 475;
            self.y = (50).max(self.y - self.velocity);
        }
        ('e', 'r', x, y) if x <= 475 && y <= 50 => {
            self.record_crossing_duration();
            self.direction = 'n';
            self.current_movement_direction = 'n';
            self.x = 475;
            self.y = 50;
            self.state = VehicleState::Exiting;
        }

        // Fallback: continue in current movement direction
        _ => match self.current_movement_direction {
            'n' => self.y = self.y.saturating_sub(self.velocity),
            's' => self.y = self.y.saturating_add(self.velocity),
            'e' => self.x = self.x.saturating_add(self.velocity),
            'w' => self.x = self.x.saturating_sub(self.velocity),
            _ => {}
        },
    }
}
    
    fn record_crossing_duration(&mut self) {
        if let Some(start) = self.intersection_entry_time {
            self.crossing_duration = Some(start.elapsed());
        }
        
        self.is_in_collision = false;
    }

    fn exit_intersection(&mut self) {
        match self.direction {
            'n' => {
                self.y -= self.velocity;
                if self.y < 0 {
                    self.state = VehicleState::Exited;
                    self.is_in_collision = false; 
                }
            }
            's' => {
                self.y += self.velocity;
                if self.y > 600 {
                    self.state = VehicleState::Exited;
                    self.is_in_collision = false; 
                }
            }
            'e' => {
                self.x += self.velocity;
                if self.x > 800 {
                    self.state = VehicleState::Exited;
                    self.is_in_collision = false; 
                }
            }
            'w' => {
                self.x -= self.velocity;
                if self.x < 0 {
                    self.state = VehicleState::Exited;
                    self.is_in_collision = false; 
                }
            }
            _ => {}
        }
    }
}



pub fn update_all_vehicles(vehicles: &mut [Vehicle], safety_distance: i32) {
    crate::intersection::update_all_vehicles(vehicles, safety_distance);
}