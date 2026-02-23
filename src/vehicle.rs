#[derive(Clone)]
pub struct Vehicle {
    pub id: u32,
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
    pub wait_time: u32,
    pub intersection_entry_time: Option<std::time::Instant>,
    pub crossing_duration: Option<std::time::Duration>,
    pub close_call_count: u32,
    pub is_in_collision: bool,
    pub collision_partner_ids: std::collections::HashSet<usize>,
    pub close_call_partners: std::collections::HashSet<usize>,
    pub in_intersection: bool,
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
                wait_time: 0,
                intersection_entry_time: None,
                crossing_duration: None,
                close_call_count: 0,
                is_in_collision: false,
                collision_partner_ids: std::collections::HashSet::new(),
                close_call_partners: std::collections::HashSet::new(),
                in_intersection: false,
            }
        }
    }

    pub fn get_current_movement_direction(&self) -> char {
        self.current_movement_direction
    }

    pub fn sync_movement_direction_for_state(&mut self) {
        if self.state != VehicleState::Approaching && self.state != VehicleState::WaitingAtIntersection {
            return;
        }

        self.current_movement_direction = match self.direction {
            'n' => 's',
            's' => 'n',
            'e' => 'w',
            'w' => 'e',
            _ => self.current_movement_direction,
        };
    }

    pub fn move_vehicle(&mut self) {
        let (old_x, old_y) = (self.x, self.y);

        match self.state {
            VehicleState::Approaching => {
                self.approach_intersection();
            }
            VehicleState::WaitingAtIntersection => {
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

        if self.velocity == 0 {
            return;
        }

        match self.direction {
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

    fn navigate_intersection(&mut self) {
        fn gradual_move(current: i32, target: i32, velocity: i32) -> i32 {
            let diff = target - current;
            if diff.abs() <= velocity {
                target
            } else {
                current + diff.signum() * velocity
            }
        }

        match (self.direction, self.route, self.x, self.y) {
            // North approach, right turn
            ('n', 'r', _x, y) if y >= 225 && _x > 50 => {
                self.current_movement_direction = 'w';
                self.y = gradual_move(self.y, 225, self.velocity);
                if self.y == 225 {
                    self.x -= self.velocity;
                }
            }
            ('n', 'r', _x, y) if _x <= 50 && y >= 225 => {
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
            ('n', 'l', _x, y) if y < 315 => {
                self.y = (315).min(self.y + self.velocity);
                if self.y == 315 {
                    self.current_movement_direction = 'e';
                }
            }
            ('n', 'l', _x, y) if y >= 315 && _x < 750 => {
                self.current_movement_direction = 'e';
                self.y = 315;
                self.x += self.velocity;
            }
            ('n', 'l', _x, y) if _x >= 750 && y >= 315 => {
                self.record_crossing_duration();
                self.direction = 'e';
                self.current_movement_direction = 'e';
                self.x = 750;
                self.y = 315;
                self.state = VehicleState::Exiting;
            }
            // South, right turn
            ('s', 'r', _x, y) if y > 375 => {
                self.y = (375).max(self.y - self.velocity);
                if self.y == 375 {
                    self.current_movement_direction = 'e';
                    self.x = 478;
                }
            }
            ('s', 'r', _x, y) if y <= 375 && _x < 750 => {
                self.current_movement_direction = 'e';
                self.y = 375;
                self.x += self.velocity;
            }
            ('s', 'r', _x, y) if _x >= 750 && y <= 375 => {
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
            ('s', 'l', _x, y) if y > 285 => {
                self.y = (285).max(self.y - self.velocity);
                if self.y == 285 {
                    self.current_movement_direction = 'w';
                }
            }
            ('s', 'l', _x, y) if y <= 285 && _x > 50 => {
                self.current_movement_direction = 'w';
                self.y = 285;
                self.x -= self.velocity;
            }
            ('s', 'l', _x, y) if _x <= 50 && y <= 285 => {
                self.record_crossing_duration();
                self.direction = 'w';
                self.current_movement_direction = 'w';
                self.x = 50;
                self.y = 285;
                self.state = VehicleState::Exiting;
            }
            // West, left turn
            ('w', 'l', x, _y) if x < 415 => {
                self.x = (415).min(self.x + self.velocity);
                if self.x == 415 {
                    self.current_movement_direction = 'n';
                }
            }
            ('w', 'l', x, _y) if x >= 415 && _y > 50 => {
                self.current_movement_direction = 'n';
                self.x = 415;
                self.y = (50).max(self.y - self.velocity);
            }
            ('w', 'l', x, _y) if x >= 415 && _y <= 50 => {
                self.record_crossing_duration();
                self.direction = 'n';
                self.current_movement_direction = 'n';
                self.x = 415;
                self.y = 50;
                self.state = VehicleState::Exiting;
            }
            // West, straight
            ('w', 's', x, _y) if x < 750 => {
                self.x = (750).min(self.x + self.velocity);
                self.y = 345;
            }
            ('w', 's', x, _y) if x >= 750 => {
                self.record_crossing_duration();
                self.direction = 'e';
                self.x = 750;
                self.y = 345;
                self.state = VehicleState::Exiting;
            }
            // West, right turn
            ('w', 'r', x, _y) if x < 325 => {
                self.x = (325).min(self.x + self.velocity);
                if self.x == 325 {
                    self.current_movement_direction = 's';
                }
            }
            ('w', 'r', x, _y) if x >= 325 && _y < 550 => {
                self.current_movement_direction = 's';
                self.x = 325;
                self.y = (550).min(self.y + self.velocity);
            }
            ('w', 'r', x, _y) if x >= 325 && _y >= 550 => {
                self.record_crossing_duration();
                self.direction = 's';
                self.current_movement_direction = 's';
                self.x = 325;
                self.y = 550;
                self.state = VehicleState::Exiting;
            }
            // East, left turn
            ('e', 'l', x, _y) if x > 385 => {
                self.x = (385).max(self.x - self.velocity);
                if self.x == 385 {
                    self.current_movement_direction = 's';
                }
            }
            ('e', 'l', x, _y) if x <= 385 && _y < 550 => {
                self.current_movement_direction = 's';
                self.x = 385;
                self.y = (550).min(self.y + self.velocity);
            }
            ('e', 'l', x, _y) if x <= 385 && _y >= 550 => {
                self.record_crossing_duration();
                self.direction = 's';
                self.current_movement_direction = 's';
                self.x = 385;
                self.y = 550;
                self.state = VehicleState::Exiting;
            }
            // East, straight
            ('e', 's', x, _y) if x > 50 => {
                self.x = (50).max(self.x - self.velocity);
                self.y = 255;
            }
            ('e', 's', x, _y) if x <= 50 => {
                self.record_crossing_duration();
                self.direction = 'w';
                self.x = 50;
                self.y = 255;
                self.state = VehicleState::Exiting;
            }
            // East, right turn
            ('e', 'r', x, _y) if x > 475 => {
                self.x = (475).max(self.x - self.velocity);
                if self.x == 475 {
                    self.current_movement_direction = 'n';
                }
            }
            ('e', 'r', x, _y) if x <= 475 && _y > 50 => {
                self.current_movement_direction = 'n';
                self.x = 475;
                self.y = (50).max(self.y - self.velocity);
            }
            ('e', 'r', x, _y) if x <= 475 && _y <= 50 => {
                self.record_crossing_duration();
                self.direction = 'n';
                self.current_movement_direction = 'n';
                self.x = 475;
                self.y = 50;
                self.state = VehicleState::Exiting;
            }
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