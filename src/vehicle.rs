#[derive(Clone)]
pub struct Vehicle {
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
    pub inner_circle_radius: i32,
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
        Self {
            x,
            y,
            route,
            direction,
            velocity,
            state: VehicleState::Approaching,
            distance: 0.0,
            time: 0,
            velocity_history: vec![velocity],
            current_movement_direction: direction,
            stopped_at_intersection: false,
            wait_time: 0,
            intersection_entry_time: None,
            crossing_duration: None,
            close_call_count: 0,
            is_in_collision: false,
            inner_circle_radius: 10,
            in_intersection: false,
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

    
    fn should_stop_at_intersection(&self) -> bool {
        match self.direction {
            'n' => self.y >= 240 && self.y <= 260, 
            's' => self.y <= 360 && self.y >= 340,
            'e' => self.x <= 460 && self.x >= 440,
            'w' => self.x >= 340 && self.x <= 360,
            _ => false,
        }
    }

    
    fn is_intersection_clear(&self, vehicles: &[Vehicle]) -> bool {
        let intersection_bounds = (300, 500, 200, 400); 

        
        let vehicles_in_intersection = vehicles
            .iter()
            .filter(|v| {
                v.state == VehicleState::InIntersection
                    && v.x > intersection_bounds.0
                    && v.x < intersection_bounds.1
                    && v.y > intersection_bounds.2
                    && v.y < intersection_bounds.3
            })
            .count();

        
        vehicles_in_intersection < 3
    }

    pub fn move_vehicle(&mut self) {
        if self.is_in_collision {
            self.velocity = 0;
        }
        let (old_x, old_y) = (self.x, self.y);

        match self.state {
            VehicleState::Approaching => {
                self.approach_intersection();
            }
            VehicleState::WaitingAtIntersection => {
                if self.is_intersection_clear(&[]) {
                    self.state = VehicleState::Approaching;
                    self.stopped_at_intersection = false;
                    self.velocity = if self.velocity_history.len() > 1 {
                        self.velocity_history[self.velocity_history.len() - 2]
                    } else {
                        2 
                    };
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
        
        if self.should_stop_at_intersection() {
            if !self.is_intersection_clear(&[]) {
                self.state = VehicleState::WaitingAtIntersection;
                self.stopped_at_intersection = true;
                self.velocity = 0;
                return;
            }
        }

        
        match self.direction {
            'n' => {
                let next_y = self.y + self.velocity;
                if next_y >= 225 && self.route == 'r' {
                    
                    self.y = 225;
                    self.state = VehicleState::InIntersection;
                    self.current_movement_direction = 'w';
                    self.x = 323; 
                } else if next_y >= 250 {
                    self.state = VehicleState::InIntersection;
                } else {
                    self.y = next_y;
                }
            }
            's' => {
                let next_y = self.y - self.velocity;
                if next_y <= 375 && self.route == 'r' {
                    
                    self.y = 375;
                    self.state = VehicleState::InIntersection;
                    self.current_movement_direction = 'w';
                    self.x = 478;
                } else if next_y <= 350 {
                    self.state = VehicleState::InIntersection;
                } else {
                    self.y = next_y;
                }
            }
            'e' => {
                let next_x = self.x - self.velocity;
                if next_x <= 485 && self.route == 'l' {
                    
                    if self.x > 475 {
                        self.x -= self.velocity;
                    }
                    if self.y < 225 {
                        self.y += self.velocity;
                    }
                    if self.x <= 475 && self.y >= 225 {
                        self.state = VehicleState::InIntersection;
                        self.current_movement_direction = 'n';
                    }
                } else if next_x <= 450 {
                    self.state = VehicleState::InIntersection;
                } else {
                    self.x = next_x;
                }
            }
            'w' => {
                let next_x = self.x + self.velocity;
                if next_x >= 327 && self.route == 'l' {
                    
                    if self.x < 325 {
                        self.x += self.velocity;
                    }
                    if self.y < 375 {
                        self.y += self.velocity;
                    }
                    if self.x >= 325 && self.y >= 375 {
                        self.state = VehicleState::InIntersection;
                        self.current_movement_direction = 's';
                    }
                } else if next_x >= 350 {
                    self.state = VehicleState::InIntersection;
                } else {
                    self.x = next_x;
                }
            }
            _ => {}
        }
    }

    fn navigate_intersection(&mut self) {
        
        if self.velocity == 0 {
            return;
        }

        
        match (self.direction, self.route, self.x, self.y) {
            
            ('n', 'r', x, y) if y >= 225 && x > 50 => {
                self.current_movement_direction = 'w';
                self.y = 225; 
                self.x -= self.velocity;
            }
            ('n', 'r', x, y) if x <= 50 && y >= 225 => {
                
                self.record_crossing_duration();
                self.direction = 'w';
                self.current_movement_direction = 'w';
                self.x = 50; 
                self.y = 225; 
                self.state = VehicleState::Exiting;
            }

            
            ('n', 's', _x, y) if y < 550 => {
                self.y += self.velocity;
                self.x = 355; 
            }
            ('n', 's', _x, y) if y >= 550 => {
                self.record_crossing_duration();
                self.direction = 's';
                self.x = 355; 
                self.y = 550; 
                self.state = VehicleState::Exiting;
            }

            
            ('n', 'l', x, y) if y < 315 => {
                self.y += self.velocity;
                if self.y >= 315 {
                    self.current_movement_direction = 'e';
                    self.y = 315; 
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

            
            ('s', 'r', x, y) if y > 375 => {
                
                if self.y - self.velocity <= 375 {
                    self.current_movement_direction = 'e';
                    self.y = 375; 
                    self.x = 478; 
                } else {
                    self.y -= self.velocity;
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

            
            ('s', 's', _x, y) if y > 50 => {
                self.y -= self.velocity;
                self.x = 445; 
            }
            ('s', 's', _x, y) if y <= 50 => {
                self.record_crossing_duration();
                self.direction = 'n';
                self.x = 445; 
                self.y = 50; 
                self.state = VehicleState::Exiting;
            }

            
            ('s', 'l', x, y) if y > 285 => {
                self.y -= self.velocity;
                if self.y <= 285 {
                    self.current_movement_direction = 'w';
                    self.y = 285; 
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

            
            ('w', 'r', x, y) if x < 415 => {
                
                if self.x + self.velocity >= 415 {
                    self.current_movement_direction = 'n';
                    self.x = 415; 
                } else {
                    self.x += self.velocity;
                }
            }
            ('w', 'r', x, y) if x >= 415 && y > 50 => {
                self.current_movement_direction = 'n';
                self.x = 415; 
                self.y -= self.velocity;
            }
            ('w', 'r', x, y) if x >= 415 && y <= 50 => {
                
                self.record_crossing_duration();
                self.direction = 'n';
                self.current_movement_direction = 'n';
                self.x = 415; 
                self.y = 50; 
                self.state = VehicleState::Exiting;
            }

            
            ('w', 's', x, y) if x < 750 => {
                self.x += self.velocity;
                self.y = 345; 
            }
            ('w', 's', x, y) if x >= 750 => {
                self.record_crossing_duration();
                self.direction = 'e';
                self.x = 750; 
                self.y = 345; 
                self.state = VehicleState::Exiting;
            }

            
            ('w', 'l', x, y) if x < 325 => {
                self.x += self.velocity;
                if self.x >= 325 {
                    self.current_movement_direction = 's';
                    self.x = 325; 
                }
            }
            ('w', 'l', x, y) if x >= 325 && y < 550 => {
                self.current_movement_direction = 's';
                self.x = 325; 
                self.y += self.velocity;
            }
            ('w', 'l', x, y) if x >= 325 && y >= 550 => {
                self.record_crossing_duration();
                self.direction = 's';
                self.current_movement_direction = 's';
                self.x = 325; 
                self.y = 550; 
                self.state = VehicleState::Exiting;
            }

            
            ('e', 'r', x, y) if x > 385 => {
                
                if self.x - self.velocity <= 385 {
                    self.current_movement_direction = 's';
                    self.x = 385; 
                } else {
                    self.x -= self.velocity;
                }
            }
            ('e', 'r', x, y) if x <= 385 && y < 550 => {
                self.current_movement_direction = 's';
                self.x = 385; 
                self.y += self.velocity;
            }
            ('e', 'r', x, y) if x <= 385 && y >= 550 => {
                
                self.record_crossing_duration();
                self.direction = 's';
                self.current_movement_direction = 's';
                self.x = 385; 
                self.y = 550; 
                self.state = VehicleState::Exiting;
            }

            
            ('e', 's', x, y) if x > 50 => {
                self.x -= self.velocity;
                self.y = 255; 
            }
            ('e', 's', x, y) if x <= 50 => {
                self.record_crossing_duration();
                self.direction = 'w';
                self.x = 50; 
                self.y = 255; 
                self.state = VehicleState::Exiting;
            }

            
            ('e', 'l', x, y) if x > 475 => {
                self.x -= self.velocity;
                if self.x <= 475 {
                    self.current_movement_direction = 'n';
                    self.x = 475; 
                }
            }
            ('e', 'l', x, y) if x <= 475 && y > 50 => {
                self.current_movement_direction = 'n';
                self.x = 475; 
                self.y -= self.velocity;
            }
            ('e', 'l', x, y) if x <= 475 && y <= 50 => {
                self.record_crossing_duration();
                self.direction = 'n';
                self.current_movement_direction = 'n';
                self.x = 475; 
                self.y = 50; 
                self.state = VehicleState::Exiting;
            }

            
            _ => match self.current_movement_direction {
                'n' => self.y -= self.velocity,
                's' => self.y += self.velocity,
                'e' => self.x += self.velocity,
                'w' => self.x -= self.velocity,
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