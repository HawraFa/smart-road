#[derive(Clone)]
pub struct Vehicle {
    pub id: u32,
    pub x: i32,
    pub y: i32,
    pub route: char,
    pub direction: char,
    pub velocity: i32,
    pub state: VehicleState,
    pub velocity_history: Vec<i32>,
    pub current_movement_direction: char,
    pub intersection_entry_time: Option<std::time::Instant>,
    pub crossing_duration: Option<std::time::Duration>,
    pub close_call_count: u32,
    pub is_in_collision: bool,
    pub close_call_partners: std::collections::HashSet<u32>,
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
                velocity_history: Vec::new(),
                current_movement_direction: match direction {
                    'n' => 's',
                    's' => 'n',
                    'e' => 'w',
                    'w' => 'e',
                    _ => direction,
                },
                intersection_entry_time: None,
                crossing_duration: None,
                close_call_count: 0,
                is_in_collision: false,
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
        match self.state {
            VehicleState::Approaching => {
                crate::routes::approach_intersection(self);
            }
            VehicleState::WaitingAtIntersection => {
                if self.velocity > 0 {
                    self.state = VehicleState::Approaching;
                }
            }
            VehicleState::InIntersection => {
                crate::routes::navigate_intersection(self);
            }
            VehicleState::Exiting => {
                crate::routes::exit_intersection(self);
            }
            VehicleState::Exited => {}
        }

        if self.state == VehicleState::InIntersection {
            if self.intersection_entry_time.is_none() {
                self.intersection_entry_time = Some(std::time::Instant::now());
            }
        }
    }
}

pub fn update_all_vehicles(vehicles: &mut [Vehicle], safety_distance: i32) {
    crate::traffic::update_all_vehicles(vehicles, safety_distance);
}