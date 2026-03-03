use crate::vehicle::Vehicle;
use rand::prelude::SliceRandom;
use rand::Rng;
use sdl2::event::Event;
use sdl2::keyboard::Keycode;
use std::sync::OnceLock;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

static RANDOM_SPAWN: OnceLock<AtomicBool> = OnceLock::new();

pub fn random_spawn_enabled() -> bool {
    RANDOM_SPAWN
        .get_or_init(|| AtomicBool::new(false))
        .load(Ordering::Relaxed)
}

pub fn set_random_spawn(enabled: bool) {
    RANDOM_SPAWN
        .get_or_init(|| AtomicBool::new(false))
        .store(enabled, Ordering::Relaxed);
}

fn random_velocity() -> i32 {
    let vels = [2, 3, 4];
    let idx = rand::thread_rng().gen_range(0..3);
    let base = vels[idx];
    let multiplier = unsafe { crate::SPEED_MULTIPLIER };
    (base as f32 * multiplier) as i32
}

static mut LAST_SPAWN: Option<Instant> = None;
const MIN_SPAWN_DELAY_MS: u64 = 400;

fn can_spawn_now() -> bool {
    unsafe {
        match LAST_SPAWN {
            Some(last) => last.elapsed() >= Duration::from_millis(MIN_SPAWN_DELAY_MS),
            None => true,
        }
    }
}

fn update_last_spawn() {
    unsafe {
        LAST_SPAWN = Some(Instant::now());
    }
}

pub fn allowed_lane_spawn_point(lane: u8) -> Option<(i32, i32, char, char)> {
    match lane {
        1 => Some((325, 50, 'n', 'r')), 
        2 => Some((355, 50, 'n', 's')), 
        3 => Some((385, 50, 'n', 'l')), 
        7 => Some((475, 550, 's', 'r')), 
        8 => Some((445, 550, 's', 's')), 
        9 => Some((415, 550, 's', 'l')), 
        16 => Some((50, 315, 'w', 'l')), 
        17 => Some((50, 345, 'w', 's')), 
        18 => Some((50, 375, 'w', 'r')), 
        22 => Some((750, 285, 'e', 'l')), 
        23 => Some((750, 255, 'e', 's')), 
        24 => Some((750, 225, 'e', 'r')), 
        _ => None,
    }
}

pub fn spawn_random_vehicle(approach: char, vehicles: &mut Vec<Vehicle>) {
    if (!can_spawn_now()) {
        return;
    }

    let approach_lanes: Vec<u8> = match approach {
        'n' => vec![1, 2, 3],    
        's' => vec![7, 8, 9],    
        'w' => vec![16, 17, 18], 
        'e' => vec![22, 23, 24], 
        _ => return,
    };

    let mut rng = rand::thread_rng();
    let lane = *approach_lanes.choose(&mut rng).unwrap();

    if let Some((x, y, dir, route)) = allowed_lane_spawn_point(lane) {
        let velocity = random_velocity();
        let (hw, hh) = match dir { 'n' | 's' => (13i32, 22i32), _ => (22i32, 13i32) };
        let spawn_bbox = crate::intersection::AABB { left: x-hw, top: y-hh, right: x+hw, bottom: y+hh };
        let overlap = vehicles.iter().any(|v| {
            crate::intersection::get_vehicle_bbox(v).overlaps(&spawn_bbox)
        });
        if overlap {
            return;
        }
        vehicles.push(Vehicle::new(x, y, dir, route, velocity));
        update_last_spawn();
    }
}

pub fn spawn_vehicle_at_lane(lane: u8, vehicles: &mut Vec<Vehicle>) {
    if (!can_spawn_now()) {
        return;
    }

    if let Some((x, y, dir, route)) = allowed_lane_spawn_point(lane) {
        let velocity = random_velocity();
        let (hw, hh) = match dir { 'n' | 's' => (13i32, 22i32), _ => (22i32, 13i32) };
        let spawn_bbox = crate::intersection::AABB { left: x-hw, top: y-hh, right: x+hw, bottom: y+hh };
        let overlap = vehicles.iter().any(|v| {
            crate::intersection::get_vehicle_bbox(v).overlaps(&spawn_bbox)
        });
        if overlap {
            return;
        }
        vehicles.push(Vehicle::new(x, y, dir, route, velocity));
        update_last_spawn();
    }
}

const MAX_VEHICLES: usize = 12;

pub fn handle_events(event: Event, vehicles: &mut Vec<Vehicle>) -> bool {
    match event {
        Event::Quit { .. }
        | Event::KeyDown {
            keycode: Some(Keycode::Escape),
            ..
        } => {
            return false;
        }
        Event::KeyDown {
            keycode: Some(Keycode::Up),
            ..
        } => {
            if vehicles.len() < MAX_VEHICLES {
                spawn_random_vehicle('s', vehicles); 
            }
        }
        Event::KeyDown {
            keycode: Some(Keycode::Down),
            ..
        } => {
            if vehicles.len() < MAX_VEHICLES {
                spawn_random_vehicle('n', vehicles); 
            }
        }
        Event::KeyDown {
            keycode: Some(Keycode::Right),
            ..
        } => {
            if vehicles.len() < MAX_VEHICLES {
                spawn_random_vehicle('w', vehicles); 
            }
        }
        Event::KeyDown {
            keycode: Some(Keycode::Left),
            ..
        } => {
            if vehicles.len() < MAX_VEHICLES {
                spawn_random_vehicle('e', vehicles); 
            }
        }
        Event::KeyDown {
            keycode: Some(Keycode::R),
            ..
        } => {
            let enabled = !random_spawn_enabled();
            set_random_spawn(enabled);
        }
        _ => {}
    }
    return true;
}