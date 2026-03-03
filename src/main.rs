mod events;
mod intersection;
mod render;
mod routes;
mod stats;
mod traffic;
mod vehicle;
use crate::intersection::is_in_intersection;
use events::{handle_events, random_spawn_enabled, spawn_random_vehicle};
use rand::Rng;
use sdl2::image::InitFlag;
use sdl2::pixels::Color;
use vehicle::{update_all_vehicles, Vehicle};
static mut DEBUG_MODE: bool = false;
static mut SPEED_MULTIPLIER: f32 = 1.0;

fn main() {
    let sdl_context = sdl2::init().unwrap();
    let video_subsystem = sdl_context.video().unwrap();
    let window = video_subsystem
        .window("Smart Road Simulation", 800, 600)
        .position_centered()
        .build()
        .unwrap();

    let mut canvas = window.into_canvas().build().unwrap();
    canvas.set_draw_color(Color::RGB(0, 0, 0));
    canvas.clear();
    canvas.present();

    let mut event_pump = sdl_context.event_pump().unwrap();
    let mut vehicles: Vec<Vehicle> = Vec::new();
    let texture_creator = canvas.texture_creator();
    let _image_context = sdl2::image::init(InitFlag::PNG).unwrap();

    use sdl2::image::LoadTexture;
    let car_up_texture = texture_creator
        .load_texture("src/assets/car_up.png")
        .or_else(|_| texture_creator.load_texture("assets/car_up.png"))
        .expect("Failed to load car_up sprite");
    let car_down_texture = texture_creator
        .load_texture("src/assets/car_down.png")
        .or_else(|_| texture_creator.load_texture("assets/car_down.png"))
        .expect("Failed to load car_down sprite");
    let car_left_texture = texture_creator
        .load_texture("src/assets/car_left.png")
        .or_else(|_| texture_creator.load_texture("assets/car_left.png"))
        .expect("Failed to load car_left sprite");
    let car_right_texture = texture_creator
        .load_texture("src/assets/car_right.png")
        .or_else(|_| texture_creator.load_texture("assets/car_right.png"))
        .expect("Failed to load car_right sprite");

    let city_texture = texture_creator
        .load_texture("src/assets/city.png")
        .or_else(|_| texture_creator.load_texture("assets/city.png"))
        .ok();

    let city2_texture = texture_creator
        .load_texture("src/assets/city2.png")
        .or_else(|_| texture_creator.load_texture("assets/city2.png"))
        .ok();

    let mut passed_vehicles: Vec<Vehicle> = Vec::new();
    let safety_distance = 30;

    let ttf_context = sdl2::ttf::init().expect("Failed to init TTF context");
    let font = ttf_context
        .load_font("src/assets/font.ttf", 12)
        .or_else(|_| ttf_context.load_font("assets/font.ttf", 12))
        .expect("Failed to load font");

    let mut last_spawn = std::time::Instant::now();

    const TARGET_FPS: u32 = 30;
    const FRAME_DURATION: u32 = 1000 / TARGET_FPS;
    let mut frame_start = std::time::Instant::now();

    'running: loop {
        frame_start = std::time::Instant::now();

        let mut exit_requested = false;

        for event in event_pump.poll_iter() {
            if let sdl2::event::Event::KeyDown {
                keycode: Some(sdl2::keyboard::Keycode::D),
                ..
            } = &event
            {
                unsafe {
                    DEBUG_MODE = !DEBUG_MODE;
                }
                continue;
            }

            if let sdl2::event::Event::KeyDown {
                keycode: Some(sdl2::keyboard::Keycode::S),
                ..
            } = &event
            {
                unsafe {
                    let old_multiplier = SPEED_MULTIPLIER;
                    SPEED_MULTIPLIER = if SPEED_MULTIPLIER == 1.0 { 2.0 } else { 1.0 };
                    let scale = SPEED_MULTIPLIER / old_multiplier;
                    for v in vehicles.iter_mut() {
                        if v.velocity > 0 {
                            v.velocity = (v.velocity as f32 * scale).round() as i32;
                            if v.velocity < 1 {
                                v.velocity = 1;
                            }
                        }
                    }
                }
                continue;
            }

            if !handle_events(event, &mut vehicles) {
                exit_requested = true;
                break;
            }
        }

        if exit_requested {
            stats::show_statistics_window(
                &mut canvas,
                &mut event_pump,
                &passed_vehicles,
                safety_distance,
                &ttf_context,
                &vehicles,
            );
            break 'running;
        }

        if random_spawn_enabled() && last_spawn.elapsed() > std::time::Duration::from_millis(500) {
            let approaches = ['n', 's', 'e', 'w'];
            let mut rng = rand::thread_rng();
            let idx = rng.gen_range(0..4);
            spawn_random_vehicle(approaches[idx], &mut vehicles);
            last_spawn = std::time::Instant::now();
        }

        canvas.set_draw_color(Color::RGB(0, 0, 0));
        canvas.clear();

        render::render_intersection_with_landscape(
            &mut canvas,
            Some(&font),
            city_texture.as_ref(),
            city2_texture.as_ref(),
        );

        update_all_vehicles(&mut vehicles, safety_distance);

        for (index, vehicle) in vehicles.iter_mut().enumerate() {
            let currently_in_intersection = is_in_intersection(vehicle);

            if !vehicle.in_intersection && currently_in_intersection {
                vehicle.in_intersection = true;
            } else if vehicle.in_intersection && !currently_in_intersection {
                vehicle.in_intersection = false;
            }
        }

        let mut i = 0;
        while i < vehicles.len() {
            if vehicles[i].state == vehicle::VehicleState::Exited {
                passed_vehicles.push(vehicles.remove(i));
            } else {
                i += 1;
            }
        }

        unsafe {
            render::render_vehicles_with_velocity(
                &mut canvas,
                &vehicles,
                &car_up_texture,
                &car_down_texture,
                &car_left_texture,
                &car_right_texture,
                DEBUG_MODE,
                &font,
            );
        }

        canvas.present();

        let elapsed = frame_start.elapsed();
        let elapsed_ms = elapsed.as_millis() as u32;

        if (elapsed_ms < FRAME_DURATION) {
            let sleep_time = FRAME_DURATION - elapsed_ms;
            std::thread::sleep(std::time::Duration::from_millis(sleep_time as u64));
        }
    }
}

#[test]
fn test_collision_detection() {
    use crate::stats::detect_close_calls;
    let mut vehicles = Vec::new();

    vehicles.push(Vehicle::new(400, 100, 'n', 's', 0));
    vehicles.push(Vehicle::new(400, 500, 's', 'n', 0));

    for _ in 0..100 {
        vehicles[0].y += 5;
        vehicles[1].y -= 5;

        detect_close_calls(&mut vehicles, 60);

        let distance = ((vehicles[0].y - vehicles[1].y) as f32).abs();

        if (distance <= 20.0) {
            assert!(vehicles[0].is_in_collision);
            assert!(vehicles[1].is_in_collision);
            return;
        }
    }

    panic!("Collision not detected");
}

#[test]
fn test_collision_detection_2() {
    use crate::stats::detect_close_calls;
    let mut vehicle1 = Vehicle::new(400, 300, 's', 'l', 5);
    let mut vehicle2 = Vehicle::new(400, 500, 'n', 'l', 5);
    vehicle1.direction = 's';
    vehicle2.direction = 'n';
    vehicle1.route = 'l';
    vehicle2.route = 'l';
    vehicle1.velocity = 5;
    vehicle2.velocity = 5;

    let mut vehicles = vec![vehicle1, vehicle2];

    for _ in 0..18 {
        for vehicle in &mut vehicles {
            vehicle.move_vehicle();
        }
    }

    detect_close_calls(&mut vehicles, 20);

    assert!(vehicles[0].is_in_collision);
    assert!(vehicles[1].is_in_collision);

    assert_eq!(vehicles[0].velocity, 0);
    assert_eq!(vehicles[1].velocity, 0);
}
