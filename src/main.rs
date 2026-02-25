mod events;
mod intersection;
mod render;
mod stats;
mod vehicle;
use crate::intersection::is_in_intersection;
use events::{handle_events, random_spawn_enabled, spawn_random_vehicle};
use rand::Rng;
use sdl2::image::InitFlag;
use sdl2::pixels::Color;
use sdl2::rect::Rect;
use sdl2::render::TextureQuery;
use sdl2::ttf::Sdl2TtfContext;
use vehicle::{update_all_vehicles, Vehicle};
static mut DEBUG_MODE: bool = false;
static mut SPEED_MULTIPLIER: f32 = 1.0;
pub static mut FONT: Option<*const sdl2::ttf::Font> = None;

fn show_statistics_window(
    canvas: &mut sdl2::render::Canvas<sdl2::video::Window>,
    event_pump: &mut sdl2::EventPump,
    passed_vehicles: &[Vehicle],
    _safety_distance: i32,
    ttf_context: &Sdl2TtfContext,
    active_vehicles: &[Vehicle],
) {
    use sdl2::event::Event;
    use sdl2::keyboard::Keycode;
    let font = ttf_context
        .load_font("src/assets/font.ttf", 24)
        .or_else(|_| ttf_context.load_font("assets/font.ttf", 24))
        .or_else(|_| ttf_context.load_font("font.ttf", 24))
        .expect("Failed to load font");

    'stats: loop {
        canvas.set_draw_color(Color::RGB(30, 30, 30));
        canvas.clear();

        let max_count = passed_vehicles.len();

        let mut all_speeds = Vec::new();
        for v in passed_vehicles {
            all_speeds.extend(&v.velocity_history);
        }
        let max_velocity = *all_speeds.iter().max().unwrap_or(&0);
        let min_velocity = *all_speeds.iter().min().unwrap_or(&0);

        let times: Vec<f64> = passed_vehicles
            .iter()
            .filter_map(|v| v.crossing_duration.map(|d| d.as_secs_f64()))
            .collect();
        let max_time = times.iter().cloned().reduce(f64::max).unwrap_or(0.0);
        let min_time = times.iter().cloned().reduce(f64::min).unwrap_or(0.0);

        // ✅ FIXED: Count close calls from BOTH passed AND active vehicles
        let close_calls: u32 = passed_vehicles
            .iter()
            .chain(active_vehicles.iter())
            .map(|v| v.close_call_count)
            .sum::<u32>()
            / 2;

        let stats = [
            format!("=== Simulation Statistics ==="),
            format!("Vehicles passed: {}", max_count),
            format!("Fastest speed: {} units/frame", max_velocity),
            format!("Slowest speed: {} units/frame", min_velocity),
            format!("Max intersection time: {:.2} s", max_time),
            format!("Min intersection time: {:.2} s", min_time),
            format!("Close calls: {}", close_calls),
            format!("Press Esc or close window to exit."),
        ];

        let mut y = 60;
        for line in &stats {
            let surface = font
                .render(line)
                .blended(Color::RGB(255, 255, 255))
                .unwrap();
            let texture_creator = canvas.texture_creator();
            let texture = texture_creator
                .create_texture_from_surface(&surface)
                .unwrap();
            let TextureQuery { width, height, .. } = texture.query();
            let target = Rect::new(60, y, width, height);
            canvas.copy(&texture, None, Some(target)).ok();
            y += 40;
        }
        canvas.present();

        for event in event_pump.wait_iter() {
            match event {
                Event::Quit { .. }
                | Event::KeyDown {
                    keycode: Some(Keycode::Escape),
                    ..
                } => break 'stats,
                _ => {}
            }
        }
    }
}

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

    let bush_texture = texture_creator
        .load_texture("src/assets/bush.png")
        .or_else(|_| texture_creator.load_texture("assets/bush.png"))
        .ok();

    let city_texture = texture_creator
        .load_texture("src/assets/city.png")
        .or_else(|_| texture_creator.load_texture("assets/city.png"))
        .ok();

    let city2_texture = texture_creator
        .load_texture("src/assets/city2.png")
        .or_else(|_| texture_creator.load_texture("assets/city2.png"))
        .ok();

    let green_land_texture = texture_creator
        .load_texture("src/assets/green_land.png")
        .or_else(|_| texture_creator.load_texture("assets/green_land.png"))
        .ok();

    let mut passed_vehicles: Vec<Vehicle> = Vec::new();
    let safety_distance = 30;

    let ttf_context = sdl2::ttf::init().expect("Failed to init TTF context");
    let font = ttf_context
        .load_font("src/assets/font.ttf", 12)
        .or_else(|_| ttf_context.load_font("assets/font.ttf", 12))
        .expect("Failed to load font");

    println!("=== CONTROLS ===");
    println!("Arrow Keys: Spawn vehicles from specific directions");
    println!("R: Toggle continuous random spawning");
    println!("D: Toggle debug visualization");
    println!("S: Toggle speed multiplier (1x / 2x)");
    println!("ESC: Exit and show statistics");
    println!("================");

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
                    println!(
                        "Debug visualization: {}",
                        if DEBUG_MODE { "ON" } else { "OFF" }
                    );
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
                    // Scale all existing vehicle velocities to match new multiplier
                    for v in vehicles.iter_mut() {
                        if v.velocity > 0 {
                            v.velocity = (v.velocity as f32 * scale).round() as i32;
                            if v.velocity < 1 {
                                v.velocity = 1;
                            }
                        }
                    }
                    println!(
                        "Game speed: {}x",
                        SPEED_MULTIPLIER
                    );
                }
                continue;
            }

            if !handle_events(event, &mut vehicles) {
                exit_requested = true;
                break;
            }
        }

        if exit_requested {
            show_statistics_window(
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
            bush_texture.as_ref(),
            bush_texture.as_ref(),
            city_texture.as_ref(),
            city2_texture.as_ref(),
        );

        update_all_vehicles(&mut vehicles, safety_distance);

        for (index, vehicle) in vehicles.iter_mut().enumerate() {
            let currently_in_intersection = is_in_intersection(vehicle);

            if !vehicle.in_intersection && currently_in_intersection {
                unsafe {
                    if DEBUG_MODE {
                        println!(
                            "Vehicle {} entered intersection at ({}, {})",
                            index, vehicle.x, vehicle.y
                        );
                    }
                }
                vehicle.in_intersection = true;
            } else if vehicle.in_intersection && !currently_in_intersection {
                unsafe {
                    if DEBUG_MODE {
                        println!(
                            "Vehicle {} exited intersection at ({}, {})",
                            index, vehicle.x, vehicle.y
                        );
                    }
                }
                vehicle.in_intersection = false;
            } else if vehicle.in_intersection {
                unsafe {
                    if DEBUG_MODE {
                        println!(
                            "Vehicle {} in intersection at ({}, {})",
                            index, vehicle.x, vehicle.y
                        );
                    }
                }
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

        if elapsed_ms < FRAME_DURATION {
            let sleep_time = FRAME_DURATION - elapsed_ms;
            std::thread::sleep(std::time::Duration::from_millis(sleep_time as u64));
        }
    }
}

fn render_velocity_bar(canvas: &mut sdl2::render::Canvas<sdl2::video::Window>, vehicle: &Vehicle) {
    use sdl2::pixels::Color;
    use sdl2::rect::Rect;
    let x = vehicle.x - 15;
    let y = vehicle.y - 30;
    let width = 30;
    let height = 4;

    canvas.set_draw_color(Color::RGB(50, 50, 50));
    canvas.fill_rect(Rect::new(x, y, width, height)).ok();

    let (color, bar_width) = match vehicle.velocity {
        0 => (Color::RGB(255, 0, 0), 0),
        1..=2 => (Color::RGB(255, 165, 0), width / 4),
        3 => (Color::RGB(255, 255, 0), width * 3 / 4),
        4.. => (Color::RGB(0, 255, 0), width),
        _ => (Color::RGB(128, 128, 128), 0),
    };

    if bar_width > 0 {
        canvas.set_draw_color(color);
        canvas.fill_rect(Rect::new(x, y, bar_width, height)).ok();
    }

    canvas.set_draw_color(Color::RGB(200, 200, 200));
    canvas.draw_rect(Rect::new(x, y, width, height)).ok();
}
#[test]
fn test_collision_detection() {
    use crate::intersection::detect_close_calls;
    let mut vehicles = Vec::new();

    vehicles.push(Vehicle::new(400, 100, 'n', 's', 0));

    vehicles.push(Vehicle::new(400, 500, 's', 'n', 0));

    for _ in 0..100 {
        vehicles[0].y += 5;
        vehicles[1].y -= 5;

        detect_close_calls(&mut vehicles, 60);

        let distance = ((vehicles[0].y - vehicles[1].y) as f32).abs();
        println!("Distance: {}", distance);

        if distance <= 20.0 {
            assert!(vehicles[0].is_in_collision);
            assert!(vehicles[1].is_in_collision);
            println!("Collision detected at distance: {}", distance);
            return;
        }
    }

    panic!("Collision not detected");
}
#[test]
fn test_collision_detection_2() {
    use crate::intersection::detect_close_calls;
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
