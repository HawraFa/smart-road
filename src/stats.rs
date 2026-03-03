use crate::intersection::{
    bbox_overlaps_intersection, get_vehicle_bbox,
};
use crate::vehicle::Vehicle;
use sdl2::pixels::Color;
use sdl2::rect::Rect;
use sdl2::render::TextureQuery;
use sdl2::ttf::Sdl2TtfContext;

pub fn show_statistics_window(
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

        let all_vehicles: Vec<&Vehicle> =
            passed_vehicles.iter().chain(active_vehicles.iter()).collect();

        let mut global_max: Option<i32> = None;
        let mut global_min: Option<i32> = None;

        for v in &all_vehicles {
            if v.velocity_history.is_empty() {
                continue;
            }
            let v_max = *v.velocity_history.iter().max().unwrap();
            let v_min = *v.velocity_history.iter().min().unwrap();

            global_max = Some(global_max.map_or(v_max, |cur: i32| cur.max(v_max)));
            global_min = Some(global_min.map_or(v_min, |cur: i32| cur.min(v_min)));
        }

        let max_velocity = global_max.unwrap_or(0);
        let min_velocity = global_min.unwrap_or(0);

        let times: Vec<f64> = passed_vehicles
            .iter()
            .filter_map(|v| v.crossing_duration.map(|d| d.as_secs_f64()))
            .collect();
        let max_time = times.iter().cloned().reduce(f64::max).unwrap_or(0.0);
        let min_time = times.iter().cloned().reduce(f64::min).unwrap_or(0.0);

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

fn are_bidirectional(dir1: char, dir2: char) -> bool {
    matches!(
        (dir1, dir2),
        ('n', 's') | ('s', 'n') | ('e', 'w') | ('w', 'e')
    )
}

fn is_vertical_direction(dir: char) -> bool {
    matches!(dir, 'n' | 's')
}

fn is_horizontal_direction(dir: char) -> bool {
    matches!(dir, 'e' | 'w')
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

    let mut close_call_pairs: std::collections::HashSet<(u32, u32)> =
        std::collections::HashSet::new();
    let mut new_close_calls: std::collections::HashSet<(u32, u32)> =
        std::collections::HashSet::new();

    for i in 0..vehicles.len() {
        for j in (i + 1)..vehicles.len() {
            let v1 = &vehicles[i];
            let v2 = &vehicles[j];

            let bbox1 = get_vehicle_bbox(v1);
            let bbox2 = get_vehicle_bbox(v2);

            if !bbox_overlaps_intersection(&bbox1) || !bbox_overlaps_intersection(&bbox2) {
                continue;
            }

            let is_v1_stopped = v1.velocity == 0;
            let is_v2_stopped = v2.velocity == 0;
            let is_v1_moving = v1.velocity > 0;
            let is_v2_moving = v2.velocity > 0;

            if !((is_v1_stopped && is_v2_moving) || (is_v2_stopped && is_v1_moving)) {
                continue;
            }

            let (stopped, moving) = if is_v1_stopped { (v1, v2) } else { (v2, v1) };

            let stopped_move_dir = stopped.get_current_movement_direction();
            let moving_move_dir = moving.get_current_movement_direction();

            if are_bidirectional(stopped_move_dir, moving_move_dir) {
                continue;
            }

            if stopped_move_dir == moving_move_dir {
                continue;
            }

            if !is_vertical_direction(stopped_move_dir) {
                continue;
            }
            if !is_horizontal_direction(moving_move_dir) {
                continue;
            }

            let overlap_pct = bbox1.overlap_percentage(&bbox2);
            let dx = (stopped.x - moving.x) as f32;
            let dy = (stopped.y - moving.y) as f32;
            let distance = (dx * dx + dy * dy).sqrt();

            let is_overlap_violation = overlap_pct > 15.0;
            let is_distance_violation = distance < safety_distance as f32;

            if is_overlap_violation || is_distance_violation {
                let pair = if v1.id < v2.id {
                    (v1.id, v2.id)
                } else {
                    (v2.id, v1.id)
                };
                close_call_pairs.insert(pair);

                if !previous_pairs.contains(&pair) {
                    new_close_calls.insert(pair);
                }
            }
        }
    }

    for (i, j) in close_call_pairs.iter() {
        let idx_i = vehicles.iter().position(|v| v.id == *i);
        let idx_j = vehicles.iter().position(|v| v.id == *j);

        if let (Some(idx_i), Some(idx_j)) = (idx_i, idx_j) {
            vehicles[idx_i].is_in_collision = true;
            vehicles[idx_j].is_in_collision = true;

            vehicles[idx_i].close_call_partners.insert(*j);
            vehicles[idx_j].close_call_partners.insert(*i);
        }
    }

    for (i, j) in new_close_calls.iter() {
        let idx_i = vehicles.iter().position(|v| v.id == *i);
        let idx_j = vehicles.iter().position(|v| v.id == *j);

        if let (Some(idx_i), Some(idx_j)) = (idx_i, idx_j) {
            vehicles[idx_i].close_call_count += 1;
            vehicles[idx_j].close_call_count += 1;
        }
    }
}
