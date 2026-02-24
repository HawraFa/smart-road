use crate::vehicle::Vehicle;
use sdl2::pixels::Color;
use sdl2::rect::Rect;
use sdl2::render::{Canvas, Texture};
use sdl2::ttf::Font;
const CAR_SIZE: i32 = 50;

pub fn render_vehicles(
    canvas: &mut Canvas<sdl2::video::Window>,
    vehicles: &[Vehicle],
    car_up_texture: &Texture,
    car_down_texture: &Texture,
    car_left_texture: &Texture,
    car_right_texture: &Texture,
    is_debug_mode: bool,
) {
    if is_debug_mode {
        render_collision_boxes(canvas, vehicles);
    }
    
    unsafe {
        if crate::DEBUG_MODE {
            render_safety_indicators(canvas, vehicles);
        }
    }

    for vehicle in vehicles {
        let texture = match vehicle.get_current_movement_direction() {
            'n' => car_up_texture,    
            's' => car_down_texture,  
            'e' => car_right_texture, 
            'w' => car_left_texture,  
            _ => car_down_texture,    
        };

        let half = CAR_SIZE / 2;
        let dst = Rect::new(
            vehicle.x - half,
            vehicle.y - half,
            CAR_SIZE as u32,
            CAR_SIZE as u32,
        );
        canvas.copy(texture, None, dst).unwrap();
    }
}

pub fn render_vehicles_with_velocity(
    canvas: &mut Canvas<sdl2::video::Window>,
    vehicles: &[Vehicle],
    car_up_texture: &Texture,
    car_down_texture: &Texture,
    car_left_texture: &Texture,
    car_right_texture: &Texture,
    is_debug_mode: bool,
    font: &sdl2::ttf::Font,
) {
    if is_debug_mode {
        render_collision_boxes_with_velocity(canvas, vehicles, font);
    }
    
    unsafe {
        if crate::DEBUG_MODE {
            render_safety_indicators(canvas, vehicles);
        }
    }

    for vehicle in vehicles {
        let texture = match vehicle.get_current_movement_direction() {
            'n' => car_up_texture,    
            's' => car_down_texture,  
            'e' => car_right_texture, 
            'w' => car_left_texture,  
            _ => car_down_texture,    
        };

        let half = CAR_SIZE / 2;
        let dst = Rect::new(
            vehicle.x - half,
            vehicle.y - half,
            CAR_SIZE as u32,
            CAR_SIZE as u32,
        );
        canvas.copy(texture, None, dst).unwrap();
    }
}

fn render_safety_indicators(
    canvas: &mut sdl2::render::Canvas<sdl2::video::Window>,
    vehicles: &[Vehicle],
) {
    for vehicle in vehicles {
        if vehicle.state == crate::vehicle::VehicleState::Exited {
            continue;
        }

        render_velocity_indicator(canvas, vehicle);
    }
}

fn render_velocity_indicator(
    canvas: &mut sdl2::render::Canvas<sdl2::video::Window>,
    vehicle: &Vehicle,
) {
    use sdl2::pixels::Color;
    use sdl2::rect::Rect;
    let x = vehicle.x - 15;
    let y = vehicle.y - 25;
    let width = 30;
    let height = 6;

    canvas.set_draw_color(Color::RGB(50, 50, 50));
    canvas.fill_rect(Rect::new(x, y, width, height)).ok();

    let (color, bar_width) = match vehicle.velocity {
        0 => (Color::RGB(255, 0, 0), 0),               
        1..=2 => (Color::RGB(255, 165, 0), width / 4), 
        3 => (Color::RGB(255, 255, 0), width / 2),     
        4.. => (Color::RGB(0, 255, 0), width),         
        _ => (Color::RGB(128, 128, 128), 0),           
    };

    if bar_width > 0 {
        canvas.set_draw_color(color);
        canvas.fill_rect(Rect::new(x, y, bar_width, height)).ok();
    }

    canvas.set_draw_color(Color::RGB(255, 255, 255));
    canvas.draw_rect(Rect::new(x, y, width, height)).ok();
}

fn rectangles_overlap(rect1: &Rect, rect2: &Rect) -> bool {
    rect1.right() > rect2.left()
        && rect1.left() < rect2.right()
        && rect1.bottom() > rect2.top()
        && rect1.top() < rect2.bottom()
}

pub fn render_collision_boxes(
    canvas: &mut sdl2::render::Canvas<sdl2::video::Window>,
    vehicles: &[Vehicle],
) {
    // This function is deprecated - use render_collision_boxes_with_velocity instead
}

fn render_collision_boxes_with_velocity(
    canvas: &mut Canvas<sdl2::video::Window>,
    vehicles: &[Vehicle],
    font: &sdl2::ttf::Font,
) {
    use crate::intersection::get_vehicle_bbox;

    const NEAR_PADDING: i32 = 8;

    for i in 0..vehicles.len() {
        let vehicle = &vehicles[i];
        
        if vehicle.state == crate::vehicle::VehicleState::Exited {
            continue;
        }

        let bbox = get_vehicle_bbox(vehicle);
        let bbox_width = (bbox.right - bbox.left) as u32;
        let bbox_height = (bbox.bottom - bbox.top) as u32;

        let mut box_color = Color::RGB(0, 255, 0);
        let mut min_separation = i32::MAX;

        if vehicle.is_in_collision {
            box_color = Color::RGB(255, 0, 0);
            min_separation = 0;
        } else {
            for j in 0..vehicles.len() {
                if i == j {
                    continue;
                }
                
                let other = &vehicles[j];
                if other.state == crate::vehicle::VehicleState::Exited {
                    continue;
                }

                let other_bbox = get_vehicle_bbox(other);
                let separation = bbox.separation(&other_bbox);
                
                if separation < min_separation {
                    min_separation = separation;
                }

                if separation <= NEAR_PADDING && separation > 0 {
                    box_color = Color::RGB(255, 165, 0);
                }
            }
        }

        let scale_height = 4u32;
        let max_distance = 100;
        let scale_ratio = (min_separation.min(max_distance) as f32 / max_distance as f32).min(1.0).max(0.0);
        let scale_filled = (bbox_width as f32 * scale_ratio) as u32;
        
        let scale_x = bbox.left;
        let scale_y = bbox.top;
        
        canvas.set_draw_color(Color::RGB(40, 40, 40));
        canvas.fill_rect(Rect::new(scale_x, scale_y, bbox_width, scale_height)).ok();
        
        let scale_color = if scale_ratio > 0.5 {
            Color::RGB(0, 255, 0)
        } else if scale_ratio > 0.2 {
            Color::RGB(255, 165, 0)
        } else {
            Color::RGB(255, 0, 0)
        };
        canvas.set_draw_color(scale_color);
        if scale_filled > 0 {
            canvas.fill_rect(Rect::new(scale_x, scale_y, scale_filled, scale_height)).ok();
        }

        let bbox_rect = Rect::new(bbox.left, bbox.top + scale_height as i32, bbox_width, bbox_height);
        canvas.set_draw_color(box_color);
        canvas.draw_rect(bbox_rect).ok();

        // Render velocity text above the bounding box using the font parameter
        let vel_text = format!("{}", vehicle.velocity);
        let texture_creator = canvas.texture_creator();
        if let Ok(surface) = font.render(&vel_text).blended(Color::RGB(255, 255, 255)) {
            if let Ok(vel_texture) = texture_creator.create_texture_from_surface(&surface) {
                let query = vel_texture.query();
                let vel_rect = Rect::new(
                    bbox.left + (bbox_width as i32 / 2) - (query.width as i32 / 2),
                    bbox.top - 20,
                    query.width,
                    query.height,
                );
                canvas.copy(&vel_texture, None, vel_rect).ok();
            }
        }
    }
}

pub fn render_intersection(canvas: &mut Canvas<sdl2::video::Window>, font: Option<&Font>) {
    canvas.set_draw_color(Color::RGB(40, 40, 40));
    canvas.clear();

    let road_width = 180;
    let lane_w = road_width / 6;

    canvas.set_draw_color(Color::RGB(60, 60, 60));

    canvas
        .fill_rect(Rect::new(0, 210, 800, road_width))
        .unwrap();

    canvas
        .fill_rect(Rect::new(310, 0, road_width, 600))
        .unwrap();

    let intersection_x = 310;
    let intersection_y  = 210;
    let intersection_size = road_width;
    canvas.set_draw_color(Color::RGB(60, 60, 60));
    canvas
        .fill_rect(Rect::new(
            intersection_x,
            intersection_y,
            intersection_size as u32,
            intersection_size as u32,
        ))
        .unwrap();

    canvas.set_draw_color(Color::RGB(255, 255, 255));

    for i in 1..3 {
        let x_left = 310 +  i * lane_w;
        for y in (0..200).step_by(16) {
            canvas
                .fill_rect(Rect::new(x_left as i32, y, 3, 12))
                .unwrap();
        }
        for y in (400.. 600).step_by(16) {
            canvas
                .fill_rect(Rect::new(x_left as i32, y, 3, 12))
                .unwrap();
        }
        
        let x_right = 310 + 3 * lane_w + i * lane_w;
        for y in (0..200).step_by(16) {
            canvas
                .fill_rect(Rect::new(x_right as i32, y, 3, 12))
                .unwrap();
        }
        for y in (400..600).step_by(16) {
            canvas
                .fill_rect(Rect::new(x_right as i32, y, 3, 12))
                .unwrap();
        }
    }

    for i in 1..3 {
        let y_above = 210 + i * lane_w;
        for x in (500..800).step_by(16) {
            canvas
                .fill_rect(Rect::new(x, y_above as i32, 12, 3))
                .unwrap();
        }
        for x in (0..300).step_by(16) {
            canvas
                .fill_rect(Rect::new(x, y_above as i32, 12, 3))
                .unwrap();
        }
        
        let y_below = 210 + 3 * lane_w + i * lane_w;
         for x in (500..800).step_by(16) {
            canvas
                .fill_rect(Rect::new(x, y_below as i32, 12, 3))
                .unwrap();
        }
        for x in (0..300).step_by(16) {
            canvas
                .fill_rect(Rect::new(x, y_below as i32, 12, 3))
                .unwrap();
        }
    }

    let pavement_color = Color::RGB(100, 100, 100); 
    let pavement_w = 12;

    let x_pavement = 310 + 3 * lane_w - pavement_w / 2;
    canvas.set_draw_color(pavement_color);
    canvas
        .fill_rect(Rect::new(x_pavement as i32, 0, pavement_w as u32,  200))
        .unwrap();

    canvas
        .fill_rect(Rect::new(x_pavement as i32, 400, pavement_w as u32, 200))
        .unwrap();

    let y_pavement = 210 + 3 * lane_w - pavement_w / 2;
    canvas
        .fill_rect(Rect::new(500, y_pavement as i32, 300, pavement_w as u32))
        .unwrap();

    canvas
        .fill_rect(Rect::new(0, y_pavement as i32, 300, pavement_w as u32))
        .unwrap();

    canvas.set_draw_color(Color::RGB(80, 80, 80)); 

    canvas.fill_rect(Rect::new(310, 0, 8, 200)).unwrap(); 
    canvas.fill_rect(Rect::new(482, 0, 8, 200)).unwrap(); 

    canvas.fill_rect(Rect::new(310, 400, 8, 200)).unwrap(); 
    canvas.fill_rect(Rect::new(482, 400, 8, 200)).unwrap(); 

    canvas.fill_rect(Rect::new(0, 210, 300, 8)).unwrap(); 
    canvas.fill_rect(Rect::new(0, 382, 300, 8)).unwrap(); 

    canvas.fill_rect(Rect::new(500, 210, 300, 8)).unwrap(); 
    canvas.fill_rect(Rect::new(500, 382, 300, 8)).unwrap(); 

    let stop_line_thickness = 4 ; 

    canvas.set_draw_color(Color::RGB(255, 255, 255));

    canvas
        .fill_rect(Rect::new(310, 207, road_width, stop_line_thickness))
        .unwrap();

    canvas
        .fill_rect(Rect::new(310, 390, road_width, stop_line_thickness))
        .unwrap();

    canvas
        .fill_rect(Rect::new(307, 210, stop_line_thickness, road_width))
        .unwrap();

    canvas
        .fill_rect(Rect::new(490, 210, stop_line_thickness, road_width))
        .unwrap();

    canvas.set_draw_color(Color::RGB(60, 60, 60)); 

    if let Some(_font) = font {
        
    }
}

pub fn render_intersection_with_landscape(
    canvas: &mut Canvas<sdl2::video::Window>,
    font: Option<&Font>,
    bush_texture: Option<&Texture>,
    _tree_texture: Option<&Texture>,
    city_texture: Option<&Texture>,
    city2_texture: Option<&Texture>,
) {
    render_intersection(canvas, font);

    canvas.set_draw_color(Color::RGB(80, 80, 80));
    canvas.fill_rect(Rect::new(0, 0, 310, 210)).unwrap();
    canvas.fill_rect(Rect::new(490, 0, 310, 210)).unwrap();
    canvas.fill_rect(Rect::new(0, 390, 310, 210)).unwrap();
    canvas.fill_rect(Rect::new(490, 390, 310, 210)).unwrap();

    if let Some(city_tex) = city_texture {
        let _ = canvas.copy(city_tex, None, Rect::new(0, 0, 310, 210));
    }
    
    if let Some(city2_tex) = city2_texture {
        let _ = canvas.copy(city2_tex, None, Rect::new(490, 0, 310, 210));
    }
    
    if let Some(city2_tex) = city2_texture {
        let _ = canvas.copy(city2_tex, None, Rect::new(0, 390, 310, 210));
    }
    
    if let Some(city_tex) = city_texture {
        let _ = canvas.copy(city_tex, None, Rect::new(490, 390, 310, 210));
    }

    let bush_texture = match bush_texture {
        Some(tex) => tex,
        None => return,
    };

    let flower_size = 12;
    let flower_spacing = 18;
    let road_width = 180;
    let lane_w = road_width / 6;
    let pavement_w = 12;

    let x_pavement_center = 310 + 3 * lane_w;
    let y_pavement_center = 210 + 3 * lane_w;

    for y in (10..190).step_by(flower_spacing) {
        let dst = Rect::new(
            x_pavement_center - (flower_size / 2),
            y + (pavement_w / 2) - (flower_size / 2),
            flower_size as u32,
            flower_size as u32,
        );
        let _ = canvas.copy(bush_texture, None, dst);
    }

    for y in (410..590).step_by(flower_spacing) {
        let dst = Rect::new(
            x_pavement_center - (flower_size / 2),
            y + (pavement_w / 2) - (flower_size / 2),
            flower_size as u32,
            flower_size as u32,
        );
        let _ = canvas.copy(bush_texture, None, dst);
    }

    for x in (10..290).step_by(flower_spacing) {
        let dst = Rect::new(
            x + (pavement_w / 2) - (flower_size / 2),
            y_pavement_center - (flower_size / 2),
            flower_size as u32,
            flower_size as u32,
        );
        let _ = canvas.copy(bush_texture, None, dst);
    }

    for x in (510..790).step_by(flower_spacing) {
        let dst = Rect::new(
            x + (pavement_w / 2) - (flower_size / 2),
            y_pavement_center - (flower_size / 2),
            flower_size as u32,
            flower_size as u32,
        );
        let _ = canvas.copy(bush_texture, None, dst);
    }
}

pub fn render_beautiful_landscape(
    canvas: &mut Canvas<sdl2::video::Window>,
    font: Option<&Font>,
    flower_texture: &Texture,
    trees_texture: &Texture,
    city_texture: Option<&Texture>,
    city2_texture: Option<&Texture>,
) {
    render_intersection_with_landscape(canvas, font, Some(flower_texture), Some(trees_texture), city_texture, city2_texture);
}