use crate::vehicle::Vehicle;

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

        let overlap_left = self.left.max(other.left);
        let overlap_right = self.right.min(other.right);
        let overlap_top = self.top.max(other.top);
        let overlap_bottom = self.bottom.min(other.bottom);

        let overlap_width = (overlap_right - overlap_left).max(0);
        let overlap_height = (overlap_bottom - overlap_top).max(0);
        let overlap_area = (overlap_width * overlap_height) as f32;

        let self_width = (self.right - self.left) as f32;
        let self_height = (self.bottom - self.top) as f32;
        let self_area = self_width * self_height;

        let other_width = (other.right - other.left) as f32;
        let other_height = (other.bottom - other.top) as f32;
        let other_area = other_width * other_height;

        let smaller_area = self_area.min(other_area);
        if smaller_area == 0.0 {
            return 0.0;
        }
        (overlap_area / smaller_area) * 100.0
    }
}

pub fn get_vehicle_bbox(vehicle: &Vehicle) -> AABB {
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

pub fn bbox_overlaps_intersection(bbox: &AABB) -> bool {
    bbox.right > INTERSECTION_LEFT
        && bbox.left < INTERSECTION_RIGHT
        && bbox.bottom > INTERSECTION_TOP
        && bbox.top < INTERSECTION_BOTTOM
}