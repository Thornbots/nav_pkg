// Copyright 2026 Thornbots
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License

use crate::route_core::Goal;

const CORNERS: [[f64; 2]; 4] = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];

pub struct SquareCore {
    side: f64,
    tolerance: f64,
    first: Option<(f64, f64)>,
    target: usize,
}

impl SquareCore {
    pub fn new(side_m: f64, tolerance_m: f64) -> Result<Self, &'static str> {
        let valid = side_m.is_finite()
            && side_m > 0.0
            && tolerance_m.is_finite()
            && tolerance_m > 0.0
            && tolerance_m < side_m / 2.0;
        if !valid {
            return Err("need square_side_m > 0 and 0 < square_tolerance_m < side / 2");
        }
        Ok(Self {
            side: side_m,
            tolerance: tolerance_m,
            first: None,
            target: 1,
        })
    }

    pub fn on_pose(&mut self, x: f64, y: f64) {
        let first = *self.first.get_or_insert((x, y));
        let goal = self.corner(first);
        if (x - goal.x).hypot(y - goal.y) <= self.tolerance {
            self.target = (self.target + 1) % CORNERS.len();
        }
    }

    pub fn goal(&self) -> Option<Goal> {
        self.first.map(|first| self.corner(first))
    }

    fn corner(&self, (x0, y0): (f64, f64)) -> Goal {
        let [cx, cy] = CORNERS[self.target];
        Goal {
            x: x0 + self.side * cx,
            y: y0 + self.side * cy,
            index: self.target,
        }
    }
}

#[cfg(test)]
mod tests;
