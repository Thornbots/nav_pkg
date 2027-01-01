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

//! The ARCC field as rectangles, for tests.

use std::cmp::{Ordering, Reverse};
use std::collections::BinaryHeap;

use crate::leg_planner::{FieldGrid, LegParams, Point};
use crate::planned_route::PlannedParams;
use crate::route_core::RouteParams;

pub const RES: f64 = 0.02;
pub const WIDTH: usize = 624;
pub const HEIGHT: usize = 424;
pub const ORIGIN: Point = Point {
    x: -6.230545,
    y: -4.249455,
};
pub const HOME: Point = Point { x: -5.25, y: -3.0 };
pub const PIPES: Point = Point { x: 0.0, y: -2.4 };

#[derive(Clone, Copy)]
pub struct Rect {
    pub x0: f64,
    pub y0: f64,
    pub x1: f64,
    pub y1: f64,
}

impl Rect {
    pub fn mirrored(self) -> Self {
        Self {
            x0: -self.x1,
            x1: -self.x0,
            ..self
        }
    }
}

/// m each side of both doorways moves in.
#[derive(Clone, Copy, Default)]
pub struct Doorway {
    pub wall: f64,
    pub high_ground: f64,
}

pub fn point(x: f64, y: f64) -> Point {
    Point::new(x, y)
}

/// `from`, `from + step`, ... below `to`, by repeated addition.
pub fn steps(from: f64, to: f64, step: f64) -> impl Iterator<Item = f64> {
    std::iter::successors(Some(from), move |v| Some(v + step)).take_while(move |&v| v < to)
}

pub fn field_shapes(door: Doorway) -> Vec<Rect> {
    let (wall, high_ground) = (door.wall, door.high_ground);
    [
        // perimeter
        [-6.3, -4.3, 6.3, -3.99],
        [-6.3, 3.99, 6.3, 4.3],
        [-6.3, -4.3, -5.99, 4.3],
        [5.99, -4.3, 6.3, 4.3],
        // Central High Ground
        [-2.19, 1.99, 2.19, 4.0],
        // Side High Grounds
        [-4.01, -3.01, -2.99, -0.99 + high_ground],
        [2.99, -3.01, 4.01, -0.99 + high_ground],
        // Limbo Bars
        [-3.57, -4.0, -3.41, -3.01],
        [3.43, -4.0, 3.59, -3.01],
        // side walls
        [-6.0, -0.09 - wall, -3.99, 0.09],
        [3.99, -0.09 - wall, 6.0, 0.09],
        // centre wall
        [-0.09, -1.65, 0.09, 1.37],
        [-0.05, 1.37, 0.05, 2.0],
        // bucket
        [-0.09, -3.09, 0.09, -2.91],
        // Scoring Areas
        [-5.21, 2.73, -4.79, 3.15],
        [4.79, 2.73, 5.21, 3.15],
        // opponent's Resupply Zone
        [4.49, -4.0, 6.0, -1.99],
    ]
    .map(|[x0, y0, x1, y1]| Rect { x0, y0, x1, y1 })
    .to_vec()
}

pub fn make_grid(shapes: &[Rect]) -> FieldGrid {
    let mut blocked = vec![false; WIDTH * HEIGHT];
    for r in shapes {
        for (row, cells) in blocked.chunks_exact_mut(WIDTH).enumerate() {
            let y = ORIGIN.y + RES * row as f64;
            if !(y < r.y1 && y + RES > r.y0) {
                continue;
            }
            for (col, cell) in cells.iter_mut().enumerate() {
                let x = ORIGIN.x + RES * col as f64;
                *cell |= x < r.x1 && x + RES > r.x0;
            }
        }
    }
    FieldGrid::new(RES, ORIGIN, WIDTH, HEIGHT, &blocked).unwrap()
}

pub fn blue_shapes(door: Doorway) -> Vec<Rect> {
    field_shapes(door).into_iter().map(Rect::mirrored).collect()
}

/// Keep equal to config/nav2.yaml.
pub fn leg_params() -> LegParams {
    LegParams {
        half_width: 0.32,
        spin_radius: 0.42,
        leg_margin: 0.04,
        spin_margin: 0.02,
        hold_spin_margin: 0.10,
        comfort_margin: 0.12,
        corner_slack: 0.05,
        corner_cost: 1.0,
        handoff_radius: 0.25,
        goal_search: 0.3,
        start_overlap: 0.10,
    }
}

/// Keep equal to config/nav2.yaml.
pub fn planned_params() -> PlannedParams {
    PlannedParams {
        corner_tolerance: 0.2,
        plan_timeout: 1.0,
        retry_period: 0.3,
        fallback_delay: 1.0,
        pose_timeout: 0.5,
    }
}

/// Keep equal to config/route.yaml.
pub fn match_route() -> RouteParams {
    RouteParams {
        x: vec![-5.25, -5.25, -2.40, 0.00],
        y: vec![-3.00, -0.55, -0.55, -2.40],
        tolerance_m: vec![0.5, 0.05, 0.2, 0.5],
        max_hp: 400.0,
        retreat_hp_ratio: 0.5525,
        advance_hp_ratio: 0.99,
        in_game_stage: 4,
        join_anywhere: false,
    }
}

#[derive(PartialEq)]
struct Entry(f64, usize);

impl Eq for Entry {}

impl Ord for Entry {
    fn cmp(&self, other: &Self) -> Ordering {
        self.0.total_cmp(&other.0).then(self.1.cmp(&other.1))
    }
}

impl PartialOrd for Entry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// A stand-in for Nav2: the cheapest path, clear of walls.
pub fn plan(grid: &FieldGrid, from: Point, to: Point) -> Vec<Point> {
    let index =
        |p: Point| ((p.y - ORIGIN.y) / RES) as usize * WIDTH + ((p.x - ORIGIN.x) / RES) as usize;
    let centre = |i: usize| {
        point(
            ORIGIN.x + RES * ((i % WIDTH) as f64 + 0.5),
            ORIGIN.y + RES * ((i / WIDTH) as f64 + 0.5),
        )
    };
    let mut cost = vec![1e9; WIDTH * HEIGHT];
    let mut parent: Vec<Option<usize>> = vec![None; cost.len()];
    let mut queue = BinaryHeap::new();
    let (start, goal) = (index(from), index(to));
    cost[start] = 0.0;
    queue.push(Reverse(Entry(0.0, start)));
    while let Some(Reverse(Entry(c, i))) = queue.pop() {
        if i == goal {
            let mut path: Vec<Point> = std::iter::successors(Some(goal), |&k| parent[k])
                .map(centre)
                .collect();
            path.reverse();
            return path;
        }
        if c > cost[i] {
            continue;
        }
        for dy in -1..=1 {
            for dx in -1..=1 {
                let (Some(x), Some(y)) = (
                    (i % WIDTH).checked_add_signed(dx),
                    (i / WIDTH).checked_add_signed(dy),
                ) else {
                    continue;
                };
                let j = y * WIDTH + x;
                if x >= WIDTH || y >= HEIGHT || j == i {
                    continue;
                }
                let spare = grid.square(centre(j)) - 0.36;
                let step = RES * (dx as f64).hypot(dy as f64);
                let next = c + step * (1.0 + 5.0 * (-3.0 * spare).exp());
                if spare >= 0.0 && next < cost[j] {
                    cost[j] = next;
                    parent[j] = Some(i);
                    queue.push(Reverse(Entry(next, j)));
                }
            }
        }
    }
    Vec::new()
}
