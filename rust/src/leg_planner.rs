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

use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::f64::consts::PI;
#[cfg(test)]
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};

const PATH_STEP: f64 = 0.10; // m
const GAP_REACH: f64 = 0.2; // m
const GAP_SEARCH: f64 = 2.0; // m
const GAP_TILT: f64 = 0.0175; // rad
const GAP_TILTS: i32 = 4;
const GAP_CORNER_SPACING: f64 = 0.10; // m; smaller plans too slowly, see README
const NARROW_WEIGHT: f64 = 20.0; // m of driving per m short of comfort_margin
const SLACK_POINTS: usize = 8;
const HOLD_REACH: f64 = 3.0; // m; every pose on the field has spin room within 2.6
const HOLD_ROOM_REACH: f64 = 1.5; // m, driven at most for hold_spin_margin
const COAST_STEP: f64 = 0.10; // m

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Point {
    pub x: f64,
    pub y: f64,
}

impl Point {
    pub fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }
}

pub fn distance(a: Point, b: Point) -> f64 {
    (a.x - b.x).hypot(a.y - b.y)
}

fn between(a: Point, b: Point, t: f64) -> Point {
    Point::new(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y))
}

/// Off the grid is blocked.
#[derive(Clone, Debug)]
pub struct FieldGrid {
    resolution: f64,
    origin: Point,
    width: usize,
    height: usize,
    square: Vec<f32>,
    round: Vec<f32>,
}

struct Cell {
    index: usize,
    /// m from the cell's centre
    dx: f64,
    dy: f64,
}

impl FieldGrid {
    /// m
    pub const REACH: f64 = 1.0;

    /// `blocked` is row-major from `origin`, the lowest corner.
    pub fn new(
        resolution: f64,
        origin: Point,
        width: usize,
        height: usize,
        blocked: &[bool],
    ) -> Result<Self, &'static str> {
        let valid = resolution > 0.0
            && resolution.is_finite()
            && origin.x.is_finite()
            && origin.y.is_finite()
            && width > 0
            && height > 0
            && blocked.len() == width * height;
        if !valid {
            return Err("invalid planning grid");
        }
        let reach = (Self::REACH / resolution).ceil() as usize + 1;
        let edge = |cells: usize| match cells {
            0 => 0.0,
            _ => ((cells as f64 - 0.5) * resolution) as f32,
        };
        let mut across = vec![0f32; blocked.len()];
        for (across, blocked) in across
            .chunks_exact_mut(width)
            .zip(blocked.chunks_exact(width))
        {
            // The columns beside the grid are blocked.
            let mut cells = 0;
            for (across, &blocked) in across.iter_mut().zip(blocked) {
                cells = if blocked { 0 } else { cells + 1 };
                *across = edge(cells.min(reach));
            }
            cells = 0;
            for (across, &blocked) in across.iter_mut().zip(blocked).rev() {
                cells = if blocked { 0 } else { cells + 1 };
                *across = across.min(edge(cells.min(reach)));
            }
        }
        let mut square = vec![Self::REACH as f32; blocked.len()];
        let mut round = square.clone();
        let outside = vec![0f32; width];
        for row in 0..height {
            let here = row * width..(row + 1) * width;
            let (square, round) = (&mut square[here.clone()], &mut round[here]);
            for offset in -(reach as isize)..=reach as isize {
                let up = edge(offset.unsigned_abs());
                let side = match row.checked_add_signed(offset) {
                    Some(other) if other < height => &across[other * width..(other + 1) * width],
                    _ => &outside[..],
                };
                for ((square, round), &side) in square.iter_mut().zip(&mut *round).zip(side) {
                    *square = square.min(up.max(side));
                    *round = round.min(up.hypot(side));
                }
            }
        }
        Ok(Self {
            resolution,
            origin,
            width,
            height,
            square,
            round,
        })
    }

    pub fn resolution(&self) -> f64 {
        self.resolution
    }

    /// m, at most `REACH`, by the larger axis offset.
    pub fn square(&self, p: Point) -> f64 {
        self.cell(p).map_or(0.0, |cell| {
            (f64::from(self.square[cell.index]) - cell.dx.max(cell.dy)).max(0.0)
        })
    }

    /// m, at most `REACH`, in a straight line.
    pub fn round(&self, p: Point) -> f64 {
        self.cell(p).map_or(0.0, |cell| {
            (f64::from(self.round[cell.index]) - cell.dx.hypot(cell.dy)).max(0.0)
        })
    }

    /// Centre of the cell under `p`: distances are exact there.
    pub fn centre(&self, p: Point) -> Point {
        let centre = |p: f64, origin: f64| {
            origin + self.resolution * (((p - origin) / self.resolution).floor() + 0.5)
        };
        Point::new(centre(p.x, self.origin.x), centre(p.y, self.origin.y))
    }

    fn cell(&self, p: Point) -> Option<Cell> {
        let col = (p.x - self.origin.x) / self.resolution;
        let row = (p.y - self.origin.y) / self.resolution;
        let inside =
            col >= 0.0 && row >= 0.0 && col < self.width as f64 && row < self.height as f64;
        inside.then(|| Cell {
            index: row as usize * self.width + col as usize,
            dx: self.resolution * (col - col.floor() - 0.5).abs(),
            dy: self.resolution * (row - row.floor() - 0.5).abs(),
        })
    }
}

/// Metres; config/nav2.yaml says what each one is.
#[derive(Clone, Debug, Default)]
pub struct LegParams {
    pub half_width: f64,
    pub spin_radius: f64,
    pub leg_margin: f64,
    pub spin_margin: f64,
    pub hold_spin_margin: f64,
    pub comfort_margin: f64,
    pub corner_slack: f64,
    pub corner_cost: f64,
    pub handoff_radius: f64,
    pub goal_search: f64,
    pub start_overlap: f64,
}

impl LegParams {
    pub fn validate(&self) -> Result<(), &'static str> {
        let positive = [
            self.half_width,
            self.spin_radius,
            self.handoff_radius,
            self.corner_slack,
        ];
        if !positive.iter().all(|v| v.is_finite() && *v > 0.0) {
            return Err("half_width, spin_radius, handoff_radius and corner_slack must be > 0");
        }
        let not_negative = [
            self.leg_margin,
            self.spin_margin,
            self.hold_spin_margin,
            self.comfort_margin,
            self.corner_cost,
            self.goal_search,
            self.start_overlap,
        ];
        if !not_negative.iter().all(|v| v.is_finite() && *v >= 0.0) {
            return Err("margins, costs and search distances must be >= 0");
        }
        let widest =
            (self.half_width + self.comfort_margin).max(self.spin_radius + self.hold_spin_margin);
        if self.comfort_margin < self.leg_margin
            || self.hold_spin_margin < self.spin_margin
            || self.start_overlap >= self.half_width
            || widest >= FieldGrid::REACH
        {
            return Err(
                "need leg_margin <= comfort_margin, spin_margin <= hold_spin_margin, \
                 start_overlap < half_width, and clearances under 1 m",
            );
        }
        Ok(())
    }
}

pub struct LegPlanner {
    p: LegParams,
    grid: FieldGrid,
    #[cfg(test)]
    lookups: AtomicUsize,
}

impl LegPlanner {
    pub fn new(params: LegParams, grid: FieldGrid) -> Result<Self, &'static str> {
        params.validate()?;
        Ok(Self {
            p: params,
            grid,
            #[cfg(test)]
            lookups: AtomicUsize::new(0),
        })
    }

    /// Negative means contact.
    pub fn margin(&self, p: Point) -> f64 {
        #[cfg(test)]
        self.lookups.fetch_add(1, Relaxed);
        self.grid.square(p) - self.p.half_width
    }

    #[cfg(test)]
    fn lookups(&self) -> usize {
        self.lookups.load(Relaxed)
    }

    fn has_room(&self, p: Point, spin_margin: f64) -> bool {
        self.grid.round(p) >= self.p.spin_radius + spin_margin
            && self.margin(p) >= self.p.leg_margin
    }

    pub fn can_spin(&self, p: Point) -> bool {
        self.has_room(p, self.p.spin_margin)
    }

    pub fn leg_clear(&self, from: Point, to: Point, min_margin: f64) -> bool {
        let mut best = self.margin(from);
        if best < -self.p.start_overlap {
            return false;
        }
        let length = distance(from, to);
        let fine = self.grid.resolution() / 2.0;
        let mut s = 0.0;
        while s < length {
            // Clearance changes by at most the distance moved, so open floor needs few samples.
            let here = self.margin(between(from, to, s / length));
            // While still inside the margin, allow the grid's own rounding and nothing more.
            let floor = if best >= min_margin {
                min_margin
            } else {
                best - self.grid.resolution()
            };
            if here < floor {
                return false;
            }
            best = best.max(here);
            s += fine.max(here - min_margin);
        }
        self.margin(to) >= min_margin
    }

    pub fn can_switch(
        &self,
        robot: Point,
        previous: Option<Point>,
        to: Point,
        min_margin: f64,
    ) -> bool {
        if !self.leg_clear(robot, to, min_margin) {
            return false;
        }
        let Some(previous) = previous else {
            return true;
        };
        let gap = distance(robot, previous);
        if gap > self.p.handoff_radius || distance(previous, to) < 1e-6 {
            return true;
        }
        // The firmware stays inside the triangle robot, previous, to.
        let steps = (gap / self.grid.resolution()).ceil() as i32;
        (1..=steps).all(|i| {
            let from = between(robot, previous, f64::from(i) / f64::from(steps));
            self.leg_clear(from, to, min_margin)
        })
    }

    fn nearest(&self, p: Point, usable: impl Fn(Point) -> bool) -> Option<Point> {
        if usable(p) {
            return Some(p);
        }
        let step = self.grid.resolution();
        let reach = (self.p.goal_search / step) as i32;
        let mut best: Option<(f64, Point)> = None;
        for row in -reach..=reach {
            for col in -reach..=reach {
                let q = Point::new(p.x + f64::from(col) * step, p.y + f64::from(row) * step);
                let d = distance(p, q);
                let nearer = best.is_none_or(|(nearest, _)| d < nearest);
                if d <= self.p.goal_search && nearer && usable(q) {
                    best = Some((d, q));
                }
            }
        }
        best.map(|(_, q)| q)
    }

    pub fn usable_goal(&self, p: Point) -> Option<Point> {
        self.nearest(p, |q| self.can_spin(q))
    }

    pub fn usable_start(&self, robot: Point) -> Option<Point> {
        self.nearest(robot, |q| {
            self.margin(q) >= self.p.leg_margin && self.leg_clear(robot, q, self.p.leg_margin)
        })
    }

    /// Nearest point to stop and spin at. The robot may first coast `coast` m towards `heading`.
    pub fn hold_point(&self, robot: Point, heading: Option<Point>, coast: f64) -> Option<Point> {
        if self.margin(robot) < -self.p.start_overlap {
            return None;
        }
        let mut from = vec![robot];
        if let Some(heading) = heading.filter(|&h| self.leg_clear(robot, h, 0.0)) {
            let length = distance(robot, heading);
            let mut s = COAST_STEP;
            while s < coast.min(length) {
                from.push(between(robot, heading, s / length));
                s += COAST_STEP;
            }
        }
        let middle = self.grid.centre(robot);
        let step = self.grid.resolution();
        let cells = (HOLD_REACH / step) as i32;
        let mut open = Vec::new();
        if self.can_spin(robot) {
            open.push((0.0, robot));
        }
        for row in -cells..=cells {
            for col in -cells..=cells {
                let q = Point::new(
                    middle.x + f64::from(col) * step,
                    middle.y + f64::from(row) * step,
                );
                let d = distance(robot, q);
                if d <= HOLD_REACH && self.can_spin(q) {
                    open.push((d, q));
                }
            }
        }
        open.sort_by(|a, b| a.0.total_cmp(&b.0));
        let near = &open[..open.partition_point(|&(d, _)| d <= HOLD_ROOM_REACH)];
        let reachable = |to: Point, least: f64| from.iter().all(|&p| self.leg_clear(p, to, least));
        [self.p.leg_margin, 0.0].into_iter().find_map(|least| {
            let roomy = near
                .iter()
                .find(|&&(_, q)| self.has_room(q, self.p.hold_spin_margin) && reachable(q, least));
            roomy
                .or_else(|| open.iter().find(|&&(_, q)| reachable(q, least)))
                .map(|&(_, q)| q)
        })
    }

    fn least_margin(&self, from: Point, to: Point, enough: f64, cap: f64) -> f64 {
        let mut least = cap.min(self.margin(from)).min(self.margin(to));
        let length = distance(from, to);
        let mut s = 0.0;
        while s < length && least >= enough {
            let here = self.margin(between(from, to, s / length));
            least = least.min(here);
            s += (self.grid.resolution() / 2.0).max(here - least);
        }
        least
    }

    fn slack_point(&self, corner: Point, i: usize) -> Point {
        let angle = 2.0 * PI * i as f64 / SLACK_POINTS as f64;
        Point::new(
            corner.x + self.p.corner_slack * angle.cos(),
            corner.y + self.p.corner_slack * angle.sin(),
        )
    }

    /// The robot reaches a corner only roughly; what that costs may use half the margin.
    fn slack_margin(&self, from: Point, to: Point, mut least: f64) -> f64 {
        let enough = self.p.leg_margin / 2.0;
        for i in 0..SLACK_POINTS {
            if least < enough {
                break;
            }
            let corner = self.slack_point(from, i);
            least = least.min(self.least_margin(corner, to, enough, self.p.comfort_margin));
        }
        least
    }

    fn cost(&self, from: Point, to: Point, margin: f64) -> f64 {
        distance(from, to)
            + self.p.corner_cost
            + NARROW_WEIGHT * (self.p.comfort_margin - margin).max(0.0)
    }

    /// Corners on one side of the narrowest place on `path`.
    fn gap_corners(&self, path: &[Point], side: f64) -> Vec<Point> {
        let mut least = f64::INFINITY;
        let (mut begin, mut end) = (0, 0);
        for (i, &p) in path.iter().enumerate() {
            let margin = self.margin(p);
            if margin < least - 1e-6 {
                least = margin;
                begin = i;
            }
            if margin <= least + 1e-6 {
                end = i;
            }
        }
        let middle = (begin + end) / 2;
        let centre = path[middle];
        let near = |p: &&Point| distance(**p, centre) < GAP_REACH;
        let back = path[..middle].iter().rev().take_while(near).last();
        let ahead = path[middle + 1..].iter().take_while(near).last();
        let (back, ahead) = (back.unwrap_or(&centre), ahead.unwrap_or(&centre));
        let heading = (ahead.y - back.y).atan2(ahead.x - back.x);
        let mut out = Vec::new();
        for tilt in -GAP_TILTS..=GAP_TILTS {
            let angle = heading + GAP_TILT * f64::from(tilt);
            let mut found = 0;
            let mut s = PATH_STEP;
            while s < GAP_SEARCH && found < 3 {
                let q = Point::new(
                    centre.x + side * s * angle.cos(),
                    centre.y + side * s * angle.sin(),
                );
                if self.margin(q) < 0.0 {
                    break;
                }
                if self.can_spin(q) {
                    out.push(q);
                    found += 1;
                }
                s += if found > 0 { 0.3 } else { PATH_STEP };
            }
        }
        out
    }

    /// Corners to drive straight between, ending at `goal`; empty if there is no safe way.
    pub fn legs(
        &self,
        robot: Point,
        previous: Option<Point>,
        path: &[Point],
        goal: Point,
    ) -> Vec<Point> {
        if !self.can_spin(goal) {
            return Vec::new();
        }
        let mut nodes = vec![robot];
        let mut last = robot;
        for &p in path {
            if distance(p, last) >= PATH_STEP {
                nodes.extend(self.usable_goal(p));
                last = p;
            }
        }
        nodes.push(goal);
        let out = self.shortest(&nodes, previous);
        if !out.is_empty() {
            return out;
        }
        let mut beside: Vec<Point> = Vec::new();
        nodes = vec![robot];
        last = robot;
        for (i, &p) in path.iter().enumerate() {
            if distance(p, last) >= PATH_STEP {
                nodes.extend(self.usable_goal(p));
                last = p;
            }
            if self.can_spin(p) || (i > 0 && !self.can_spin(path[i - 1])) {
                continue;
            }
            let after = path[i + 1..].iter();
            let end = i + after.take_while(|&&p| !self.can_spin(p)).count();
            for side in [-1.0, 1.0] {
                for corner in self.gap_corners(&path[i..=end], side) {
                    let close = |&p: &Point| distance(p, corner) < GAP_CORNER_SPACING;
                    if !beside.iter().any(close) {
                        beside.push(corner);
                        nodes.push(corner);
                    }
                }
            }
        }
        nodes.push(goal);
        self.shortest(&nodes, previous)
    }

    /// Only the most promising leg is checked against the map: checking is nearly all the work.
    fn shortest(&self, nodes: &[Point], previous: Option<Point>) -> Vec<Point> {
        let robot = nodes[0];
        let goal = nodes.len() - 1;
        let here: Vec<f64> = nodes
            .iter()
            .map(|&p| self.p.comfort_margin.min(self.margin(p)))
            .collect();
        let mut around = here.clone();
        for (around, &p) in around.iter_mut().zip(nodes).skip(1) {
            for k in 0..SLACK_POINTS {
                *around = around.min(self.margin(self.slack_point(p, k)));
            }
        }
        let priced = |mut leg: Leg| {
            let (from, to) = (nodes[leg.from], nodes[leg.to]);
            let rest = if leg.to == goal {
                0.0
            } else {
                distance(to, nodes[goal]) + self.p.corner_cost
            };
            leg.least = leg.before + self.cost(from, to, leg.margin) + rest;
            leg
        };
        let mut open = BinaryHeap::new();
        let mut from: Vec<Option<usize>> = vec![None; nodes.len()];
        let push_from = |open: &mut BinaryHeap<Leg>, from: &[Option<usize>], i: usize, before| {
            if i > 0 && around[i] < self.p.leg_margin / 2.0 {
                return;
            }
            for to in i + 1..nodes.len() {
                if from[to].is_none() {
                    open.push(priced(Leg {
                        least: 0.0,
                        before,
                        margin: around[i].min(here[to]),
                        from: i,
                        to,
                        checked: Checked::Ends,
                    }));
                }
            }
        };
        push_from(&mut open, &from, 0, 0.0);
        while from[goal].is_none() {
            let Some(mut leg) = open.pop() else {
                return Vec::new();
            };
            if from[leg.to].is_some() {
                continue;
            }
            let (a, b) = (nodes[leg.from], nodes[leg.to]);
            match leg.checked {
                Checked::All => {
                    from[leg.to] = Some(leg.from);
                    let before = leg.before + self.cost(a, b, leg.margin);
                    push_from(&mut open, &from, leg.to, before);
                }
                _ if leg.from == 0 => {
                    if self.can_switch(robot, previous, b, self.p.leg_margin) {
                        leg.margin =
                            self.least_margin(robot, b, -self.p.half_width, self.p.comfort_margin);
                        leg.checked = Checked::All;
                        open.push(priced(leg));
                    }
                }
                Checked::Ends => {
                    let centre = self.least_margin(a, b, self.p.leg_margin, self.p.comfort_margin);
                    if centre >= self.p.leg_margin {
                        leg.margin = leg.margin.min(centre);
                        leg.checked = Checked::Centreline;
                        open.push(priced(leg));
                    }
                }
                Checked::Centreline => {
                    leg.margin = self.slack_margin(a, b, leg.margin);
                    leg.checked = Checked::All;
                    if leg.margin >= self.p.leg_margin / 2.0 {
                        open.push(priced(leg));
                    }
                }
            }
        }
        let mut out: Vec<Point> = std::iter::successors(Some(goal), |&i| from[i])
            .take_while(|&i| i != 0)
            .map(|i| nodes[i])
            .collect();
        out.reverse();
        out
    }
}

#[derive(Clone, Copy)]
enum Checked {
    Ends,
    Centreline,
    All,
}

struct Leg {
    /// Cost of the whole route if the rest is one clear leg.
    least: f64,
    before: f64,
    margin: f64,
    from: usize,
    to: usize,
    checked: Checked,
}

/// The cheapest leg is the greatest: `BinaryHeap` pops the greatest.
impl Ord for Leg {
    fn cmp(&self, other: &Self) -> Ordering {
        other.least.total_cmp(&self.least)
    }
}

impl PartialOrd for Leg {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl PartialEq for Leg {
    fn eq(&self, other: &Self) -> bool {
        self.cmp(other).is_eq()
    }
}

impl Eq for Leg {}

#[cfg(test)]
mod tests;
