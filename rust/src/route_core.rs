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

/// Red field coordinates, metres; blue mirrors x.
#[derive(Clone, Debug, Default)]
pub struct RouteParams {
    pub x: Vec<f64>,
    pub y: Vec<f64>,
    pub tolerance_m: Vec<f64>,
    pub max_hp: f64,
    pub retreat_hp_ratio: f64,
    pub advance_hp_ratio: f64,
    pub in_game_stage: i32,
    /// Only for a caller that checks every leg itself.
    pub join_anywhere: bool,
}

impl RouteParams {
    pub fn validate(&self) -> Result<(), &'static str> {
        if self.x.len() < 2
            || self.x.len() != self.y.len()
            || self.x.len() != self.tolerance_m.len()
        {
            return Err("waypoints_x, waypoints_y and tolerances_m must have equal length >= 2");
        }
        let mut values = self.x.iter().chain(&self.y).chain(&self.tolerance_m);
        if !values.all(|v| v.is_finite()) {
            return Err("waypoints and tolerances must be finite");
        }
        if self.tolerance_m.iter().any(|&t| t <= 0.0) {
            return Err("tolerances_m must be > 0");
        }
        if !self.max_hp.is_finite() || self.max_hp <= 0.0 {
            return Err("max_hp must be finite and > 0");
        }
        let (retreat, advance) = (self.retreat_hp_ratio, self.advance_hp_ratio);
        if !(0.0 < retreat && retreat < advance && advance <= 1.0) {
            return Err("need 0 < retreat_hp_ratio < advance_hp_ratio <= 1");
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Goal {
    pub x: f64,
    pub y: f64,
    pub index: usize,
}

pub struct RouteCore {
    p: RouteParams,
    is_blue: Option<bool>,
    pose: Option<(f64, f64)>,
    hp: f64,
    stage: i32,
    joined: bool,
    played: bool,
    target: usize,
    /// +1 outbound, -1 home
    direction: i32,
    rejoin_home: bool,
    restarts: u32,
}

impl RouteCore {
    pub fn new(params: RouteParams) -> Result<Self, &'static str> {
        params.validate()?;
        Ok(Self {
            p: params,
            is_blue: None,
            pose: None,
            hp: 0.0,
            stage: 0,
            joined: false,
            played: false,
            target: 0,
            direction: 1,
            rejoin_home: false,
            restarts: 0,
        })
    }

    pub fn on_ref_sys(&mut self, robot_id: i32, is_blue: bool, hp: f64, game_stage: i32) {
        if robot_id == 0 {
            return;
        }
        self.is_blue.get_or_insert(is_blue);
        self.hp = hp;
        self.stage = game_stage;
        // Not stage 0: a rebooted MCB sends it mid-game.
        if self.stage == self.p.in_game_stage {
            self.played = true;
        } else if self.played && self.before_game() {
            self.played = false;
            self.target = 0;
            self.direction = 1;
            self.restarts += 1;
        }
        self.step();
    }

    pub fn on_pose(&mut self, x: f64, y: f64) {
        self.pose = Some((x, y));
        self.step();
    }

    pub fn rejoin(&mut self, direction: i32) {
        self.joined = false;
        self.target = 0;
        self.direction = direction;
        self.rejoin_home = direction < 0;
        self.step();
        self.rejoin_home = self.rejoin_home && !self.joined;
    }

    pub fn goal(&self) -> Option<Goal> {
        let (blue, _) = self.inputs()?;
        self.joined.then(|| Goal {
            x: self.leg_x(blue, self.target),
            y: self.p.y[self.target],
            index: self.target,
        })
    }

    pub fn direction(&self) -> i32 {
        self.direction
    }

    pub fn off_route(&self) -> bool {
        self.inputs().is_some() && !self.joined
    }

    pub fn is_blue(&self) -> Option<bool> {
        self.is_blue
    }

    pub fn restarts(&self) -> u32 {
        self.restarts
    }

    fn inputs(&self) -> Option<(bool, (f64, f64))> {
        self.is_blue.zip(self.pose)
    }

    fn before_game(&self) -> bool {
        self.stage > 0 && self.stage < self.p.in_game_stage
    }

    fn leg_x(&self, blue: bool, i: usize) -> f64 {
        if blue {
            -self.p.x[i]
        } else {
            self.p.x[i]
        }
    }

    fn arrived(&self, blue: bool, (x, y): (f64, f64), i: usize) -> bool {
        (x - self.leg_x(blue, i)).hypot(y - self.p.y[i]) <= self.p.tolerance_m[i]
    }

    /// Hull of `from`'s tolerance disc and `to`. Do not widen it: the doorway has no room to spare.
    fn on_leg(&self, blue: bool, pose: (f64, f64), from: usize, to: usize) -> bool {
        if self.arrived(blue, pose, from) {
            return true;
        }
        let (to_x, to_y) = (self.leg_x(blue, to), self.p.y[to]);
        let (ax, ay) = (self.leg_x(blue, from) - to_x, self.p.y[from] - to_y);
        let length = ax.hypot(ay);
        let r = self.p.tolerance_m[from];
        if length <= r {
            return false;
        }
        let (px, py) = (pose.0 - to_x, pose.1 - to_y);
        let along = (px * ax + py * ay) / length;
        let across = (px * ay - py * ax).abs() / length;
        let tangent = (length * length - r * r).sqrt();
        along >= 0.0 && along <= tangent * tangent / length && across * tangent <= along * r
    }

    fn join(&mut self, blue: bool, pose: (f64, f64)) -> bool {
        if self.before_game() {
            return true;
        }
        let returning = self.hp <= self.p.retreat_hp_ratio * self.p.max_hp
            || (self.rejoin_home && self.hp <= self.p.advance_hp_ratio * self.p.max_hp);
        let Some(target) = self.join_target(blue, pose, returning) else {
            return false;
        };
        self.target = target;
        self.direction = if returning { -1 } else { 1 };
        self.played = true;
        true
    }

    fn join_target(&self, blue: bool, pose: (f64, f64), returning: bool) -> Option<usize> {
        let last = self.p.x.len() - 1;
        if let Some(i) = (0..=last).find(|&i| self.arrived(blue, pose, i)) {
            return Some(i);
        }
        if self.p.join_anywhere {
            let allowed = returning || self.stage == self.p.in_game_stage;
            return allowed.then_some(if returning { 0 } else { last });
        }
        (0..last).find_map(|i| {
            let out = self.on_leg(blue, pose, i, i + 1);
            let back = self.on_leg(blue, pose, i + 1, i);
            let to_near_end = if returning { back } else { !out };
            (out || back).then_some(if to_near_end { i } else { i + 1 })
        })
    }

    fn step(&mut self) {
        let Some((blue, pose)) = self.inputs() else {
            return;
        };
        if !self.joined {
            self.joined = self.join(blue, pose);
            if !self.joined {
                return;
            }
        }
        let in_game = self.stage == self.p.in_game_stage;
        let last = self.p.x.len() - 1;

        let wanted = if self.hp > self.p.advance_hp_ratio * self.p.max_hp {
            1
        } else if self.hp <= self.p.retreat_hp_ratio * self.p.max_hp {
            -1
        } else {
            self.direction
        };
        if wanted != self.direction && (wanted < 0 || in_game) {
            self.direction = wanted;
            self.target = self.next(last).unwrap_or(self.target);
        }

        if self.direction > 0 && !in_game {
            return;
        }
        if let Some(next) = self.next(last) {
            if self.arrived(blue, pose, self.target) {
                self.target = next;
            }
        }
    }

    fn next(&self, last: usize) -> Option<usize> {
        if self.direction > 0 {
            (self.target < last).then_some(self.target + 1)
        } else {
            self.target.checked_sub(1)
        }
    }
}

#[cfg(test)]
mod tests;
