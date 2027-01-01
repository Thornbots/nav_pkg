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

use crate::leg_planner::{distance, FieldGrid, LegParams, LegPlanner, Point};
use crate::route_core::{RouteCore, RouteParams};

// Past its leg to the hold: braking and pose drift stay inside, a pose jump may not.
const HOLD_REACH: f64 = 0.5; // m

// So the poll after the first without a goal holds: a normal reply has arrived by then.
const HOLD_DELAY: f64 = 0.05; // s

const BRAKING: f64 = 0.6; // m
const TOP_SPEED: f64 = 1.7; // m/s

#[derive(Clone, Debug, Default)]
pub struct PlannedParams {
    pub corner_tolerance: f64, // m
    pub plan_timeout: f64,     // s
    pub retry_period: f64,     // s
    pub fallback_delay: f64,   // s
    pub pose_timeout: f64,     // s
}

impl PlannedParams {
    pub fn validate(&self) -> Result<(), &'static str> {
        let values = [
            self.corner_tolerance,
            self.plan_timeout,
            self.retry_period,
            self.fallback_delay,
            self.pose_timeout,
        ];
        if !values.iter().all(|v| v.is_finite() && *v > 0.0) {
            return Err(
                "corner_tolerance, plan_timeout, retry_period, fallback_delay and pose_timeout \
                 must be > 0",
            );
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug)]
pub struct PlanRequest {
    pub id: u64,
    pub start: Point,
    pub goal: Point,
}

/// `Hold` sends somewhere to stop: with no goal the MCB drives on to its last one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    None,
    Plan,
    LastGoal,
    Fixed,
    Hold,
}

#[derive(Clone, Copy)]
struct Hold {
    at: Point,
    /// m the robot may be from `at` before it is chosen again
    reach: f64,
}

pub struct PlannedRoute {
    p: PlannedParams,
    leg_params: LegParams,
    mission: RouteCore,
    fixed: RouteCore,
    planner: Option<LegPlanner>,

    robot: Point,
    pose_time: f64,
    pose_lost: bool,
    /// The goal the firmware holds.
    sent: Option<Point>,
    target: Option<usize>,
    restarts: u32,

    legs: Vec<Point>,
    leg: usize,
    id: u64,
    planned_goal: Point,
    pending: bool,
    deadline: f64,
    next_request: Option<f64>,
    waiting_since: Option<f64>,
    fallback: bool,
    no_goal_since: Option<f64>,
    hold: Option<Hold>,
    no_hold: bool,

    goal: Option<(Point, Source)>,
    problem: String,
}

fn ends_of(route: &RouteParams) -> Result<RouteParams, &'static str> {
    route.validate()?;
    let ends = |values: &[f64]| vec![values[0], values[values.len() - 1]];
    Ok(RouteParams {
        x: ends(&route.x),
        y: ends(&route.y),
        tolerance_m: ends(&route.tolerance_m),
        join_anywhere: true,
        ..*route
    })
}

impl PlannedRoute {
    pub fn new(
        route: RouteParams,
        legs: LegParams,
        params: PlannedParams,
    ) -> Result<Self, &'static str> {
        params.validate()?;
        legs.validate()?;
        Ok(Self {
            p: params,
            leg_params: legs,
            mission: RouteCore::new(ends_of(&route)?)?,
            fixed: RouteCore::new(route)?,
            planner: None,
            robot: Point::default(),
            pose_time: 0.0,
            pose_lost: false,
            sent: None,
            target: None,
            restarts: 0,
            legs: Vec::new(),
            leg: 0,
            id: 0,
            planned_goal: Point::default(),
            pending: false,
            deadline: 0.0,
            next_request: None,
            waiting_since: None,
            fallback: false,
            no_goal_since: None,
            hold: None,
            no_hold: false,
            goal: None,
            problem: String::new(),
        })
    }

    pub fn set_map(&mut self, grid: FieldGrid) -> Result<(), &'static str> {
        self.planner = Some(LegPlanner::new(self.leg_params.clone(), grid)?);
        self.drop_plan("the planning map changed");
        Ok(())
    }

    pub fn is_blue(&self) -> Option<bool> {
        self.mission.is_blue()
    }

    pub fn goal(&self) -> Option<Point> {
        self.goal.map(|(goal, _)| goal)
    }

    pub fn source(&self) -> Source {
        self.goal.map_or(Source::None, |(_, source)| source)
    }

    pub fn direction(&self) -> i32 {
        self.mission.direction()
    }

    pub fn legs(&self) -> &[Point] {
        &self.legs
    }

    pub fn stuck(&self) -> bool {
        self.goal.is_none() && (self.no_hold || self.mission.off_route())
    }

    pub fn problem(&self) -> &str {
        &self.problem
    }

    pub fn on_ref_sys(&mut self, robot_id: i32, is_blue: bool, hp: f64, game_stage: i32) {
        self.mission.on_ref_sys(robot_id, is_blue, hp, game_stage);
        self.fixed.on_ref_sys(robot_id, is_blue, hp, game_stage);
    }

    /// `now` in s
    pub fn on_pose(&mut self, x: f64, y: f64, now: f64) {
        self.robot = Point::new(x, y);
        self.pose_time = now;
        self.mission.on_pose(x, y);
        self.fixed.on_pose(x, y);
    }

    fn drop_plan(&mut self, why: &str) {
        self.id += 1;
        self.pending = false;
        self.legs.clear();
        self.leg = 0;
        self.next_request = None;
        self.problem = why.into();
    }

    pub fn poll(&mut self, now: f64) -> Option<PlanRequest> {
        self.goal = None;
        self.no_hold = false;
        let Some(target) = self.mission.goal() else {
            if self.mission.off_route() {
                self.problem = "not in a game, and not at either end of the route".into();
            }
            self.hold = None;
            self.no_goal_since = None;
            return None;
        };
        self.pose_lost = now - self.pose_time > self.p.pose_timeout;
        if self.pose_lost {
            self.problem = "the robot's pose stopped arriving".into();
            self.hold_position(now);
            return None;
        }
        if self.target != Some(target.index) || self.restarts != self.mission.restarts() {
            self.target = Some(target.index);
            self.restarts = self.mission.restarts();
            self.drop_plan("the destination changed");
        }
        if self.planner.is_none() {
            self.problem = "no planning map".into();
            self.choose_goal(now);
            return None;
        }
        self.follow_plan();
        if self.pending && now >= self.deadline {
            self.on_plan_failed(self.id, "no reply in time");
        }
        let due = self.next_request.is_none_or(|at| now >= at);
        let mut request = None;
        if self.legs.is_empty() && !self.pending && due {
            self.next_request = Some(now + self.p.retry_period);
            request = self.request(now, Point::new(target.x, target.y));
        }
        self.choose_goal(now);
        request
    }

    fn follow_plan(&mut self) {
        let (Some(planner), Some(&corner)) = (&self.planner, self.legs.get(self.leg)) else {
            return;
        };
        // The grid may round away up to half the margin the legs were planned with.
        let margin = self.leg_params.leg_margin / 2.0;
        let to_corner = distance(self.robot, corner);
        let mut heading = corner;
        if let Some(&next) = self.legs.get(self.leg + 1) {
            if to_corner <= self.p.corner_tolerance {
                if planner.can_switch(self.robot, self.sent, next, margin) {
                    self.leg += 1;
                    heading = next;
                } else if to_corner <= self.leg_params.corner_slack {
                    self.drop_plan("the next leg is blocked from its corner");
                    return;
                }
            }
        }
        if !planner.leg_clear(self.robot, heading, 0.0) {
            self.drop_plan("the leg is blocked from where the robot is");
        }
    }

    fn request(&mut self, now: f64, target: Point) -> Option<PlanRequest> {
        let planner = self.planner.as_ref()?;
        let Some(start) = planner.usable_start(self.robot) else {
            self.problem = "the robot's pose is inside an obstacle".into();
            return None;
        };
        let Some(goal) = planner.usable_goal(target) else {
            self.problem = "the destination is blocked".into();
            return None;
        };
        self.planned_goal = goal;
        self.pending = true;
        self.deadline = now + self.p.plan_timeout;
        self.id += 1;
        Some(PlanRequest {
            id: self.id,
            start,
            goal,
        })
    }

    /// Whether the reply was the one awaited and gave a route.
    pub fn on_plan(&mut self, id: u64, path: &[Point]) -> bool {
        let Some(planner) = self.planner.as_ref().filter(|_| self.awaits(id)) else {
            return false;
        };
        self.legs = planner.legs(self.robot, self.sent, path, self.planned_goal);
        self.leg = 0;
        self.pending = false;
        if self.legs.is_empty() {
            self.problem = "the path has no safe straight legs".into();
            return false;
        }
        self.next_request = None;
        self.problem.clear();
        true
    }

    pub fn on_plan_failed(&mut self, id: u64, why: &str) {
        if !self.awaits(id) {
            return;
        }
        self.pending = false;
        self.id += 1;
        self.problem = why.into();
    }

    fn awaits(&self, id: u64) -> bool {
        self.pending && id == self.id
    }

    fn choose_goal(&mut self, now: f64) {
        self.goal = match self.legs.get(self.leg) {
            Some(&corner) => {
                self.waiting_since = None;
                self.fallback = false;
                Some((corner, Source::Plan))
            }
            None => self.goal_without_plan(now),
        };
        if let Some((goal, _)) = self.goal {
            self.hold = None;
            self.no_goal_since = None;
            self.sent = Some(goal);
        } else {
            self.hold_position(now);
        }
    }

    fn goal_without_plan(&mut self, now: f64) -> Option<(Point, Source)> {
        let since = *self.waiting_since.get_or_insert(now);
        let waited = self.planner.is_none() || now - since >= self.p.fallback_delay;
        if !self.fallback && waited {
            self.fallback = true;
            if self.planner.is_some() {
                self.fixed.rejoin(self.mission.direction());
            }
        }
        let planner = self.planner.as_ref();
        if self.fallback {
            let fixed = self.fixed.goal()?;
            let goal = Point::new(fixed.x, fixed.y);
            return planner
                .is_none_or(|planner| planner.can_switch(self.robot, self.sent, goal, 0.0))
                .then_some((goal, Source::Fixed));
        }
        let sent = self.sent.filter(|_| self.hold.is_none())?;
        planner?
            .leg_clear(self.robot, sent, 0.0)
            .then_some((sent, Source::LastGoal))
    }

    fn hold_position(&mut self, now: f64) {
        let Some(planner) = &self.planner else {
            self.goal = self.sent.map(|sent| (sent, Source::Fixed));
            if self.sent.is_none() {
                self.no_hold = true;
                if !self.pose_lost {
                    self.problem =
                        "no planning map, and the robot is not on the fixed route".into();
                }
            }
            return;
        };
        let since = *self.no_goal_since.get_or_insert(now);
        let delay = if self.pose_lost {
            0.0
        } else if self.sent.is_some() {
            HOLD_DELAY
        } else {
            self.p.fallback_delay
        };
        if self.hold.is_none() && now - since < delay {
            return;
        }
        let robot = self.robot;
        let kept = self
            .hold
            .filter(|hold| distance(robot, hold.at) <= hold.reach);
        let reachable = |hold: &Hold| self.pose_lost || planner.leg_clear(robot, hold.at, 0.0);
        let hold = match kept.filter(reachable) {
            Some(hold) => hold,
            None => {
                let lost = if self.pose_lost {
                    self.p.pose_timeout * TOP_SPEED
                } else {
                    0.0
                };
                match (planner.hold_point(robot, self.sent, BRAKING + lost), kept) {
                    (Some(at), _) => Hold {
                        at,
                        reach: distance(robot, at) + HOLD_REACH,
                    },
                    // The MCB may still have an older process's goal; only re-engaging auto-drive
                    // clears it.
                    (None, _) if self.sent.is_none() => {
                        self.no_hold = true;
                        return;
                    }
                    (None, Some(hold)) => hold,
                    (None, None) => Hold {
                        at: robot,
                        reach: HOLD_REACH,
                    },
                }
            }
        };
        self.hold = Some(hold);
        self.sent = Some(hold.at);
        self.goal = Some((hold.at, Source::Hold));
    }
}

#[cfg(test)]
mod tests;
