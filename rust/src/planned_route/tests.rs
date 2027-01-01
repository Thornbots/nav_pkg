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

use super::*;
use crate::field::*;

const IN_GAME: i32 = 4;
const PRE_GAME: i32 = 2;
const TICK: f64 = 0.1;
const SPIN_START: f64 = 0.025; // m, firmware SPIN_START_RADIUS

struct Drive {
    grid: FieldGrid,
    checker: LegPlanner,
    route: PlannedRoute,
    robot: Point,
    stage: i32,
    hp: f64,
    now: f64,
    least: f64,
    least_spin: f64,
    nav2_alive: bool,
    moving: bool,
    pose_alive: bool,
    holds: usize,
    held: Option<Point>,
    requests: Vec<PlanRequest>,
}

fn nominal_grid() -> FieldGrid {
    make_grid(&field_shapes(Doorway::default()))
}

fn planned_route() -> PlannedRoute {
    PlannedRoute::new(match_route(), leg_params(), planned_params()).unwrap()
}

impl Drive {
    fn with(start: Point, grid: FieldGrid, with_map: bool) -> Self {
        let mut route = planned_route();
        if with_map {
            route.set_map(grid.clone()).unwrap();
        }
        Self {
            checker: LegPlanner::new(leg_params(), grid.clone()).unwrap(),
            grid,
            route,
            robot: start,
            stage: IN_GAME,
            hp: 400.0,
            now: 100.0,
            least: 10.0,
            least_spin: 10.0,
            nav2_alive: true,
            moving: true,
            pose_alive: true,
            holds: 0,
            held: None,
            requests: Vec::new(),
        }
    }

    fn new(start: Point) -> Self {
        Self::with(start, nominal_grid(), true)
    }

    fn without_a_map(start: Point) -> Self {
        Self::with(start, nominal_grid(), false)
    }

    fn feed(&mut self) {
        if self.pose_alive {
            self.route.on_pose(self.robot.x, self.robot.y, self.now);
        }
        self.route.on_ref_sys(7, false, self.hp, self.stage);
    }

    fn tick(&mut self) {
        self.feed();
        if let Some(request) = self.route.poll(self.now) {
            self.requests.push(request);
            if self.nav2_alive {
                let path = plan(&self.grid, request.start, request.goal);
                if path.is_empty() {
                    self.route.on_plan_failed(request.id, "no path");
                } else {
                    self.route.on_plan(request.id, &path);
                }
            }
        }
        if let Some(goal) = self.route.goal() {
            self.held = Some(goal);
            let hold = self.route.source() == Source::Hold;
            self.holds += usize::from(hold);
            assert!(
                hold || self.checker.leg_clear(self.robot, goal, 0.0),
                "unsafe goal {goal:?} from {:?}",
                self.robot
            );
        }
        self.now += TICK;
        if let Some(held) = self.held.filter(|_| self.moving) {
            let gap = distance(self.robot, held);
            let step = (2.0 * gap).min(1.7) * TICK;
            if gap > 1e-9 {
                self.robot.x += (held.x - self.robot.x) * step / gap;
                self.robot.y += (held.y - self.robot.y) * step / gap;
            }
            self.least = self.least.min(self.checker.margin(self.robot));
            if distance(self.robot, held) <= SPIN_START {
                let room = self.grid.round(self.robot) - leg_params().spin_radius;
                self.least_spin = self.least_spin.min(room);
            }
        }
    }

    fn ticks(&mut self, count: usize) {
        for _ in 0..count {
            self.tick();
        }
    }

    fn run_for(&mut self, seconds: f64) {
        let end = self.now + seconds;
        while self.now < end {
            self.tick();
        }
    }

    fn drive_for(&mut self, to: Point, seconds: f64) -> bool {
        let end = self.now + seconds;
        while self.now < end {
            self.tick();
            if distance(self.robot, to) < 0.05 {
                return true;
            }
        }
        false
    }

    fn drive_to(&mut self, to: Point) -> bool {
        self.drive_for(to, 30.0)
    }

    #[track_caller]
    fn expect_holds(&mut self, seconds: f64) {
        self.run_for(seconds);
        assert_eq!(self.route.source(), Source::Hold);
        let hold = self.route.goal().unwrap();
        assert!(distance(self.robot, hold) < 0.5);
        assert!(!self.route.problem().is_empty());
        let centre = self.robot;
        for i in 0..600 {
            if !self.moving {
                let angle = 0.1 * f64::from(i);
                self.robot = point(centre.x + 0.1 * angle.sin(), centre.y + 0.1 * angle.cos());
            }
            self.tick();
            assert_eq!(self.route.source(), Source::Hold);
            assert_eq!(self.route.goal(), Some(hold));
        }
        if !self.moving {
            self.robot = centre;
        }
    }

    #[track_caller]
    fn expect_stops_with_room(&mut self) {
        self.run_for(8.0);
        assert!(distance(self.robot, self.held.unwrap()) <= SPIN_START);
        assert!(self.least >= 0.0, "touched while driving");
        assert!(
            self.least_spin >= 0.0,
            "touched while spinning at {:?}",
            self.robot
        );
    }
}

#[test]
fn rejects_bad_parameters() {
    for plan_timeout in [0.0, f64::INFINITY] {
        let params = PlannedParams {
            plan_timeout,
            ..planned_params()
        };
        assert!(PlannedRoute::new(match_route(), leg_params(), params).is_err());
    }
}

#[test]
fn drives_out_retreats_and_heads_out_again_on_one_plan_each() {
    let mut run = Drive::new(HOME);
    assert!(run.drive_to(PIPES));
    assert_eq!(run.route.source(), Source::Plan);
    run.hp = 100.0;
    assert!(run.drive_to(HOME));
    run.hp = 400.0;
    assert!(run.drive_to(PIPES));
    assert_eq!(run.requests.len(), 3);
    assert!(run.least >= 0.0);
    assert_eq!(run.holds, 0);
}

#[test]
fn waits_at_home_before_the_game() {
    let mut run = Drive::new(HOME);
    run.stage = PRE_GAME;
    run.ticks(30);
    assert!(distance(run.robot, HOME) < 0.05);
    run.stage = IN_GAME;
    assert!(run.drive_to(PIPES));
}

#[test]
fn narrow_doorway_is_driven_safely() {
    for (wall, high_ground) in [(0.095, 0.0), (0.0, 0.095), (0.0475, 0.0475)] {
        let grid = make_grid(&field_shapes(Doorway { wall, high_ground }));
        let mut run = Drive::with(HOME, grid, true);
        assert!(run.drive_to(PIPES));
        run.hp = 100.0;
        assert!(run.drive_to(HOME));
        assert!(run.least >= 0.0);
    }
}

#[test]
fn starts_off_the_route_where_the_fixed_route_cannot() {
    for (x, y) in [(-2.4, -3.0), (-5.0, 1.5), (3.0, 1.0), (1.5, -3.0)] {
        let mut run = Drive::new(point(x, y));
        assert!(run.drive_to(PIPES), "{x}, {y}");
        assert!(run.least >= 0.0);
    }
}

#[test]
fn falls_back_to_the_fixed_route_without_nav2_and_returns() {
    let doorway = point(-5.25, -0.55);
    let mut run = Drive::new(HOME);
    run.nav2_alive = false;
    assert!(run.drive_to(doorway));
    assert_eq!(run.route.source(), Source::Fixed);
    assert!(run.drive_to(PIPES));
    run.hp = 100.0;
    assert!(run.drive_to(doorway));
    assert_eq!(run.route.source(), Source::Fixed);
    run.nav2_alive = true;
    assert!(run.drive_to(HOME));
    assert_eq!(run.route.source(), Source::Plan);
    assert!(run.least >= 0.0);
}

#[test]
fn losing_nav2_mid_route_changes_nothing() {
    let mut run = Drive::new(HOME);
    assert!(!run.drive_for(PIPES, 1.5));
    run.nav2_alive = false;
    assert!(run.drive_to(PIPES));
    assert_eq!(run.route.source(), Source::Plan);
}

#[test]
fn without_a_map_it_is_the_fixed_route() {
    let mut run = Drive::without_a_map(HOME);
    let mut fixed = RouteCore::new(match_route()).unwrap();
    for hp in [400.0, 100.0] {
        run.hp = hp;
        for _ in 0..150 {
            fixed.on_pose(run.robot.x, run.robot.y);
            fixed.on_ref_sys(7, false, run.hp, run.stage);
            run.tick();
            let expected = fixed.goal().unwrap();
            assert_eq!(run.route.goal(), Some(point(expected.x, expected.y)));
        }
    }
    assert!(distance(run.robot, HOME) < 0.05);
    assert!(run.requests.is_empty());
}

#[test]
fn holds_off_the_route_without_nav2_and_recovers() {
    let mut run = Drive::new(point(-2.4, -3.0));
    run.nav2_alive = false;
    run.expect_holds(1.2);
    run.nav2_alive = true;
    assert!(run.drive_to(PIPES));
    assert!(run.least >= 0.0);
}

#[test]
fn a_pose_jump_without_nav2_stops_the_robot_and_it_recovers() {
    let mut run = Drive::new(HOME);
    assert!(!run.drive_for(PIPES, 1.5));
    run.nav2_alive = false;
    run.robot = point(-2.4, -3.0);
    run.expect_holds(0.5);
    assert!(distance(run.robot, point(-2.4, -3.0)) < 0.4);
    run.nav2_alive = true;
    assert!(run.drive_to(PIPES));
    assert_eq!(run.route.source(), Source::Plan);
}

#[test]
fn a_retreat_without_nav2_leaves_the_last_goal_soon() {
    let mut farthest: f64 = 0.0;
    let mut held = 0;
    for driven in [0.3, 0.6, 1.0, 1.5, 2.0] {
        let mut run = Drive::new(point(-3.0, 3.0));
        assert!(!run.drive_for(PIPES, driven));
        assert_eq!(run.route.source(), Source::Plan);
        run.nav2_alive = false;
        run.hp = 100.0;
        let (start, ordered) = (run.robot, run.now);
        let (decided, at) = loop {
            let before = (run.now, run.robot);
            run.tick();
            let decided = matches!(run.route.source(), Source::Hold | Source::Fixed);
            if decided || run.now >= ordered + 5.0 {
                break before;
            }
        };
        held += usize::from(run.route.source() == Source::Hold);
        let limit = planned_params().fallback_delay + 2.0 * TICK + 1e-6;
        assert!(decided - ordered <= limit);
        farthest = farthest.max(distance(start, at));
        assert!(run.least >= 0.0);
    }
    assert!(held > 0);
    assert!(farthest < 2.1, "{farthest}");
}

#[test]
fn recovers_from_a_hold_on_the_fixed_route() {
    let mut run = Drive::new(HOME);
    assert!(!run.drive_for(PIPES, 1.5));
    run.nav2_alive = false;
    run.robot = point(-2.4, -3.0);
    run.expect_holds(0.5);
    run.robot = point(-2.4, -0.55);
    assert!(run.drive_to(PIPES));
    assert_eq!(run.route.source(), Source::Fixed);
}

#[test]
fn a_planner_failure_in_the_doorway_stops_with_room_to_spin() {
    let mut held = 0;
    for y in [-0.44, -0.47, -0.61, -0.64] {
        for x in [-4.3, -3.9, -3.5, -3.1] {
            let mut run = Drive::new(point(x, y));
            run.nav2_alive = false;
            run.expect_stops_with_room();
            held += usize::from(run.holds > 0);
        }
    }
    assert!(held >= 4, "{held}");
}

#[test]
fn a_planner_failure_beside_a_wall_stops_with_room_to_spin() {
    for (x, y) in [(-5.65, 1.5), (-4.8, 0.43), (-2.65, -2.0), (2.0, 1.65)] {
        let mut run = Drive::new(point(x, y));
        run.nav2_alive = false;
        run.expect_stops_with_room();
    }
}

#[test]
fn a_retreat_without_nav2_touches_nothing() {
    for start in [HOME, point(-3.0, 3.0), point(-5.65, 1.5)] {
        for driven in steps(0.3, 5.0, 0.2) {
            let mut run = Drive::new(start);
            run.drive_for(PIPES, driven);
            run.nav2_alive = false;
            run.hp = 100.0;
            run.ticks(100);
            assert!(run.least >= 0.0, "{start:?} after {driven}");
            assert!(run.least_spin >= 0.0, "{start:?} after {driven}");
        }
    }
}

#[test]
fn a_pose_lost_in_the_doorway_stops_with_room_to_spin() {
    for door in [0.0, 0.0475] {
        let grid = make_grid(&field_shapes(Doorway {
            wall: door,
            high_ground: door,
        }));
        let mut lost = 0;
        for driven in steps(2.0, 4.5, 0.1) {
            let mut run = Drive::with(HOME, grid.clone(), true);
            assert!(!run.drive_for(PIPES, driven));
            if !(-4.4..=-2.9).contains(&run.robot.x) {
                continue;
            }
            lost += 1;
            run.pose_alive = false;
            run.expect_stops_with_room();
        }
        assert!(lost > 3, "{lost}");
    }
}

#[test]
fn every_hold_on_the_field_has_room_to_spin() {
    let grid = nominal_grid();
    let checker = LegPlanner::new(leg_params(), grid.clone()).unwrap();
    let (mut holds, mut silent) = (0, 0);
    for x in steps(-5.9, 5.9, 0.11) {
        for y in steps(-3.9, 3.9, 0.13) {
            let robot = point(x, y);
            if checker.margin(robot) < 0.0 {
                continue;
            }
            let mut route = planned_route();
            route.set_map(grid.clone()).unwrap();
            route.on_ref_sys(7, false, 400.0, IN_GAME);
            for now in steps(100.0, 101.5, TICK) {
                route.on_pose(x, y, now);
                if let Some(request) = route.poll(now) {
                    route.on_plan_failed(request.id, "no planner");
                }
            }
            if route.source() != Source::Hold {
                silent += usize::from(route.source() == Source::None);
                continue;
            }
            holds += 1;
            let hold = route.goal().unwrap();
            assert!(checker.can_spin(hold), "{robot:?}");
            assert!(checker.leg_clear(robot, hold, 0.0), "{robot:?}");
        }
    }
    assert!(holds > 1000, "{holds}");
    assert!(silent < holds / 100, "no reachable room: {silent}");
}

#[test]
fn holds_at_the_first_goal_only_with_room() {
    let mut run = Drive::new(point(-5.85, -2.5));
    run.nav2_alive = false;
    for _ in 0..50 {
        run.tick();
        let goal = run.route.goal();
        assert!(
            goal.is_none(),
            "a hold inside a wall would start an idle robot spinning"
        );
    }
    assert!(run.route.stuck());
}

#[test]
fn a_hold_prefers_a_clearer_leg_to_a_roomier_point() {
    let planner = LegPlanner::new(leg_params(), nominal_grid()).unwrap();
    for (x, y) in [(-5.53, 3.54), (-5.36, 3.57), (-5.12, 3.54)] {
        let robot = point(x, y);
        let hold = planner.hold_point(robot, None, 0.0).unwrap();
        assert!(planner.can_spin(hold));
        assert!(planner.leg_clear(robot, hold, leg_params().leg_margin));
    }
}

#[test]
fn without_a_map_off_the_route_it_says_why_it_sends_nothing() {
    let mut run = Drive::without_a_map(point(-3.0, 3.0));
    for _ in 0..30 {
        run.tick();
        assert!(run.route.goal().is_none());
        assert!(run.route.stuck());
        assert_eq!(
            run.route.problem(),
            "no planning map, and the robot is not on the fixed route"
        );
    }
}

#[test]
fn a_hold_behind_a_wall_is_chosen_again() {
    let mut run = Drive::new(point(-2.6, 1.7));
    run.nav2_alive = false;
    run.moving = false;
    run.ticks(15);
    assert_eq!(run.route.source(), Source::Hold);
    let before = run.route.goal().unwrap();
    run.robot = point(-2.3, 1.6);
    assert!(
        distance(run.robot, before) < 0.5,
        "near enough to keep the hold"
    );
    assert!(!run.checker.leg_clear(run.robot, before, 0.0));
    run.tick();
    assert_eq!(run.route.source(), Source::Hold);
    let after = run.route.goal().unwrap();
    assert!(run.checker.leg_clear(run.robot, after, 0.0));
}

#[test]
fn without_a_map_a_lost_pose_keeps_the_fixed_goal() {
    let mut run = Drive::without_a_map(HOME);
    assert!(!run.drive_for(PIPES, 1.0));
    let goal = run.route.goal();
    assert!(goal.is_some());
    run.pose_alive = false;
    for _ in 0..20 {
        run.tick();
        assert_eq!(run.route.goal(), goal);
    }
}

#[test]
fn a_hold_follows_a_pose_jump_but_not_drift() {
    let mut run = Drive::new(point(-2.4, -3.0));
    run.nav2_alive = false;
    run.expect_holds(1.2);
    run.robot = point(-2.4, 1.0);
    run.tick();
    assert_eq!(run.route.source(), Source::Hold);
    assert_eq!(run.route.goal().unwrap().y, 1.0);
}

#[test]
fn holds_when_the_pose_stops_and_recovers() {
    let mut run = Drive::new(HOME);
    assert!(!run.drive_for(PIPES, 1.5));
    assert_eq!(run.holds, 0);
    run.pose_alive = false;
    let last = run.robot;
    run.ticks(7);
    assert_eq!(run.route.source(), Source::Hold);
    assert!(distance(run.route.goal().unwrap(), last) < 0.2);
    assert_eq!(run.route.problem(), "the robot's pose stopped arriving");
    run.pose_alive = true;
    assert!(run.drive_to(PIPES));
    assert_eq!(run.route.source(), Source::Plan);
}

#[test]
fn replanning_on_the_move_does_not_hold_unless_the_reply_is_lost() {
    for lost in [false, true] {
        let mut run = Drive::new(HOME);
        assert!(!run.drive_for(PIPES, 1.0));
        run.robot = point(-2.4, -3.0);
        run.nav2_alive = !lost;
        run.tick();
        run.nav2_alive = true;
        assert!(run.drive_to(PIPES));
        assert_eq!(run.holds > 0, lost);
        assert!(run.holds <= 12);
    }
}

#[track_caller]
fn expect_late_reply_ignored(change: impl FnOnce(&mut Drive)) {
    let mut run = Drive::new(HOME);
    run.nav2_alive = false;
    run.moving = false;
    run.tick();
    assert_eq!(run.requests.len(), 1);
    let old = run.requests[0];
    change(&mut run);
    run.tick();
    let before = run.route.goal();
    assert!(!run
        .route
        .on_plan(old.id, &plan(&run.grid, old.start, old.goal)));
    assert!(run.route.legs().is_empty());
    run.route.on_plan_failed(old.id, "late");
    run.now -= TICK;
    run.tick();
    assert_eq!(before.is_some(), run.route.goal().is_some());
    assert_ne!(run.route.problem(), "late");
}

#[test]
fn late_reply_for_an_old_goal_is_ignored() {
    expect_late_reply_ignored(|run| run.hp = 100.0);
}

#[test]
fn late_reply_for_an_old_map_or_team_is_ignored() {
    expect_late_reply_ignored(|run| {
        let blue = make_grid(&blue_shapes(Doorway::default()));
        run.route.set_map(blue).unwrap();
    });
}

#[test]
fn late_reply_for_an_old_game_is_ignored() {
    expect_late_reply_ignored(|run| run.stage = PRE_GAME);
    expect_late_reply_ignored(|run| {
        run.stage = PRE_GAME;
        run.feed();
        run.stage = IN_GAME;
    });
}

#[test]
fn late_reply_after_the_timeout_is_ignored() {
    expect_late_reply_ignored(|run| run.now += 1.0);
}

#[test]
fn reply_is_applied_once() {
    let mut run = Drive::new(HOME);
    run.nav2_alive = false;
    run.moving = false;
    run.tick();
    let request = run.requests[0];
    let path = plan(&run.grid, request.start, request.goal);
    assert!(run.route.on_plan(request.id, &path));
    assert!(!run.route.on_plan(request.id, &path));
}

#[test]
fn pose_jump_replans_or_stops_but_never_crosses_a_wall() {
    let mut run = Drive::new(HOME);
    assert!(!run.drive_for(PIPES, 1.0));
    run.robot = point(-2.4, -3.0);
    assert!(run.drive_to(PIPES));
    assert_eq!(run.requests.len(), 2);

    run.hp = 100.0;
    run.tick();
    run.robot = point(-3.5, -2.0);
    run.moving = false;
    run.expect_holds(0.5);
    assert_eq!(
        run.route.problem(),
        "the robot's pose is inside an obstacle"
    );
    run.robot = point(-2.4, -0.6);
    run.moving = true;
    assert!(run.drive_to(HOME));
}

#[test]
fn leaves_a_wall_its_pose_overlaps() {
    let mut run = Drive::new(point(-5.74, -2.5));
    assert!(run.checker.margin(run.robot) < 0.0);
    assert!(run.drive_to(PIPES));
}

#[test]
fn blocked_destination_moves_or_falls_back_to_nothing() {
    let grid = nominal_grid();
    for (x, y, movable) in [(0.0, -2.55, true), (-3.5, -2.0, false)] {
        let mut route = match_route();
        (route.x[3], route.y[3]) = (x, y);
        let mut planned = PlannedRoute::new(route, leg_params(), planned_params()).unwrap();
        planned.set_map(grid.clone()).unwrap();
        planned.on_ref_sys(7, false, 400.0, IN_GAME);
        planned.on_pose(-2.4, -0.55, 1.0);
        let request = planned.poll(1.0);
        assert_eq!(request.is_some(), movable);
        if let Some(request) = request {
            let path = plan(&grid, request.start, request.goal);
            assert!(planned.on_plan(request.id, &path));
        } else {
            assert_eq!(planned.problem(), "the destination is blocked");
            assert!(planned.goal().is_none());
            planned.on_pose(-2.4, -0.55, 3.0);
            planned.poll(3.0);
            assert_eq!(planned.source(), Source::Hold);
        }
    }
}

#[test]
fn unassigned_and_unknown_inputs_send_nothing() {
    let mut route = planned_route();
    assert!(route.poll(0.0).is_none());
    assert!(route.is_blue().is_none());
    route.on_pose(HOME.x, HOME.y, 0.0);
    route.on_ref_sys(0, true, 0.0, 0);
    assert!(route.poll(0.1).is_none());
    assert!(route.is_blue().is_none());
    assert!(route.goal().is_none());
}
