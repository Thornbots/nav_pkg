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
use crate::field::{match_route, steps};

const IN_GAME: i32 = 4;
const PRE_GAME: i32 = 2;
const END_GAME: i32 = 5;
const ID: i32 = 7;
const FULL: f64 = 400.0;
const BAND: f64 = 280.0; // between retreat (221) and advance (396)
const LOW: f64 = 200.0;
const DOORWAY_Y: f64 = -0.55;

fn core() -> RouteCore {
    RouteCore::new(match_route()).unwrap()
}

fn feed_as(core: &mut RouteCore, x: f64, y: f64, hp: f64, stage: i32, blue: bool) {
    core.on_pose(x, y);
    core.on_ref_sys(ID, blue, hp, stage);
}

fn feed(core: &mut RouteCore, x: f64, y: f64, hp: f64, stage: i32) {
    feed_as(core, x, y, hp, stage, false);
}

fn index_of(core: &RouteCore) -> usize {
    core.goal().unwrap().index
}

fn goal_x(core: &RouteCore) -> f64 {
    core.goal().unwrap().x
}

fn drive_out_to(core: &mut RouteCore, index: usize) {
    let p = match_route();
    for i in 0..=index {
        feed(core, p.x[i], p.y[i], FULL, IN_GAME);
    }
}

#[test]
fn no_goal_until_both_inputs_arrive() {
    let mut referee_first = core();
    assert!(referee_first.goal().is_none());
    referee_first.on_ref_sys(ID, false, FULL, IN_GAME);
    assert!(referee_first.goal().is_none());

    let mut pose_first = core();
    pose_first.on_pose(-5.25, -3.0);
    assert!(pose_first.goal().is_none());
    pose_first.on_ref_sys(ID, false, FULL, IN_GAME);
    assert!(pose_first.goal().is_some());
}

#[test]
fn unassigned_packet_does_not_start_the_route() {
    let mut core = core();
    core.on_pose(5.25, -3.0);
    core.on_ref_sys(0, false, 0.0, 0);
    assert!(core.goal().is_none());
    core.on_ref_sys(ID, true, FULL, IN_GAME);
    assert_eq!(goal_x(&core), 5.25);
}

#[test]
fn unassigned_packet_keeps_team_hp_and_stage() {
    let mut core = core();
    feed_as(&mut core, 5.25, -3.0, FULL, IN_GAME, true);
    core.on_ref_sys(0, false, 0.0, 0);
    assert_eq!(goal_x(&core), 5.25);
    assert_eq!(core.direction(), 1);
    core.on_pose(5.25, DOORWAY_Y);
    assert_eq!(index_of(&core), 2);
}

#[test]
fn first_assigned_team_is_held() {
    let mut core = core();
    feed_as(&mut core, 5.25, -3.0, FULL, IN_GAME, true);
    drive_out_to(&mut core, 0);
    assert_eq!(goal_x(&core), 5.25);
}

#[test]
fn starts_at_home_outbound() {
    let mut core = core();
    feed(&mut core, 0.0, 0.0, FULL, PRE_GAME);
    let goal = core.goal().unwrap();
    assert_eq!((goal.index, goal.x, goal.y), (0, -5.25, -3.0));
    assert_eq!(core.direction(), 1);
}

#[test]
fn red_outbound_uses_per_waypoint_tolerances() {
    let mut core = core();
    for (x, y, index) in [
        (-4.80, -3.0, 1),
        (-5.25, DOORWAY_Y - 0.06, 1),
        (-5.25, DOORWAY_Y - 0.04, 2),
        (-2.40 + 0.21, DOORWAY_Y, 2),
        (-2.40 + 0.19, DOORWAY_Y, 3),
    ] {
        feed(&mut core, x, y, FULL, IN_GAME);
        assert_eq!(index_of(&core), index, "{x} {y}");
    }
    let goal = core.goal().unwrap();
    assert_eq!((goal.x, goal.y), (0.0, -2.4));
}

#[test]
fn advances_one_step_per_update() {
    let mut core = core();
    feed(&mut core, -5.25, -3.0, FULL, IN_GAME);
    assert_eq!(index_of(&core), 1);
}

#[test]
fn blue_mirrors_x() {
    let mut core = core();
    feed_as(&mut core, 5.25, -3.0, FULL, IN_GAME, true);
    assert_eq!(index_of(&core), 1);
    assert_eq!(goal_x(&core), 5.25);
    assert_eq!(core.goal().unwrap().y, DOORWAY_Y);
    feed_as(&mut core, 5.25, DOORWAY_Y, FULL, IN_GAME, true);
    feed_as(&mut core, 2.40, DOORWAY_Y, FULL, IN_GAME, true);
    assert_eq!(index_of(&core), 3);
    assert_eq!(goal_x(&core), 0.0);

    let mut red_pose = self::core();
    feed_as(&mut red_pose, -5.25, -3.0, FULL, IN_GAME, true);
    assert!(red_pose.off_route());
    assert!(red_pose.goal().is_none());
}

#[test]
fn holds_at_pipes_point() {
    let mut core = core();
    drive_out_to(&mut core, 3);
    assert_eq!(index_of(&core), 3);
    feed(&mut core, 0.0, -2.4, FULL, IN_GAME);
    feed(&mut core, 0.0, -2.4, FULL, IN_GAME);
    assert_eq!(index_of(&core), 3);
    assert_eq!(core.direction(), 1);
}

#[test]
fn pre_game_holds_outbound_advancing() {
    let mut core = core();
    feed(&mut core, -5.25, -3.0, FULL, PRE_GAME);
    assert_eq!(index_of(&core), 0);
    feed(&mut core, -5.25, -3.0, FULL, IN_GAME);
    assert_eq!(index_of(&core), 1);
}

#[test]
fn returning_home_is_allowed_in_any_stage() {
    let mut core = core();
    drive_out_to(&mut core, 3);
    for (x, y, index) in [(0.0, -2.4, 2), (-2.4, DOORWAY_Y, 1), (-5.25, DOORWAY_Y, 0)] {
        feed(&mut core, x, y, LOW, END_GAME);
        assert_eq!(index_of(&core), index);
    }
}

#[test]
fn heading_out_again_waits_for_the_game() {
    let mut core = core();
    drive_out_to(&mut core, 1);
    feed(&mut core, -5.25, DOORWAY_Y, LOW, IN_GAME);
    feed(&mut core, -5.25, -3.0, LOW, IN_GAME);
    assert_eq!(index_of(&core), 0);
    feed(&mut core, -5.25, -3.0, FULL, END_GAME);
    assert_eq!(index_of(&core), 0);
    assert_eq!(core.direction(), -1);
    feed(&mut core, -5.25, -3.0, FULL, IN_GAME);
    assert_eq!(core.direction(), 1);
    assert_eq!(index_of(&core), 1);
}

#[test]
fn second_game_starts_from_home_through_the_doorway() {
    let mut core = core();
    drive_out_to(&mut core, 3);
    feed(&mut core, 0.0, -2.4, FULL, END_GAME);
    feed(&mut core, -5.25, -3.0, FULL, 0);
    assert_eq!(index_of(&core), 3);
    for stage in [1, 2, 3] {
        feed(&mut core, -5.25, -3.0, FULL, stage);
        assert_eq!(index_of(&core), 0);
        assert_eq!(core.direction(), 1);
    }
    feed(&mut core, -5.25, -3.0, FULL, IN_GAME);
    let goal = core.goal().unwrap();
    assert_eq!((goal.index, goal.x, goal.y), (1, -5.25, DOORWAY_Y));
}

#[test]
fn second_game_resets_a_returning_route() {
    let mut core = core();
    drive_out_to(&mut core, 3);
    feed(&mut core, 0.0, -2.4, LOW, IN_GAME);
    assert_eq!(core.direction(), -1);
    feed(&mut core, -5.25, -3.0, BAND, PRE_GAME);
    assert_eq!(core.direction(), 1);
    assert_eq!(index_of(&core), 0);
}

#[test]
fn second_game_keeps_the_first_team() {
    let mut core = core();
    feed_as(&mut core, 5.25, -3.0, FULL, IN_GAME, true);
    feed_as(&mut core, 5.25, -3.0, FULL, PRE_GAME, false);
    assert_eq!(goal_x(&core), 5.25);
}

#[test]
fn referee_dropout_in_game_keeps_the_route() {
    let mut core = core();
    drive_out_to(&mut core, 1);
    assert_eq!(index_of(&core), 2);
    core.on_ref_sys(0, false, 0.0, PRE_GAME);
    feed(&mut core, -4.0, DOORWAY_Y, FULL, 0);
    assert_eq!(index_of(&core), 2);
    feed(&mut core, -4.0, DOORWAY_Y, FULL, IN_GAME);
    assert_eq!(index_of(&core), 2);
    assert_eq!(core.direction(), 1);
}

#[test]
fn hysteresis_band_keeps_direction() {
    let mut core = core();
    for (hp, direction) in [(BAND, 1), (LOW, -1), (BAND, -1), (390.0, -1), (397.0, 1)] {
        feed(&mut core, -5.25, -3.0, hp, IN_GAME);
        assert_eq!(core.direction(), direction, "{hp}");
    }
}

#[test]
fn retreat_from_pipes_point_retraces_the_path() {
    let mut core = core();
    drive_out_to(&mut core, 3);
    feed(&mut core, 0.0, -2.4, LOW, IN_GAME);
    assert_eq!(core.direction(), -1);
    assert_eq!(index_of(&core), 2);
    assert_eq!(goal_x(&core), -2.40);

    feed(&mut core, -2.40, DOORWAY_Y, LOW, IN_GAME);
    assert_eq!(index_of(&core), 1);
    feed(&mut core, -5.25, DOORWAY_Y, LOW, IN_GAME);
    assert_eq!(index_of(&core), 0);
    assert_eq!(core.goal().unwrap().y, -3.0);

    feed(&mut core, -5.25, -3.0, LOW, IN_GAME);
    assert_eq!(index_of(&core), 0);
}

#[test]
fn retreat_mid_leg_goes_back_to_the_waypoint_just_left() {
    let mut core = core();
    drive_out_to(&mut core, 1);
    assert_eq!(index_of(&core), 2);
    feed(&mut core, -4.0, DOORWAY_Y, LOW, IN_GAME);
    assert_eq!(index_of(&core), 1);
    assert_eq!(core.direction(), -1);

    feed(&mut core, -4.0, DOORWAY_Y, FULL, IN_GAME);
    assert_eq!(core.direction(), 1);
    assert_eq!(index_of(&core), 2);
}

#[test]
fn retreat_before_leaving_home_stays_home() {
    let mut core = core();
    feed(&mut core, -5.25, -3.0, LOW, IN_GAME);
    assert_eq!(index_of(&core), 0);
    assert_eq!(core.direction(), -1);
}

#[test]
fn restarted_mid_game_joins_the_route_where_it_is() {
    for blue in [false, true] {
        for (x, y, hp, target, direction) in [
            (-5.25, -3.0, FULL, 1, 1),
            (-5.25, -1.8, FULL, 1, 1),
            (-4.0, DOORWAY_Y, FULL, 2, 1),
            (-4.0, DOORWAY_Y, LOW, 1, -1),
            (-4.0, DOORWAY_Y, BAND, 2, 1),
            (-3.8, DOORWAY_Y + 0.06, FULL, 1, 1),
            (-2.4, DOORWAY_Y + 0.1, FULL, 3, 1),
            (-2.4, DOORWAY_Y + 0.1, LOW, 1, -1),
            (-1.2, -1.475, FULL, 3, 1),
            (-1.2, -1.475, LOW, 2, -1),
            (0.0, -2.4, FULL, 3, 1),
            (0.0, -2.4, LOW, 2, -1),
        ] {
            let mut core = core();
            feed_as(&mut core, if blue { -x } else { x }, y, hp, IN_GAME, blue);
            assert_eq!(index_of(&core), target, "{x} {y} {hp} {blue}");
            assert_eq!(core.direction(), direction, "{x} {y} {hp} {blue}");
        }
    }
}

#[test]
fn restarted_off_the_route_sends_no_goal_until_on_it() {
    let mut core = core();
    feed(&mut core, -2.4, -3.0, FULL, IN_GAME);
    assert!(core.goal().is_none());
    assert!(core.off_route());
    feed(&mut core, -3.8, DOORWAY_Y + 0.15, FULL, IN_GAME);
    assert!(core.goal().is_none());
    feed(&mut core, -2.4, DOORWAY_Y, FULL, IN_GAME);
    assert!(!core.off_route());
    assert_eq!(index_of(&core), 3);
    feed(&mut core, -2.4, -3.0, FULL, IN_GAME);
    assert_eq!(index_of(&core), 3);
}

#[test]
fn joining_never_leaves_the_route() {
    let p = match_route();
    let inside = |x: f64, y: f64, a: usize, b: usize| {
        (0..=2000).any(|k| {
            let s = f64::from(k) / 2000.0;
            let dx = x - p.x[a] - s * (p.x[b] - p.x[a]);
            let dy = y - p.y[a] - s * (p.y[b] - p.y[a]);
            dx.hypot(dy) <= p.tolerance_m[a] * (1.0 - s) + 2e-3
        })
    };
    let mut joined = 0;
    for x in steps(-6.0, 1.0 + 1e-12, 0.0473) {
        for y in steps(-3.8, 0.4 + 1e-12, 0.0191) {
            for hp in [FULL, LOW] {
                let mut core = core();
                feed(&mut core, x, y, hp, IN_GAME);
                let Some(goal) = core.goal() else {
                    continue;
                };
                joined += 1;
                let to = goal.index;
                let safe = (x - p.x[to]).hypot(y - p.y[to]) <= p.tolerance_m[to]
                    || (to > 0 && inside(x, y, to - 1, to))
                    || (to + 1 < p.x.len() && inside(x, y, to + 1, to));
                assert!(safe, "{x} {y} -> {to}");
            }
        }
    }
    assert!(joined > 500, "{joined}");
}

#[test]
fn restarted_after_the_game_still_starts_the_next_one_at_home() {
    let mut core = core();
    feed(&mut core, 0.0, -2.4, FULL, END_GAME);
    assert_eq!(index_of(&core), 3);
    feed(&mut core, -5.25, -3.0, FULL, 1);
    assert_eq!(index_of(&core), 0);
}

#[test]
fn restarted_off_the_route_starts_the_next_game_at_home() {
    let mut core = core();
    feed(&mut core, -2.4, -3.0, FULL, IN_GAME);
    assert!(core.off_route());
    feed(&mut core, -5.25, -3.0, FULL, PRE_GAME);
    assert_eq!(index_of(&core), 0);
    assert_eq!(core.direction(), 1);
}

#[track_caller]
fn expect_rejected(change: impl FnOnce(&mut RouteParams)) {
    let mut p = match_route();
    change(&mut p);
    assert!(p.validate().is_err(), "{p:?}");
}

#[test]
fn accepts_the_route() {
    assert!(match_route().validate().is_ok());
    assert!(RouteCore::new(match_route()).is_ok());
}

#[test]
fn rejects_bad_arrays() {
    expect_rejected(|p| {
        p.y.pop();
    });
    expect_rejected(|p| p.tolerance_m.push(0.5));
    expect_rejected(|p| (p.x, p.y, p.tolerance_m) = (vec![0.0], vec![0.0], vec![0.5]));
    expect_rejected(|p| (p.x, p.y, p.tolerance_m) = (vec![], vec![], vec![]));
}

#[test]
fn rejects_non_finite_values() {
    expect_rejected(|p| p.x[1] = f64::NAN);
    expect_rejected(|p| p.y[2] = f64::INFINITY);
    expect_rejected(|p| p.tolerance_m[0] = f64::NAN);
    expect_rejected(|p| p.max_hp = f64::INFINITY);
    expect_rejected(|p| p.retreat_hp_ratio = f64::NAN);
    expect_rejected(|p| p.advance_hp_ratio = f64::NAN);
}

#[test]
fn rejects_non_positive_tolerances_and_hp() {
    expect_rejected(|p| p.tolerance_m[1] = 0.0);
    expect_rejected(|p| p.tolerance_m[3] = -0.5);
    expect_rejected(|p| p.max_hp = 0.0);
}

#[test]
fn rejects_bad_hp_ratios() {
    expect_rejected(|p| p.retreat_hp_ratio = 0.0);
    expect_rejected(|p| p.retreat_hp_ratio = 0.99);
    expect_rejected(|p| p.retreat_hp_ratio = 0.995);
    expect_rejected(|p| p.advance_hp_ratio = 1.01);
    let mut p = match_route();
    p.advance_hp_ratio = 1.0;
    assert!(p.validate().is_ok());
}

#[test]
fn constructor_rejects_bad_input() {
    let mut p = match_route();
    p.tolerance_m[0] = 0.0;
    assert!(RouteCore::new(p).is_err());
}
