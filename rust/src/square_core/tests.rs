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

fn core(side_m: f64, tolerance_m: f64) -> SquareCore {
    SquareCore::new(side_m, tolerance_m).unwrap()
}

#[track_caller]
fn expect_goal(core: &SquareCore, x: f64, y: f64, index: usize) {
    let goal = core.goal().unwrap();
    assert!((goal.x - x).abs() <= 1e-9, "{goal:?}");
    assert!((goal.y - y).abs() <= 1e-9, "{goal:?}");
    assert_eq!(goal.index, index);
}

#[test]
fn no_goal_before_the_first_pose() {
    assert!(core(1.0, 0.2).goal().is_none());
}

#[test]
fn loops_plus_x_then_plus_y_from_the_first_pose() {
    let mut core = core(1.0, 0.2);
    core.on_pose(2.0, -3.0);
    expect_goal(&core, 3.0, -3.0, 1);
    core.on_pose(2.5, -3.0);
    expect_goal(&core, 3.0, -3.0, 1);
    core.on_pose(2.9, -3.0);
    expect_goal(&core, 3.0, -2.0, 2);
    core.on_pose(3.0, -2.1);
    expect_goal(&core, 2.0, -2.0, 3);
    core.on_pose(2.1, -2.0);
    expect_goal(&core, 2.0, -3.0, 0);
    core.on_pose(2.0, -2.9);
    expect_goal(&core, 3.0, -3.0, 1);
}

#[test]
fn later_poses_never_move_the_anchor() {
    let mut core = core(1.0, 0.2);
    core.on_pose(0.0, 0.0);
    core.on_pose(5.0, 5.0);
    expect_goal(&core, 1.0, 0.0, 1);
}

#[test]
fn tolerance_is_inclusive_and_side_scales() {
    let mut core = core(2.0, 0.25);
    core.on_pose(0.0, 0.0);
    core.on_pose(1.75, 0.0);
    expect_goal(&core, 2.0, 2.0, 2);
}

#[test]
fn rejects_bad_parameters() {
    for (side, tolerance) in [
        (0.0, 0.1),
        (-1.0, 0.1),
        (f64::NAN, 0.1),
        (1.0, 0.0),
        (1.0, 0.5),
        (1.0, f64::NAN),
    ] {
        assert!(
            SquareCore::new(side, tolerance).is_err(),
            "{side} {tolerance}"
        );
    }
    assert!(SquareCore::new(1.0, 0.2).is_ok());
}
