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

// Map reads, not time: a busy machine cannot fail the test.
const MOST_LOOKUPS: usize = 700_000;

fn true_margin(shapes: &[Rect], p: Point, half: f64) -> f64 {
    shapes.iter().fold(10.0, |least: f64, r| {
        let dx = (r.x0 - p.x).max(p.x - r.x1).max(0.0);
        let dy = (r.y0 - p.y).max(p.y - r.y1).max(0.0);
        least.min(dx.max(dy) - half)
    })
}

fn least_true_margin(shapes: &[Rect], a: Point, b: Point, half: f64) -> f64 {
    (0..=1000).fold(10.0, |least: f64, i| {
        least.min(true_margin(
            shapes,
            between(a, b, f64::from(i) / 1000.0),
            half,
        ))
    })
}

fn nominal() -> LegPlanner {
    LegPlanner::new(leg_params(), make_grid(&field_shapes(Doorway::default()))).unwrap()
}

#[test]
fn distances_never_overstate_the_gap() {
    let shapes = field_shapes(Doorway::default());
    let grid = make_grid(&shapes);
    for x in steps(-5.9, 6.0, 0.0931) {
        for y in steps(-3.9, 4.0, 0.0917) {
            let p = point(x, y);
            let truth = true_margin(&shapes, p, 0.0).min(FieldGrid::REACH);
            assert!(grid.square(p) <= truth + 1e-6, "{p:?}");
            assert!(grid.square(p) >= truth - 2.0 * RES, "{p:?}");
            assert!(grid.round(p) >= grid.square(p) - RES, "{p:?}");
        }
    }
}

#[test]
fn off_the_grid_is_blocked() {
    let origin = Point::default();
    let open = FieldGrid::new(0.1, origin, 20, 10, &[false; 200]).unwrap();
    assert_eq!(open.square(point(-0.1, 0.5)), 0.0);
    assert_eq!(open.square(point(f64::NAN, 0.5)), 0.0);
    assert!((open.square(point(1.0, 0.5)) - 0.45).abs() <= 0.06);
    assert!(FieldGrid::new(0.1, origin, 20, 10, &[]).is_err());
}

#[test]
fn rejects_bad_parameters() {
    assert!(leg_params().validate().is_ok());
    let changes: [fn(&mut LegParams); 4] = [
        |p| p.half_width = 0.0,
        |p| p.leg_margin = f64::NAN,
        |p| p.comfort_margin = 0.01,
        |p| p.start_overlap = 0.4,
    ];
    for change in changes {
        let mut p = leg_params();
        change(&mut p);
        assert!(p.validate().is_err(), "{p:?}");
    }
}

#[test]
fn legs_cross_no_wall() {
    let planner = nominal();
    let doorway = point(-5.25, -0.55);
    assert!(!planner.leg_clear(HOME, PIPES, 0.0));
    assert!(!planner.leg_clear(HOME, point(-2.4, -0.55), 0.0));
    assert!(planner.leg_clear(doorway, point(-2.4, -0.55), 0.05));
    assert!(!planner.leg_clear(doorway, point(-2.4, 1.0), 0.0));
}

#[test]
fn an_overlapped_start_may_leave_but_not_go_deeper() {
    let planner = nominal();
    let shallow = point(-5.74, -2.5);
    assert!(planner.margin(shallow) < 0.0);
    assert!(planner.leg_clear(shallow, point(-5.0, -2.5), 0.05));
    assert!(planner.usable_start(shallow).is_some());
    assert!(!planner.leg_clear(shallow, point(-5.74, -1.0), 0.05));
    let deep = point(-5.85, -2.5);
    assert!(!planner.leg_clear(deep, point(-5.0, -2.5), 0.05));
    assert!(planner.usable_start(deep).is_none());
    assert!(planner.usable_start(point(-3.5, -2.0)).is_none());
}

#[test]
fn blocked_goal_moves_to_the_nearest_usable_point() {
    let planner = nominal();
    assert_eq!(planner.usable_goal(PIPES), Some(PIPES));
    let near_bucket = point(0.0, -2.55);
    let moved = planner.usable_goal(near_bucket).unwrap();
    assert!(planner.can_spin(moved));
    assert!(distance(moved, near_bucket) < 0.3);
    assert!(planner.usable_goal(point(-3.5, -2.0)).is_none());
}

#[test]
fn switch_checks_the_centreline_the_firmware_may_follow() {
    let planner = nominal();
    let (robot, previous) = (point(-3.60, -0.55), point(-3.80, -0.55));
    let north = point(-3.60, 0.6);
    assert!(planner.can_switch(robot, None, north, 0.0));
    assert!(!planner.can_switch(robot, Some(previous), north, 0.0));
}

fn check(shapes: &[Rect], planner: &LegPlanner, from: Point, to: Point) -> bool {
    let Some(start) = planner.usable_start(from) else {
        return false;
    };
    let legs = planner.legs(from, None, &plan(&planner.grid, start, to), to);
    let mut last = from;
    for &leg in &legs {
        let margin = least_true_margin(shapes, last, leg, 0.32);
        assert!(margin >= 0.0, "{from:?} to {to:?}");
        assert!(planner.can_spin(leg));
        last = leg;
    }
    assert!(legs.is_empty() || last == to);
    !legs.is_empty()
}

fn failures_everywhere(wall: f64, high_ground: f64) -> usize {
    let door = Doorway { wall, high_ground };
    let (mut starts, mut failed) = (0, 0);
    for blue in [false, true] {
        let shapes = if blue {
            blue_shapes(door)
        } else {
            field_shapes(door)
        };
        let planner = LegPlanner::new(leg_params(), make_grid(&shapes)).unwrap();
        let home = point(if blue { -HOME.x } else { HOME.x }, HOME.y);
        assert!(check(&shapes, &planner, home, PIPES), "blue: {blue}");
        assert!(check(&shapes, &planner, PIPES, home), "blue: {blue}");
        for x in steps(-5.8, 5.9, 0.9) {
            for y in steps(-3.7, 3.8, 0.7) {
                if planner.margin(point(x, y)) < 0.05 {
                    continue;
                }
                for to in [home, PIPES] {
                    starts += 1;
                    failed += usize::from(!check(&shapes, &planner, point(x, y), to));
                }
            }
        }
    }
    assert!(starts > 200, "{starts}");
    failed
}

#[test]
fn nominal_field() {
    assert_eq!(failures_everywhere(0.0, 0.0), 0);
}

// A few starts beside the wall's end have no legs; the fallback covers them.
#[test]
fn narrow_doorway_wall_moved() {
    assert!(failures_everywhere(0.095, 0.0) <= 2);
}

#[test]
fn narrow_doorway_high_ground_moved() {
    assert!(failures_everywhere(0.0, 0.095) <= 2);
}

#[test]
fn narrow_doorway_both_moved() {
    assert!(failures_everywhere(0.0475, 0.0475) <= 2);
}

#[test]
fn impassable_doorway_gives_no_legs() {
    let door = Doorway {
        wall: 0.3,
        high_ground: 0.0,
    };
    let planner = LegPlanner::new(leg_params(), make_grid(&field_shapes(door))).unwrap();
    let path: Vec<Point> = steps(-5.25, -2.4, RES).map(|x| point(x, -0.65)).collect();
    let legs = planner.legs(point(-5.25, -0.8), None, &path, point(-2.0, -0.65));
    assert!(legs.is_empty());
    assert!(planner.legs(HOME, None, &[], PIPES).is_empty());
}

#[test]
fn real_nav2_paths_give_the_same_legs_for_little_work() {
    let lines: Vec<&str> = include_str!("../../../test/data/nav2_paths.txt")
        .lines()
        .collect();
    let cases = lines.chunks_exact(3);
    assert_eq!(cases.len(), 6);
    for case in cases {
        let name = case[0];
        let door = Doorway::default();
        let shapes = if name.starts_with("blue") {
            blue_shapes(door)
        } else {
            field_shapes(door)
        };
        let planner = LegPlanner::new(leg_params(), make_grid(&shapes)).unwrap();
        // mm, each relative to the one before
        let steps: Vec<i32> = case[1]
            .split_whitespace()
            .map(|v| v.parse().unwrap())
            .collect();
        let (mut x, mut y) = (0, 0);
        let path: Vec<Point> = steps
            .chunks_exact(2)
            .map(|step| {
                x += step[0];
                y += step[1];
                point(f64::from(x) / 1000.0, f64::from(y) / 1000.0)
            })
            .collect();
        assert!(path.len() > 100, "{name}");
        let corners: Vec<f64> = case[2]
            .split_whitespace()
            .map(|v| v.parse().unwrap())
            .collect();
        let expected: Vec<Point> = corners.chunks_exact(2).map(|c| point(c[0], c[1])).collect();
        let goal = *expected.last().unwrap();
        let legs = planner.legs(path[0], Some(path[0]), &path, goal);
        assert_eq!(legs.len(), expected.len(), "{name}");
        for (leg, expected) in legs.iter().zip(&expected) {
            assert!(distance(*leg, *expected) < 1e-3, "{name}: {leg:?}");
        }
        assert!(planner.lookups() < MOST_LOOKUPS, "{name}");
    }
}
