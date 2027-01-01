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

use std::path::Path;
use std::sync::{Arc, Weak};
use std::time::{Duration, Instant};

use rclrs::*;
use ros_env::dji_serial_bridge::msg::RefSysStatus;
use ros_env::geometry_msgs::msg::{PointStamped, PoseStamped};
use ros_env::nav2_msgs::action::{
    ComputePathToPose, ComputePathToPose_Goal, ComputePathToPose_Result,
};
use ros_env::nav_msgs::msg::{OccupancyGrid, Odometry};
use ros_env::std_msgs::msg::Header;
use thornbots_nav_nodes::leg_planner::{distance, FieldGrid, LegParams, Point};
use thornbots_nav_nodes::planned_route::{PlanRequest, PlannedParams, PlannedRoute, Source};
use thornbots_nav_nodes::planning_map::PlanningMap;
use thornbots_nav_nodes::route_core::{Goal, RouteCore, RouteParams};
use thornbots_nav_nodes::square_core::SquareCore;
use thornbots_ros::node::{self, Result};

const REMIND: Duration = Duration::from_secs(15);

enum Route {
    Fixed(RouteCore),
    Square(SquareCore),
    Planned(Box<Planning>),
}

struct Planning {
    route: PlannedRoute,
    client: ActionClient<ComputePathToPose>,
    map: Publisher<OccupancyGrid>,
    map_dir: String,
    map_tried: bool,
    last_source: Source,
    last_hold: Option<Point>,
    hold_logged_ns: i64,
}

struct WaypointNav {
    node: Node,
    clock: Clock,
    frame_id: String,
    route: Route,
    last_index: Option<usize>,
    goal: Publisher<PointStamped>,
    none: Option<Publisher<Header>>,
}

impl WaypointNav {
    fn on_ref_sys(&mut self, message: &RefSysStatus) {
        let id = i32::from(message.robot_id);
        let blue = message.is_on_blue_team;
        let hp = f64::from(message.robot_hp);
        let stage = i32::from(message.game_stage);
        match &mut self.route {
            Route::Planned(planning) => {
                planning.route.on_ref_sys(id, blue, hp, stage);
                planning.load_map(&self.node, &self.clock, &self.frame_id);
                return;
            }
            Route::Fixed(core) => core.on_ref_sys(id, blue, hp, stage),
            Route::Square(_) => {}
        }
        self.log_target();
    }

    fn on_odom(&mut self, message: &Odometry) {
        let (x, y) = (message.pose.pose.position.x, message.pose.pose.position.y);
        if message.header.frame_id != self.frame_id || !x.is_finite() || !y.is_finite() {
            return;
        }
        match &mut self.route {
            Route::Planned(planning) => {
                planning.route.on_pose(x, y, seconds(&self.clock));
                return;
            }
            Route::Fixed(core) => core.on_pose(x, y),
            Route::Square(core) => core.on_pose(x, y),
        }
        self.log_target();
    }

    fn log_target(&mut self) {
        let (goal, leg) = match &self.route {
            Route::Fixed(core) => {
                if core.off_route() {
                    log_error!(
                        (&*self.node)
                            .throttle(REMIND)
                            .throttle_clock(ThrottleClock::Clock(&self.clock)),
                        "NO NAV_GOAL: the robot is not on the route, so a waypoint could be \
                         behind a wall. The MCB holds its last goal. Drive onto a leg of the \
                         route to resume"
                    );
                }
                (core.goal(), leg_name(core.direction()))
            }
            Route::Square(core) => (core.goal(), "square"),
            Route::Planned(_) => return,
        };
        let Some(goal) = goal.filter(|goal| self.last_index != Some(goal.index)) else {
            return;
        };
        self.last_index = Some(goal.index);
        log_info!(
            &*self.node,
            "Target {} at ({:.3}, {:.3}), {leg}",
            goal.index,
            goal.x,
            goal.y
        );
    }

    fn publish(&mut self, worker: &Weak<WorkerState<WaypointNav>>) {
        let goal = match &mut self.route {
            Route::Fixed(core) => core.goal().map(point),
            Route::Square(core) => core.goal().map(point),
            Route::Planned(planning) => {
                planning.next_goal(&self.node, &self.clock, &self.frame_id, worker)
            }
        };
        let stamp = node::stamp(self.clock.now().nsec);
        if let Some(goal) = goal {
            let mut message = PointStamped::default();
            message.header.stamp = stamp;
            message.header.frame_id = self.frame_id.clone();
            message.point.x = goal.x;
            message.point.y = goal.y;
            node::publish(&self.node, &self.goal, message);
        } else if let Some(none) = &self.none {
            let message = Header {
                stamp,
                ..Default::default()
            };
            node::publish(&self.node, none, message);
        }
    }

    fn on_plan_failed(&mut self, id: u64, why: &str) {
        if let Route::Planned(planning) = &mut self.route {
            planning.route.on_plan_failed(id, why);
        }
    }

    fn on_result(
        &mut self,
        id: u64,
        sent: Instant,
        status: GoalStatusCode,
        result: &ComputePathToPose_Result,
    ) {
        let Route::Planned(planning) = &mut self.route else {
            return;
        };
        let route = &mut planning.route;
        if status != GoalStatusCode::Succeeded {
            let why = format!("Nav2 error {} {}", result.error_code, result.error_msg);
            route.on_plan_failed(id, &why);
            return;
        }
        let positions = result.path.poses.iter().map(|pose| &pose.pose.position);
        let path: Vec<Point> = positions.map(|p| Point::new(p.x, p.y)).collect();
        if route.on_plan(id, &path) {
            let corners: String = route
                .legs()
                .iter()
                .map(|leg| format!(" ({:.2}, {:.2})", leg.x, leg.y))
                .collect();
            // The simulator's route suite reads this line.
            log_info!(
                &*self.node,
                "Planned in {:.0} ms, {}:{corners}",
                sent.elapsed().as_secs_f64() * 1e3,
                leg_name(route.direction())
            );
        }
    }
}

impl Planning {
    fn load_map(&mut self, node: &Node, clock: &Clock, frame_id: &str) {
        let Some(blue) = self.route.is_blue().filter(|_| !self.map_tried) else {
            return;
        };
        self.map_tried = true;
        let team = if blue { "blue" } else { "red" };
        let file = format!("{}/planning_{team}.yaml", self.map_dir);
        let used = PlanningMap::load(Path::new(&file)).and_then(|map| {
            self.route.set_map(field_grid(&map)?)?;
            Ok(map)
        });
        let map = match used {
            Ok(map) => map,
            Err(why) => {
                log_error!("map_io", "{why}");
                log_error!(
                    &**node,
                    "NAV2 PLANNING OFF: cannot load {file}. Driving the fixed route"
                );
                return;
            }
        };
        let mut message = OccupancyGrid::default();
        message.header.frame_id = frame_id.into();
        message.header.stamp = node::stamp(clock.now().nsec);
        message.info.map_load_time = node::stamp(Clock::system().now().nsec);
        message.info.resolution = map.resolution;
        message.info.width = map.width as u32;
        message.info.height = map.height as u32;
        let [x, y, yaw] = map.origin;
        message.info.origin.position.x = x;
        message.info.origin.position.y = y;
        message.info.origin.orientation.z = (yaw / 2.0).sin();
        message.info.origin.orientation.w = (yaw / 2.0).cos();
        message.data = map.cells;
        node::publish(node, &self.map, message);
        log_info!(&**node, "Planning on {file}");
    }

    fn next_goal(
        &mut self,
        node: &Node,
        clock: &Clock,
        frame_id: &str,
        worker: &Weak<WorkerState<WaypointNav>>,
    ) -> Option<Point> {
        if let Some(request) = self.route.poll(seconds(clock)) {
            self.send(node, frame_id, worker, &request);
        }
        let source = self.route.source();
        let goal = self.route.goal();
        match goal {
            Some(goal) if source == Source::Hold => {
                let moved = self
                    .last_hold
                    .is_none_or(|last| distance(last, goal) > 1e-6);
                let now = clock.now().nsec;
                if moved || now - self.hold_logged_ns >= REMIND.as_nanos() as i64 {
                    self.hold_logged_ns = now;
                    log_error!(
                        &**node,
                        "HOLDING POSITION at ({:.2}, {:.2}), no safe goal: {}",
                        goal.x,
                        goal.y,
                        self.route.problem()
                    );
                }
                self.last_hold = Some(goal);
            }
            Some(_) => self.last_hold = None,
            None => {}
        }
        if source != self.last_source {
            self.last_source = source;
            match source {
                Source::Fixed => log_error!(
                    &**node,
                    "NO NAV2 ROUTE: {}. Driving the fixed route",
                    self.route.problem()
                ),
                Source::Plan => log_info!(&**node, "Driving the Nav2 route"),
                _ => {}
            }
        }
        if self.route.stuck() {
            log_error!(
                (&**node)
                    .throttle(REMIND)
                    .throttle_clock(ThrottleClock::Clock(clock)),
                "NO NAV_GOAL: {}. The MCB holds its last goal",
                self.route.problem()
            );
        }
        goal
    }

    fn send(
        &mut self,
        node: &Node,
        frame_id: &str,
        worker: &Weak<WorkerState<WaypointNav>>,
        request: &PlanRequest,
    ) {
        let id = request.id;
        if !self.client.server_is_available().unwrap_or(false) {
            self.route
                .on_plan_failed(id, "the Nav2 planner is not running");
            return;
        }
        let pose = |p: Point| {
            let mut pose = PoseStamped::default();
            pose.header.frame_id = frame_id.into();
            pose.pose.position.x = p.x;
            pose.pose.position.y = p.y;
            pose.pose.orientation.w = 1.0;
            pose
        };
        let goal = ComputePathToPose_Goal {
            start: pose(request.start),
            goal: pose(request.goal),
            use_start: true,
            ..Default::default()
        };
        // Wall time: Nav2 times itself on the node clock, which is sim time in sim.
        let sent = Instant::now();
        let reply = match self.client.try_request_goal(goal) {
            Ok(reply) => reply,
            Err(error) => {
                self.route.on_plan_failed(id, &error.to_string());
                return;
            }
        };
        let worker = Weak::clone(worker);
        drop(node.commands().run(async move {
            let result = match reply.await {
                Some(accepted) => Some(accepted.result.await),
                None => None,
            };
            let Some(worker) = worker.upgrade() else {
                return;
            };
            drop(worker.run(move |nav| match result {
                Some((status, result)) => nav.on_result(id, sent, status, &result),
                None => nav.on_plan_failed(id, "the Nav2 planner is not active"),
            }));
        }));
    }
}

fn field_grid(map: &PlanningMap) -> std::result::Result<FieldGrid, &'static str> {
    // Unknown is blocked.
    let blocked: Vec<bool> = map.cells.iter().map(|&cell| cell != 0).collect();
    let origin = Point::new(map.origin[0], map.origin[1]);
    FieldGrid::new(
        map.resolution.into(),
        origin,
        map.width,
        map.height,
        &blocked,
    )
}

fn leg_name(direction: i32) -> &'static str {
    if direction > 0 {
        "outbound"
    } else {
        "returning"
    }
}

fn point(goal: Goal) -> Point {
    Point::new(goal.x, goal.y)
}

fn seconds(clock: &Clock) -> f64 {
    clock.now().nsec as f64 / 1e9
}

fn required<T: ParameterVariant + 'static>(node: &Node, name: &str) -> Result<T> {
    let parameter = node
        .declare_parameter::<T>(name)
        .mandatory()
        .map_err(|e| format!("parameter {name}: {e}"))?;
    let value = parameter.get();
    // Dropping the handle undeclares the parameter.
    std::mem::forget(parameter);
    Ok(value)
}

fn route_params(node: &Node) -> Result<RouteParams> {
    let array = |name| required::<Arc<[f64]>>(node, name).map(|values| values.to_vec());
    Ok(RouteParams {
        x: array("waypoints_x")?,
        y: array("waypoints_y")?,
        tolerance_m: array("tolerances_m")?,
        max_hp: required(node, "max_hp")?,
        retreat_hp_ratio: required(node, "retreat_hp_ratio")?,
        advance_hp_ratio: required(node, "advance_hp_ratio")?,
        in_game_stage: required::<i64>(node, "in_game_stage")? as i32,
        join_anywhere: false,
    })
}

fn planning(node: &Node, route: RouteParams) -> Result<Planning> {
    let number = |name| required::<f64>(node, name);
    let legs = LegParams {
        half_width: number("half_width_m")?,
        spin_radius: number("spin_radius_m")?,
        leg_margin: number("leg_margin_m")?,
        spin_margin: number("spin_margin_m")?,
        hold_spin_margin: number("hold_spin_margin_m")?,
        comfort_margin: number("comfort_margin_m")?,
        corner_slack: number("corner_slack_m")?,
        corner_cost: number("corner_cost_m")?,
        handoff_radius: number("handoff_radius_m")?,
        goal_search: number("goal_search_m")?,
        start_overlap: number("start_overlap_m")?,
    };
    let planned = PlannedParams {
        corner_tolerance: number("corner_tolerance_m")?,
        plan_timeout: number("plan_timeout_s")?,
        retry_period: number("retry_period_s")?,
        fallback_delay: number("fallback_delay_s")?,
        pose_timeout: number("pose_timeout_s")?,
    };
    Ok(Planning {
        route: PlannedRoute::new(route, legs, planned)?,
        map_dir: node::string_param(node, "planning_map_dir", "")?,
        map: node.create_publisher("/planning/map".keep_last(1).reliable().transient_local())?,
        client: node.create_action_client("compute_path_to_pose")?,
        map_tried: false,
        last_source: Source::None,
        last_hold: None,
        hold_logged_ns: 0,
    })
}

fn main() -> Result {
    let executor = Context::default_from_env()?.create_basic_executor();
    let node = node::create(&executor, "waypoint_nav")?;

    let mut match_route = None;
    let mut route = match node::string_param(&node, "route", "pipes")?.as_str() {
        "pipes" => {
            let params = route_params(&node)?;
            match_route = Some(params.clone());
            Route::Fixed(RouteCore::new(params)?)
        }
        "square" => Route::Square(SquareCore::new(
            required(&node, "square_side_m")?,
            required(&node, "square_tolerance_m")?,
        )?),
        other => return Err(format!("route must be pipes or square, got {other}").into()),
    };
    let frame_id = node::string_param(&node, "goal_frame", "map")?;
    let rate_hz = node::param(&node, "rate_hz", 10.0)?;
    if !rate_hz.is_finite() || rate_hz <= 0.0 {
        return Err("rate_hz must be finite and > 0".into());
    }
    match node::string_param(&node, "planner", "fixed")?.as_str() {
        "fixed" => {}
        "nav2" => match match_route.filter(|_| frame_id == "map") {
            Some(params) => route = Route::Planned(Box::new(planning(&node, params)?)),
            None => log_error!(
                &*node,
                "NAV2 PLANNING OFF: it needs route:=pipes and goal_frame:=map, the frame of the \
                 planning map. Driving the fixed route"
            ),
        },
        other => return Err(format!("planner must be fixed or nav2, got {other}").into()),
    }
    let odom_topic = node::string_param(&node, "odom_topic", "/mcb/navigation_odom")?;
    let none_topic = node::string_param(&node, "nav_goal_none_topic", "")?;
    let none = match none_topic.as_str() {
        "" => None,
        topic => Some(node.create_publisher(topic.keep_last(10))?),
    };
    let worker = node.create_worker(WaypointNav {
        node: Arc::clone(&node),
        clock: node.get_clock(),
        frame_id,
        route,
        last_index: None,
        goal: node.create_publisher("/dji_serial_bridge/nav_goal".keep_last(10))?,
        none,
    });

    let ref_sys = worker.create_subscription(
        "/dji_serial_bridge/ref_sys".sensor_data_qos(),
        |nav: &mut WaypointNav, message: RefSysStatus| nav.on_ref_sys(&message),
    )?;
    let _odom = worker.create_subscription(
        odom_topic.keep_last(10),
        |nav: &mut WaypointNav, message: Odometry| nav.on_odom(&message),
    )?;
    let _ready = if node::param(&node, "epoch_zero_ready", false)? {
        let ready = node.create_publisher::<Header>(
            "~/epoch_zero_ready"
                .keep_last(1)
                .reliable()
                .transient_local(),
        )?;
        let topic = ref_sys.topic_name();
        Some(worker.create_timer_repeating(
            Duration::from_millis(10),
            move |nav: &mut WaypointNav, timer: &WorkerTimer<WaypointNav>| {
                if nav.node.count_publishers(&topic).unwrap_or(0) > 0 {
                    node::publish(&nav.node, &ready, Header::default());
                    if let Err(error) = timer.cancel() {
                        log_error!(&*nav.node, "cannot stop the ready timer: {error}");
                    }
                }
            },
        )?)
    } else {
        None
    };
    // Node clock, not wall time: lockstep sim paces it.
    let period = Duration::from_nanos((1.0 / rate_hz * 1e9) as u64).node_time();
    let weak = Arc::downgrade(&worker);
    let _publish = worker.create_timer_repeating(period, move |nav: &mut WaypointNav| {
        nav.publish(&weak);
    })?;
    node::spin(executor)
}
