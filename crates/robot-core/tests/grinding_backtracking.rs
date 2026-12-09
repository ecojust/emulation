use emulation_core::configuration::get_configuration;
use emulation_core::grinding::*;
use emulation_core::grinding_collision::GrindingCollisionMesh;
use emulation_core::kinematics::forward_kinematics;
use emulation_core::math::{matrix_to_quaternion, multiply_matrices, norm, quaternion_distance_deg, quaternion_to_matrix, sub};
use emulation_core::model::get_robot_model;
use emulation_core::types::{JointAngles, Pose, Vec3};
use std::cell::Cell;
use std::sync::atomic::AtomicBool;

const ID: Pose = Pose { position: [0.; 3], orientation: [1., 0., 0., 0.] };
const READY: JointAngles = [0., 20., -30., 0., 40., 0.];

fn compose(a: Pose, b: Pose) -> Pose {
    let mut am = quaternion_to_matrix(&a.orientation).unwrap();
    let mut bm = quaternion_to_matrix(&b.orientation).unwrap();
    for axis in 0..3 { am[4 * axis + 3] = a.position[axis]; bm[4 * axis + 3] = b.position[axis]; }
    let result = multiply_matrices(&am, &bm);
    Pose { position: [result[3], result[7], result[11]], orientation: matrix_to_quaternion(&result) }
}
fn tcp(request: &GrindingRequest, joints: &JointAngles) -> Pose {
    let model = get_robot_model("irb1100-4-0.58").unwrap();
    compose(request.base_pose, compose(forward_kinematics(&model, joints).unwrap().pose, request.tool_pose))
}
fn request(strategy: &str) -> GrindingRequest {
    let model = get_robot_model("irb1100-4-0.58").unwrap();
    GrindingRequest {
        robot: GrindingRobot::Abb { model_id: model.id.clone() },
        base_pose: ID, tool_pose: ID, tool_radius_mm: 1., start_joints: READY,
        targets: (0..3).map(|index| forward_kinematics(&model, &[index as f64, 20., -30., 0., 40., 0.]).unwrap().pose).collect(),
        orientation: None, zones: vec![], clearance_mm: 0., speed_mm_per_second: 100.,
        allow_detours: false, auto_adjust: true, auto_strategy: Some(strategy.into()),
        check_robot: true, check_tool: false, collision_meshes: vec![],
    }
}
fn success(request: &GrindingRequest) -> GrindingSuccess {
    match plan_grinding(request, &AtomicBool::new(false)) {
        GrindingResult::Success(value) => value,
        GrindingResult::Failure(error) => panic!("{}: {}", error.code, error.message),
    }
}
fn cube(center: Vec3, half: f64) -> GrindingCollisionMesh {
    let corners = [[-1.,-1.,-1.],[1.,-1.,-1.],[1.,1.,-1.],[-1.,1.,-1.],[-1.,-1.,1.],[1.,-1.,1.],[1.,1.,1.],[-1.,1.,1.]];
    let faces = [[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]];
    GrindingCollisionMesh { id: "later-edge-obstacle".into(), positions: faces.iter().flat_map(|face|face.iter().flat_map(|&i| (0..3).map(move |axis|center[axis]+corners[i][axis]*half))).collect() }
}
fn assert_candidate(request: &GrindingRequest, candidate: &GrindingDiagnosticCandidate) {
    assert!(candidate.target_index < request.targets.len());
    assert_eq!(candidate.pose.position, request.targets[candidate.target_index].position);
    let actual = tcp(request, &candidate.joints);
    assert!(norm(&sub(&actual.position, &candidate.pose.position)) < 0.0021);
    assert!(quaternion_distance_deg(&actual.orientation, &candidate.pose.orientation) < 0.0021);
    let model = get_robot_model("irb1100-4-0.58").unwrap();
    assert_eq!(get_configuration(&model, &candidate.joints, &forward_kinematics(&model, &candidate.joints).unwrap()).configuration, Some(candidate.configuration));
}
fn assert_connection_evidence(request: &GrindingRequest, trace: &GrindingDiagnostics) {
    let mut attempts = 0;
    for event in &trace.events {
        if event.code == "select_first" {
            let candidate = event.to_candidate.as_ref().expect("first choice must identify its full candidate");
            assert_eq!(candidate.target_index, 0); assert_candidate(request, candidate);
        }
        if event.stage == "connection" {
            let from = event.from_candidate.as_ref().expect("connection must identify source candidate");
            let to = event.to_candidate.as_ref().expect("connection must identify destination candidate");
            assert_eq!(from.target_index + 1, to.target_index);
            assert_eq!(event.from_target_index, Some(from.target_index));
            assert_eq!(event.target_index, Some(to.target_index));
            assert_candidate(request, from); assert_candidate(request, to);
            if event.code == "connection_attempt" { attempts += 1; }
        }
    }
    assert!(attempts > 0, "the log must include attempts, not just final certificates");
}

#[test]
fn both_strategies_log_world_tcp_endpoint_pairs_and_preserve_original_poses() {
    for strategy in ["global", "backtracking"] {
        let mut input = request(strategy);
        input.base_pose = Pose { position: [350., -180., 95.], orientation: [0.2_f64.cos(), 0., 0., 0.2_f64.sin()] };
        input.tool_pose = Pose { position: [20., 0., 80.], ..ID };
        input.targets = (0..3).map(|i|tcp(&input, &[i as f64, 20., -30., 0., 40., 0.])).collect();
        let before = input.clone(); let result = success(&input); let trace = result.diagnostics.as_ref().unwrap();
        assert_eq!(input, before);
        assert_eq!(trace.auto_strategy.as_deref(), Some(strategy));
        assert_eq!(trace.base_pose, Some(input.base_pose));
        assert_eq!(result.waypoints.len(), input.targets.len());
        assert!(trace.events.iter().any(|event|event.code == "select_first"));
        assert_connection_evidence(&input, trace);
        for (point, original) in result.waypoints.iter().zip(&input.targets) {
            assert_eq!(point.pose.position, original.position);
            assert!(quaternion_distance_deg(&point.pose.orientation, &original.orientation) < 0.00001);
        }
        for pair in result.path.windows(2) {
            assert!(pair[0].t < pair[1].t);
            assert!(pair[0].joints.iter().zip(pair[1].joints).all(|(a,b)|(a-b).abs() <= MAX_JOINT_STEP_DEG + 1e-6));
        }
        assert!(trace.targets.iter().all(|point|point.attempts == 1 && point.selected.as_ref().unwrap().roll_deg == 0.));
    }
}

#[test]
fn sequential_backtracking_reopens_the_first_choice_after_a_later_collision() {
    let mut input = request("backtracking");
    let joints: Vec<JointAngles> = [-18., -15., 15.].iter().map(|angle| [*angle,20.,-30.,0.,40.,0.]).collect();
    input.start_joints = joints[0]; input.targets = joints.iter().map(|q|tcp(&input,q)).collect();
    input.collision_meshes = vec![cube([280.,0.,644.], 1.)];
    // Each original endpoint and the first connection are feasible in branch 0.
    // The obstacle only blocks the later connection in that prefix.
    for (index, q) in joints.iter().enumerate() {
        let mut endpoint = input.clone(); endpoint.auto_adjust = false; endpoint.auto_strategy = None;
        endpoint.start_joints = *q; endpoint.targets = vec![input.targets[index]]; success(&endpoint);
    }
    let mut fixed = input.clone(); fixed.auto_adjust = false; fixed.auto_strategy = None;
    fixed.targets.truncate(2); success(&fixed);
    fixed.targets = input.targets.clone();
    match plan_grinding(&fixed, &AtomicBool::new(false)) {
        GrindingResult::Failure(error) => { assert_eq!(error.code, "collision"); assert_eq!(error.failed_target, Some(2)); }
        _ => panic!("fixture must block the later branch-0 connection"),
    }
    let result = success(&input); let trace = result.diagnostics.as_ref().unwrap();
    let first_choices: Vec<_> = trace.events.iter().filter(|event|event.code == "select_first").map(|event|event.to_candidate.as_ref().unwrap()).collect();
    assert!(first_choices.len() > 1, "DFS must revisit the first point, not retain a greedy prefix");
    assert_eq!(first_choices[0].configuration[3], 0);
    assert_ne!(result.waypoints[0].configuration.unwrap()[3], 0);
    assert!(trace.events.iter().any(|event|event.code == "backtrack"));
    assert!(trace.events.iter().any(|event|event.stage == "connection" && event.outcome == "rejected"
        && event.to_candidate.as_ref().is_some_and(|candidate|candidate.target_index == 2)
        && event.collision.as_ref().is_some_and(|hit|hit.object_id == "later-edge-obstacle")));
    assert_connection_evidence(&input, trace);
    assert!(trace.targets.iter().all(|point|point.attempts == 1 && point.selected.as_ref().unwrap().roll_deg == 0.));
}

#[test]
fn progress_chunks_are_contiguous_bounded_and_reconstruct_final_evidence() {
    let mut input = request("backtracking");
    input.targets = (0..20).map(|i|tcp(&input,&[i as f64/10.,20.,-30.,0.,40.,0.])).collect();
    let mut updates: Vec<GrindingProgress> = vec![];
    let result = plan_grinding_cancellable_with_progress(&input, ||false, |update|updates.push(update));
    let GrindingResult::Success(result) = result else { panic!("progress fixture should succeed"); };
    let trace = result.diagnostics.unwrap(); let mut reconstructed = vec![];
    assert!(updates.len() > 2);
    assert!(trace.events.len() > 128, "exercise actual chunking");
    for update in &updates {
        assert_eq!(update.event_offset, reconstructed.len());
        assert!(update.diagnostics.events.len() <= 128);
        assert_eq!(update.diagnostics.targets.len(), input.targets.len());
        reconstructed.extend(update.diagnostics.events.clone());
    }
    assert_eq!(reconstructed, trace.events);
    let last = &updates.last().unwrap().diagnostics;
    assert_eq!(last.targets, trace.targets); assert_eq!(last.checked_intervals, trace.checked_intervals);
    assert_eq!(last.ik_calls, trace.ik_calls); assert_eq!(last.dropped_events, trace.dropped_events);
    assert_eq!(last.auto_strategy.as_deref(), Some("backtracking"));
}

#[test]
fn a_live_connection_attempt_can_cancel_before_any_partial_plan_is_returned() {
    for strategy in ["global", "backtracking"] {
        let input = request(strategy); let before = input.clone(); let stop = Cell::new(false);
        let mut updates: Vec<GrindingProgress> = vec![];
        let result = plan_grinding_cancellable_with_progress(&input, ||stop.get(), |update| {
            if update.diagnostics.events.iter().any(|event|event.code == "connection_attempt") { stop.set(true); }
            updates.push(update);
        });
        assert!(stop.get(), "an attempt must stream while the search is still executing");
        let GrindingResult::Failure(error) = result else { panic!("cancelled search must return no partial success"); };
        assert_eq!(error.code, "cancelled"); assert_eq!(input, before);
        let trace = error.diagnostics.unwrap();
        assert!(trace.targets.iter().all(|point|point.selected.is_none()));
        assert!(!trace.events.iter().any(|event|event.code == "selected" || event.code == "success"));
        let mut all = vec![];
        for update in updates { assert_eq!(update.event_offset, all.len()); all.extend(update.diagnostics.events); }
        assert_eq!(all, trace.events);
    }
}

#[test]
fn strategy_is_optional_for_old_auto_requests_and_rejected_outside_auto_mode() {
    let mut input = request("global");
    let mut old = serde_json::to_value(&input).unwrap(); old.as_object_mut().unwrap().remove("autoStrategy");
    let parsed: GrindingRequest = serde_json::from_value(old).unwrap();
    assert!(parsed.auto_strategy.is_none());
    assert_eq!(success(&parsed).diagnostics.unwrap().auto_strategy.as_deref(), Some("global"));
    for (auto_adjust, strategy) in [(false,"global"),(true,"unknown")] {
        input.auto_adjust = auto_adjust; input.auto_strategy = Some(strategy.into());
        assert!(matches!(plan_grinding(&input,&AtomicBool::new(false)), GrindingResult::Failure(error) if error.code == "invalid_input"));
    }
}

#[test]
fn backtracking_expands_rz_only_after_original_endpoint_screening_fails() {
    let mut input = request("backtracking"); input.check_robot = false; input.check_tool = true;
    input.tool_pose = Pose { position: [80., 0., 20.], ..ID };
    input.targets = (0..3).map(|i|tcp(&input,&[i as f64/4.,20.,-30.,0.,40.,0.])).collect();
    let flange = forward_kinematics(&get_robot_model("irb1100-4-0.58").unwrap(), &READY).unwrap().pose.position;
    input.collision_meshes = vec![cube(flange, 2.)];
    let result = success(&input); let trace = result.diagnostics.as_ref().unwrap();
    assert!(trace.targets.iter().all(|point|point.attempts > 1));
    assert!(trace.targets.iter().any(|point|point.selected.as_ref().unwrap().roll_deg != 0.));
    let expanded = trace.events.iter().position(|event|event.code == "roll_stage" && event.roll_deg.is_some_and(|roll|roll > 0.)).unwrap();
    // The third original endpoint is already clear; RZ is needed because the
    // first two have no accepted endpoint. Every point must still be screened.
    for index in 0..input.targets.len() {
        let original: Vec<_> = trace.events[..expanded].iter().filter(|event|event.target_index == Some(index) && event.roll_deg == Some(0.)).collect();
        assert!(original.iter().any(|event|event.stage == "ik"), "every point must be enumerated before RZ expansion");
    }
    assert!(trace.events[..expanded].iter().any(|event|event.stage == "candidate" && event.roll_deg == Some(0.)
        && event.outcome == "rejected" && event.collision.is_some()));
    assert_connection_evidence(&input, trace);
    for (point, original) in result.waypoints.iter().zip(&input.targets) {
        assert_eq!(point.pose.position, original.position);
        let actual = quaternion_to_matrix(&point.pose.orientation).unwrap();
        let expected = quaternion_to_matrix(&original.orientation).unwrap();
        assert!([2,6,10].iter().all(|&axis|(actual[axis] - expected[axis]).abs() < 1e-8));
    }
}

#[test]
fn sequential_backtracking_replaces_the_middle_candidate_without_changing_the_first() {
    let mut input = request("backtracking"); input.check_robot = false; input.check_tool = true;
    input.tool_pose = Pose { position: [80., 0., 20.], ..ID };
    let middle = tcp(&input, &READY);
    let mut first = middle; first.position[0] -= 40.; first.position[1] -= 1.;
    let mut last = middle; last.position[1] += 20.;
    input.targets = vec![first, middle, last];
    // Block the original tool flange at B/C, and the +15-degree flange at C.
    // B+15 remains a feasible endpoint and can be reached from A, but its
    // connections to C fail. B-15 can continue to C-15 with the same A.
    let flange = forward_kinematics(&get_robot_model("irb1100-4-0.58").unwrap(), &READY).unwrap().pose.position;
    let last_flange = [flange[0], flange[1] + 20., flange[2]];
    let angle = 15_f64.to_radians();
    let rotated_offset = [80. * angle.cos(), 80. * angle.sin(), 20.];
    let rotation = quaternion_to_matrix(&last.orientation).unwrap();
    let last_rolled_flange = std::array::from_fn(|axis| last.position[axis]
        - (0..3).map(|component| rotation[axis * 4 + component] * rotated_offset[component]).sum::<f64>());
    input.collision_meshes = [flange, last_flange, last_rolled_flange].into_iter().enumerate().map(|(index, center)| {
        let mut obstacle = cube(center, 1.); obstacle.id = ["B0", "C0", "C15"][index].into(); obstacle
    }).collect();
    let result = success(&input); let trace = result.diagnostics.as_ref().unwrap();
    assert_eq!(trace.targets.iter().map(|point|point.selected.as_ref().unwrap().roll_deg).collect::<Vec<_>>(), vec![0.,-15.,-15.]);
    let same = |a: &JointAngles, b: &JointAngles| a.iter().zip(b).all(|(a,b)|(a-b).abs() < 1e-6);
    let (back_index, back) = trace.events.iter().enumerate().find(|(_, event)| event.code == "backtrack"
        && event.target_index == Some(1)
        && event.from_candidate.as_ref().is_some_and(|candidate|same(&candidate.joints, &result.waypoints[0].joints))
        && event.to_candidate.as_ref().is_some_and(|candidate| candidate.roll_deg == 15.
            && !same(&candidate.joints, &result.waypoints[1].joints))).expect("same first point must backtrack from the +15-degree middle candidate");
    let abandoned = back.to_candidate.as_ref().unwrap();
    let pair = |event: &GrindingDiagnosticEvent, from: &JointAngles, to: &JointAngles| {
        event.from_candidate.as_ref().is_some_and(|candidate|same(&candidate.joints, from))
            && event.to_candidate.as_ref().is_some_and(|candidate|same(&candidate.joints, to))
    };
    let entered_index = trace.events[..back_index].iter().rposition(|event| event.stage == "connection" && event.outcome == "passed"
        && pair(event,&result.waypoints[0].joints,&abandoned.joints)).expect("A -> B+15 must actually pass before backtracking");
    let suffix_trials = &trace.events[entered_index + 1..back_index];
    let attempts: Vec<_> = suffix_trials.iter().filter(|event| event.code == "connection_attempt"
        && event.from_candidate.as_ref().is_some_and(|candidate|same(&candidate.joints,&abandoned.joints))).collect();
    assert!(!attempts.is_empty(), "must actually try B+15 -> C before rejecting this prefix");
    for attempt in attempts {
        let destination = &attempt.to_candidate.as_ref().unwrap().joints;
        assert!(suffix_trials.iter().any(|event|event.stage == "connection" && event.outcome == "rejected"
            && pair(event,&abandoned.joints,destination)));
        assert!(!suffix_trials.iter().any(|event|event.stage == "connection" && event.outcome == "passed"
            && pair(event,&abandoned.joints,destination)));
    }
    let replacement = trace.events[back_index + 1..].iter().position(|event|event.stage == "connection" && event.outcome == "passed"
        && pair(event,&result.waypoints[0].joints,&result.waypoints[1].joints)).expect("same A must connect to replacement B-15") + back_index + 1;
    assert!(trace.events[replacement + 1..].iter().any(|event|event.stage == "connection" && event.outcome == "passed"
        && pair(event,&result.waypoints[1].joints,&result.waypoints[2].joints)));
    assert_connection_evidence(&input, trace);
}
