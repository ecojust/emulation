use emulation_core::collision::CollisionZone;
use emulation_core::generic_kinematics::{forward_generic_kinematics, GenericChain};
use emulation_core::grinding::*;
use emulation_core::kinematics::forward_kinematics;
use emulation_core::math::{
    matrix_to_quaternion, multiply_matrices, norm, quaternion_distance_deg, quaternion_to_matrix,
    sub,
};
use emulation_core::model::get_robot_model;
use emulation_core::types::{JointAngles, Pose};
use std::sync::atomic::AtomicBool;

const ID: Pose = Pose {
    position: [0.; 3],
    orientation: [1., 0., 0., 0.],
};
const READY: JointAngles = [0., 20., -30., 0., 40., 0.];
fn multiply(a: Pose, b: Pose) -> Pose {
    let mut am = quaternion_to_matrix(&a.orientation).unwrap();
    let mut bm = quaternion_to_matrix(&b.orientation).unwrap();
    for i in 0..3 {
        am[i * 4 + 3] = a.position[i];
        bm[i * 4 + 3] = b.position[i];
    }
    let m = multiply_matrices(&am, &bm);
    Pose {
        position: [m[3], m[7], m[11]],
        orientation: matrix_to_quaternion(&m),
    }
}
fn request() -> GrindingRequest {
    let model = get_robot_model("irb1100-4-0.58").unwrap();
    let tcp = forward_kinematics(&model, &READY).unwrap().pose;
    GrindingRequest {
        robot: GrindingRobot::Abb { model_id: model.id },
        base_pose: ID,
        tool_pose: ID,
        tool_radius_mm: 1.,
        start_joints: READY,
        targets: vec![
            Pose {
                position: [tcp.position[0], 4., tcp.position[2]],
                ..tcp
            },
            Pose {
                position: [tcp.position[0], 8., tcp.position[2]],
                ..tcp
            },
        ],
        orientation: Some(tcp.orientation),
        zones: vec![],
        clearance_mm: 1.,
        speed_mm_per_second: 100.,
        allow_detours: true,
        auto_adjust: false, auto_strategy: None, check_robot: true, check_tool: false, collision_meshes: vec![],
    }
}
fn success(request: &GrindingRequest) -> GrindingSuccess {
    match plan_grinding(request, &AtomicBool::new(false)) {
        GrindingResult::Success(r) => r,
        other => panic!("expected success, got {other:?}"),
    }
}
fn failure(request: &GrindingRequest) -> GrindingFailure {
    match plan_grinding(request, &AtomicBool::new(false)) {
        GrindingResult::Failure(r) => r,
        other => panic!("expected failure, got {other:?}"),
    }
}
#[test]
fn fixed_world_tcp_orientation_and_original_targets_are_preserved() {
    let mut r = request();
    r.targets[1].orientation = r.targets[1].orientation.map(|x| -x);
    let before = r.clone();
    let plan = success(&r);
    assert_eq!(r, before);
    assert_eq!(plan.waypoints.len(), 2);
    assert_eq!(plan.path.first().unwrap().t, 0.);
    assert_eq!(plan.path.last().unwrap().t, 1.);
    for (i, w) in plan.waypoints.iter().enumerate() {
        assert_eq!(w.target_index, Some(i));
        assert_eq!(w.kind, if i == 0 { "transfer" } else { "process" });
        assert!(norm(&sub(&w.pose.position, &r.targets[i].position)) < 0.01);
        assert!(quaternion_distance_deg(&w.pose.orientation, &r.orientation.unwrap()) < 0.001);
    }
    for pair in plan.path.windows(2) {
        assert!(pair[0].t < pair[1].t);
        for j in 0..6 {
            assert!((pair[0].joints[j] - pair[1].joints[j]).abs() <= 15.);
        }
    }
}
#[test]
fn rotated_translated_base_and_rotated_offset_tool_use_tcp_not_flange_line() {
    let mut r = request();
    let half = std::f64::consts::FRAC_1_SQRT_2;
    r.base_pose = Pose {
        position: [700., -300., 120.],
        orientation: [half, 0., 0., half],
    };
    r.tool_pose = Pose {
        position: [45., 10., 70.],
        orientation: [half, half, 0., 0.],
    };
    let flange = forward_kinematics(&get_robot_model("irb1100-4-0.58").unwrap(), &READY)
        .unwrap()
        .pose;
    let start = multiply(multiply(r.base_pose, flange), r.tool_pose);
    r.orientation = Some(start.orientation);
    r.targets = vec![
        Pose {
            position: [start.position[0] + 4., start.position[1], start.position[2]],
            ..start
        },
        Pose {
            position: [start.position[0] + 8., start.position[1], start.position[2]],
            ..start
        },
    ];
    let plan = success(&r);
    for sample in &plan.path {
        let actual = multiply(
            multiply(
                r.base_pose,
                forward_kinematics(&get_robot_model("irb1100-4-0.58").unwrap(), &sample.joints)
                    .unwrap()
                    .pose,
            ),
            r.tool_pose,
        );
        assert!(norm(&sub(&actual.position, &sample.pose.position)) < 1e-8);
        assert!(quaternion_distance_deg(&actual.orientation, &start.orientation) < 0.001);
        assert!((sample.pose.position[1] - start.position[1]).abs() < 0.01);
        assert!((sample.pose.position[2] - start.position[2]).abs() < 0.01);
    }
}
#[test]
fn thin_obstacle_between_clear_endpoints_is_rejected_including_tool_body() {
    let mut r = request();
    r.tool_pose.position = [0., 0., 200.];
    r.tool_radius_mm = 0.02;
    r.clearance_mm = 0.;
    r.allow_detours = false;
    let start = multiply(
        forward_kinematics(&get_robot_model("irb1100-4-0.58").unwrap(), &READY)
            .unwrap()
            .pose,
        r.tool_pose,
    );
    r.targets = vec![Pose {
        position: [start.position[0], 8., start.position[2]],
        ..start
    }];
    r.orientation = Some(start.orientation);
    let free = success(&r);
    r.zones = vec![CollisionZone {
        id: "thin".into(),
        enabled: true,
        center_mm: [start.position[0], 1., start.position[2]],
        size_mm: [0.01, 0.01, 0.01],
    }];
    let mut stationary = r.clone();
    stationary.targets = vec![start];
    success(&stationary);
    stationary.start_joints = free.path.last().unwrap().joints;
    stationary.targets = r.targets.clone();
    success(&stationary);
    assert_eq!(failure(&r).code, "collision");
}
#[test]
fn fixed_direction_route_can_add_explicit_transfer_waypoints() {
    let mut r = request();
    r.tool_pose.position = [0., 0., 200.];
    r.tool_radius_mm = 0.02;
    r.clearance_mm = 0.;
    let start = multiply(
        forward_kinematics(&get_robot_model("irb1100-4-0.58").unwrap(), &READY)
            .unwrap()
            .pose,
        r.tool_pose,
    );
    r.targets = vec![Pose {
        position: [start.position[0], 8., start.position[2]],
        ..start
    }];
    r.orientation = Some(start.orientation);
    r.zones = vec![CollisionZone {
        id: "thin".into(),
        enabled: true,
        center_mm: [start.position[0], 1., start.position[2]],
        size_mm: [0.01, 0.01, 0.01],
    }];
    let plan = success(&r);
    assert!(plan
        .waypoints
        .iter()
        .any(|w| w.kind == "transfer" && w.target_index.is_none()));
    assert_eq!(plan.waypoints.last().unwrap().target_index, Some(0));
    assert!(plan.waypoints.iter().all(|w| w.kind == "transfer"));
    for w in &plan.waypoints {
        assert!(quaternion_distance_deg(&w.pose.orientation, &start.orientation) < 0.001);
    }
}
#[test]
fn approach_is_checked_and_world_obstacles_follow_base_transforms() {
    let mut r = request();
    r.base_pose.position = [2000., 0., 0.];
    for p in &mut r.targets {
        p.position[0] += 2000.;
    }
    r.zones = vec![CollisionZone {
        id: "base".into(),
        enabled: true,
        center_mm: [2000., 0., 50.],
        size_mm: [100., 100., 100.],
    }];
    assert_eq!(failure(&r).code, "collision");
    r.zones[0].center_mm = [0., 0., 50.];
    success(&r);
}
#[test]
fn invalid_inputs_singular_start_and_mid_work_cancellation_fail_closed() {
    let mut r = request();
    r.targets.clear();
    assert_eq!(failure(&r).code, "invalid_input");
    r = request();
    r.clearance_mm = f64::NAN;
    assert_eq!(failure(&r).code, "invalid_input");
    r = request();
    r.start_joints = [0.; 6];
    assert_eq!(failure(&r).code, "singular_path");
    r = request();
    r.targets[1].position = [10000.; 3];
    assert_eq!(failure(&r).code, "resource_limit");
    r = request();
    let mut calls = 0;
    let result = plan_grinding_cancellable(&r, || {
        calls += 1;
        calls > 20
    });
    assert!(
        matches!(result,GrindingResult::Failure(GrindingFailure{code,..}) if code=="cancelled")
    );
}
#[test]
fn generic_model_and_declared_geometry_do_not_use_abb_kinematics() {
    let chains: Vec<GenericChain> = serde_json::from_str(include_str!(
        "../../../tests/fixtures/catalog/generic-chains.json"
    ))
    .unwrap();
    for chain in chains {
        let q = [10., 20., -25., 15., 30., -10.];
        let start = forward_generic_kinematics(&chain, &q).unwrap().pose;
        let mut r = request();
        r.start_joints = q;
        r.orientation = Some(start.orientation);
        r.targets = vec![Pose {
            position: [start.position[0], start.position[1] + 2., start.position[2]],
            ..start
        }];
        r.robot = GrindingRobot::Generic {
            bodies: (0..=chain.steps.len())
                .map(|step_index| GrindingBody {
                    step_index,
                    center_mm: [0.; 3],
                    half_size_mm: [1.; 3],
                })
                .collect(),
            chain,
        };
        let plan = success(&r);
        assert!(plan.waypoints[0].configuration.is_none());
        assert!(
            norm(&sub(
                &plan.waypoints[0].pose.position,
                &r.targets[0].position
            )) < 0.01
        );
    }
}
#[test]
fn null_orientation_retains_per_target_direction_with_offset_tcp() {
    let mut r = request();
    r.orientation = None;
    r.allow_detours = false;
    r.tool_pose.position = [20., 0., 30.];
    let mut end = READY;
    end[0] = 2.;
    end[3] = 1.;
    let target = multiply(
        forward_kinematics(&get_robot_model("irb1100-4-0.58").unwrap(), &end)
            .unwrap()
            .pose,
        r.tool_pose,
    );
    r.targets = vec![target];
    let plan = success(&r);
    assert_eq!(plan.orientation, None);
    assert!(
        quaternion_distance_deg(&plan.waypoints[0].pose.orientation, &target.orientation) < 0.001
    );
}

#[test]
fn fixed_direction_is_preserved_between_returned_joint_samples() {
    let r = request();
    let plan = success(&r);
    let model = get_robot_model("irb1100-4-0.58").unwrap();
    for interval in plan.path.windows(2) {
        for i in 0..=20 {
            let t = i as f64 / 20.;
            let q = std::array::from_fn(|j| {
                interval[0].joints[j] + t * (interval[1].joints[j] - interval[0].joints[j])
            });
            let actual = forward_kinematics(&model, &q).unwrap().pose;
            assert!(
                quaternion_distance_deg(&actual.orientation, &r.orientation.unwrap())
                    <= FIXED_ORIENTATION_TOLERANCE_DEG
            );
        }
    }
}

#[test]
fn missing_generic_axis_geometry_and_invalid_body_frames_are_rejected() {
    let chains: Vec<GenericChain> = serde_json::from_str(include_str!(
        "../../../tests/fixtures/catalog/generic-chains.json"
    ))
    .unwrap();
    let chain = chains[0].clone();
    let mut r = request();
    r.start_joints = [10., 20., -25., 15., 30., -10.];
    let pose = forward_generic_kinematics(&chain, &r.start_joints)
        .unwrap()
        .pose;
    r.targets = vec![pose];
    r.orientation = None;
    let mut bodies: Vec<_> = (0..=chain.steps.len())
        .map(|step_index| GrindingBody {
            step_index,
            center_mm: [0.; 3],
            half_size_mm: [1.; 3],
        })
        .collect();
    r.robot = GrindingRobot::Generic {
        chain: chain.clone(),
        bodies: bodies.clone(),
    };
    success(&r);
    bodies.retain(|b| {
        chain.steps[..b.step_index]
            .iter()
            .filter(|s| s.joint_index.is_some())
            .count()
            != 3
    });
    r.robot = GrindingRobot::Generic {
        chain: chain.clone(),
        bodies,
    };
    assert_eq!(failure(&r).code, "invalid_input");
    r.robot = GrindingRobot::Generic {
        chain: chain.clone(),
        bodies: vec![GrindingBody {
            step_index: chain.steps.len() + 1,
            center_mm: [0.; 3],
            half_size_mm: [1.; 3],
        }],
    };
    assert_eq!(failure(&r).code, "invalid_input");
}

#[test]
fn enabled_clearance_is_checked_and_disabled_zones_are_not_an_obstacle() {
    let mut r = request();
    let base = CollisionZone {
        id: "margin".into(),
        enabled: true,
        center_mm: [0., 0., -2.],
        size_mm: [1., 1., 1.],
    };
    r.zones = vec![base];
    r.clearance_mm = 5.;
    assert_eq!(failure(&r).code, "collision");
    r.zones[0].enabled = false;
    success(&r);
    r.clearance_mm = -1.;
    assert_eq!(failure(&r).code, "invalid_input");
}

#[test]
fn non_finite_timing_is_never_returned_as_success() {
    let chains: Vec<GenericChain> = serde_json::from_str(include_str!(
        "../../../tests/fixtures/catalog/generic-chains.json"
    ))
    .unwrap();
    let mut chain = chains[0].clone();
    for limit in &mut chain.limits {
        limit.max_speed_deg = 1e-320;
    }
    let mut r = request();
    r.start_joints = [10., 20., -25., 15., 30., -10.];
    let start = forward_generic_kinematics(&chain, &r.start_joints)
        .unwrap()
        .pose;
    r.orientation = Some(start.orientation);
    r.targets = vec![Pose {
        position: [start.position[0], start.position[1] + 2., start.position[2]],
        ..start
    }];
    r.robot = GrindingRobot::Generic {
        bodies: (0..=chain.steps.len())
            .map(|step_index| GrindingBody {
                step_index,
                center_mm: [0.; 3],
                half_size_mm: [1.; 3],
            })
            .collect(),
        chain,
    };
    assert_eq!(failure(&r).code, "invalid_input");
}

#[test]
fn out_of_range_generated_detours_are_skipped_without_losing_other_routes() {
    let mut r = request();
    r.tool_pose.position = [0., 0., 200.];
    r.tool_radius_mm = 0.02;
    r.clearance_mm = 0.;
    let start = multiply(
        forward_kinematics(&get_robot_model("irb1100-4-0.58").unwrap(), &READY)
            .unwrap()
            .pose,
        r.tool_pose,
    );
    r.targets = vec![Pose {
        position: [start.position[0], 8., start.position[2]],
        ..start
    }];
    r.orientation = Some(start.orientation);
    r.zones = vec![
        CollisionZone {
            id: "thin".into(),
            enabled: true,
            center_mm: [start.position[0], 1., start.position[2]],
            size_mm: [0.01, 0.01, 0.01],
        },
        CollisionZone {
            id: "remote-boundary".into(),
            enabled: true,
            center_mm: [-999990., 0., 0.],
            size_mm: [100., 10., 10.],
        },
    ];
    let plan = success(&r);
    assert!(plan.waypoints.iter().all(|p| p.kind == "transfer"));
    assert!(plan.waypoints.iter().any(|p| p.target_index.is_none()));
    assert_eq!(plan.waypoints.last().unwrap().target_index, Some(0));
}

#[test]
fn distinct_input_target_poses_are_kept_exactly_with_rotated_base_and_offset_tool() {
    let mut r = request();
    r.orientation = None;
    r.allow_detours = false;
    r.base_pose = Pose {
        position: [450., -230., 120.],
        orientation: [0.3_f64.cos(), 0., 0., 0.3_f64.sin()],
    };
    r.tool_pose = Pose {
        position: [30., 15., 70.],
        orientation: [0.15_f64.cos(), 0.15_f64.sin(), 0., 0.],
    };
    let model = get_robot_model("irb1100-4-0.58").unwrap();
    r.targets = [[1., 20., -30., 0., 40., 2.], [2., 20., -30., 0., 40., 4.]]
        .iter()
        .map(|q| {
            multiply(
                r.base_pose,
                multiply(forward_kinematics(&model, q).unwrap().pose, r.tool_pose),
            )
        })
        .collect();
    let before = r.clone();
    let plan = success(&r);
    assert_eq!(r, before);
    for (index, point) in plan.waypoints.iter().enumerate() {
        assert_eq!(point.pose.position, r.targets[index].position);
        assert!(
            quaternion_distance_deg(&point.pose.orientation, &r.targets[index].orientation) < 1e-5
        );
    }
    assert!(
        quaternion_distance_deg(
            &plan.waypoints[0].pose.orientation,
            &plan.waypoints[1].pose.orientation
        ) > 1.
    );
    r.orientation = Some(r.targets[0].orientation);
    assert_eq!(failure(&r).code, "invalid_input");
}
#[test]
fn smooth_abb_quadrant_crossings_are_allowed_but_wrist_branch_flips_are_not() {
    let mut r = request();
    r.orientation = None;
    r.allow_detours = false;
    r.start_joints = [89.6, 20., -30., 89.6, 40., 89.6];
    let model = get_robot_model("irb1100-4-0.58").unwrap();
    r.targets = [
        [90.1, 20., -30., 90.1, 40., 90.1],
        [90.4, 20., -30., 90.4, 40., 90.4],
    ]
    .iter()
    .map(|q| forward_kinematics(&model, q).unwrap().pose)
    .collect();
    let plan = success(&r);
    assert_eq!(
        &plan.waypoints.last().unwrap().configuration.unwrap()[..3],
        &[1, 1, 1]
    );
    let initial = emulation_core::configuration::get_configuration(
        &model,
        &r.start_joints,
        &forward_kinematics(&model, &r.start_joints).unwrap(),
    )
    .configuration
    .unwrap();
    assert!(plan
        .waypoints
        .iter()
        .all(|p| p.configuration.unwrap()[3] == initial[3]));
    r.start_joints = [0., 20., -30., 0., -0.2, 0.];
    r.targets = vec![
        forward_kinematics(&model, &[0., 20., -30., 0., 0.2, 0.])
            .unwrap()
            .pose,
    ];
    assert!(matches!(
        plan_grinding(&r, &AtomicBool::new(false)),
        GrindingResult::Failure(_)
    ));
}
#[test]
fn redundant_chain_uses_bounded_candidates_after_greedy_dead_end() {
    let r: GrindingRequest = serde_json::from_str(include_str!(
        "../../../tests/fixtures/grinding/redundant-lookahead.json"
    ))
    .unwrap();
    let plan = success(&r);
    assert_eq!(plan.waypoints.len(), 2);
    assert!(plan.checked_intervals <= 100000);
    for (index, point) in plan.waypoints.iter().enumerate() {
        assert_eq!(point.pose.position, r.targets[index].position);
        assert_eq!(point.target_index, Some(index));
        assert_eq!(point.configuration, None);
    }
    let mut calls = 0;
    assert!(
        matches!(plan_grinding_cancellable(&r,||{calls+=1;calls>1500}),GrindingResult::Failure(error) if error.code=="cancelled")
    );
}

#[test]
fn auto_adjust_changes_the_whole_path_branch_to_avoid_robot_collision() {
    let mut r=request(); r.auto_adjust=true;r.orientation=None;r.allow_detours=false;
    let model=get_robot_model("irb1100-4-0.58").unwrap();
    r.targets=(0..3).map(|i|forward_kinematics(&model,&[i as f64,20.,-30.,0.,40.,0.]).unwrap().pose).collect();
    r.zones=vec![CollisionZone {id:"robot-obstacle".into(),enabled:true,center_mm:[46.910019834867256,0.,455.896132104265],size_mm:[2.;3]}];
    let planned=success(&r);
    let branch=planned.waypoints[0].configuration.unwrap()[3];
    assert_ne!(branch,0);
    assert!(planned.waypoints.iter().all(|p|p.configuration.unwrap()[3]==branch));
    assert_eq!(planned.waypoints.len(),r.targets.len());
    for (a,b) in planned.waypoints.iter().zip(&r.targets) { assert_eq!(a.pose.position,b.position); }
}

#[test]
fn auto_adjust_roll_rescues_fifteen_colliding_offset_tool_targets() {
    let mut r=request();r.auto_adjust=true;r.orientation=None;r.allow_detours=false;r.check_robot=false;r.check_tool=true;r.clearance_mm=0.;
    r.tool_pose=Pose {position:[80.,0.,20.],..ID};
    let model=get_robot_model("irb1100-4-0.58").unwrap();
    r.targets=(0..15).map(|i|multiply(forward_kinematics(&model,&[i as f64/4.,20.,-30.,0.,40.,0.]).unwrap().pose,r.tool_pose)).collect();
    let center=forward_kinematics(&model,&READY).unwrap().pose.position;
    let corners=[[-1.,-1.,-1.],[1.,-1.,-1.],[1.,1.,-1.],[-1.,1.,-1.],[-1.,-1.,1.],[1.,-1.,1.],[1.,1.,1.],[-1.,1.,1.]];
    let faces=[[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]];
    r.collision_meshes=vec![emulation_core::grinding_collision::GrindingCollisionMesh {id:"imported-cube".into(),positions:faces.iter().flat_map(|f|f.iter().flat_map(|&i|(0..3).map(move |a|center[a]+corners[i][a]*2.))).collect()}];
    let result=success(&r);
    assert_eq!(result.waypoints.len(),15);
    assert!(result.checked_intervals<=MAX_INTERVAL_CHECKS);
    assert!(quaternion_distance_deg(&result.waypoints[0].pose.orientation,&r.targets[0].orientation)>1.);
    let branch=result.waypoints[0].configuration.unwrap()[3];
    assert!(result.waypoints.iter().all(|p|p.configuration.unwrap()[3]==branch));
}

#[test]
fn disabling_imported_robot_collision_keeps_robot_exclusion_zone_checks() {
    let mut r=request();r.check_robot=false;
    r.zones=vec![CollisionZone {id:"base-zone".into(),enabled:true,center_mm:[0.;3],size_mm:[100.;3]}];
    let result = failure(&r);
    assert_eq!(result.code,"collision");
    let trace = result.diagnostics.unwrap();
    assert_eq!(trace.mode, "fixed");
    assert!(trace.targets.iter().all(|point| point.attempts == 0 && point.selected.is_none()));
    let event = trace.events.iter().find(|event| event.stage == "start" && event.outcome == "rejected").unwrap();
    let collision = event.collision.as_ref().unwrap();
    assert_eq!(collision.kind, "zone");
    assert_eq!(collision.object_id, "base-zone");
    assert_eq!(collision.body_kind, "robot");
    assert_eq!(collision.body_index, 0);
    assert_eq!(collision.reason, "hit");
    assert_eq!(collision.padding_mm, r.clearance_mm);
}

#[test]
fn imported_tool_envelope_is_opt_in_for_processing_contact() {
    let mut r=request();r.orientation=None;r.check_robot=true;r.clearance_mm=0.;r.tool_pose=Pose {position:[0.,0.,100.],..ID};
    let model=get_robot_model("irb1100-4-0.58").unwrap();
    let pose=multiply(forward_kinematics(&model,&READY).unwrap().pose,r.tool_pose);
    r.targets=vec![pose,pose];
    let [x,y,z]=pose.position;
    r.collision_meshes=vec![emulation_core::grinding_collision::GrindingCollisionMesh {id:"contact-plane".into(),positions:vec![x-2.,y-2.,z,x+2.,y-2.,z,x,y+2.,z]}];
    assert!(!r.check_tool);
    success(&r);
    r.check_tool=true;
    assert_eq!(failure(&r).code,"collision");
}

#[test]
fn auto_adjust_preserves_original_orientations_before_trying_rz() {
    let mut r=request();r.auto_adjust=true;r.orientation=None;r.allow_detours=false;
    let model=get_robot_model("irb1100-4-0.58").unwrap();
    r.start_joints=[0.,20.,-30.,0.,-40.,0.];
    r.targets=(0..3).map(|i|forward_kinematics(&model,&[i as f64,20.,-30.,0.,40.,0.]).unwrap().pose).collect();
    let before=r.clone();
    let result=success(&r);
    assert_eq!(r,before);
    for (actual,original) in result.waypoints.iter().zip(&r.targets) {
        assert_eq!(actual.pose.orientation,original.orientation);
        assert_eq!(actual.pose.position,original.position);
    }
}

#[test]
fn auto_adjust_reports_a_blocked_later_endpoint_without_a_partial_path() {
    let mut r=request();r.auto_adjust=true;r.orientation=None;r.allow_detours=false;
    let model=get_robot_model("irb1100-4-0.58").unwrap();
    let first=forward_kinematics(&model,&READY).unwrap().pose;
    let second=forward_kinematics(&model,&[60.,20.,-30.,0.,40.,0.]).unwrap().pose;
    r.targets=vec![first,second];
    r.check_robot=false;r.check_tool=true;
    let [x,y,z]=second.position;
    r.collision_meshes=vec![emulation_core::grinding_collision::GrindingCollisionMesh {
        id:"endpoint-blocker".into(),positions:vec![x-10.,y-10.,z,x+10.,y-10.,z,x,y+10.,z]
    }];
    let result=failure(&r);
    assert_eq!(result.code,"collision");
    assert_eq!(result.failed_target,Some(1));
    let trace = result.diagnostics.unwrap();
    assert_eq!(trace.targets.len(), 2);
    assert!(trace.targets.iter().all(|point| point.attempts == 24 && point.selected.is_none()));
    assert_eq!(trace.targets[1].accepted, 0);
    assert_eq!(trace.targets[1].rejected, trace.targets[1].ik_solutions);
    let blocked = trace.events.iter().find(|event| event.stage == "candidate" && event.target_index == Some(1)
        && event.collision.as_ref().is_some_and(|hit| hit.object_id == "endpoint-blocker")).unwrap();
    assert_eq!(blocked.collision.as_ref().unwrap().body_kind, "tool");
    assert_eq!(blocked.collision.as_ref().unwrap().body_index, 7);
    assert!(blocked.joints.is_some() && blocked.configuration.is_some() && blocked.roll_deg.is_some());
    assert_eq!(trace.dropped_events, 0);
}

#[test]
fn diagnostics_record_original_roll_candidates_and_selected_full_path() {
    let mut r = request(); r.auto_adjust = true; r.orientation = None;
    let result = success(&r);
    let trace = result.diagnostics.as_ref().unwrap();
    assert_eq!(trace.version, 1);
    assert_eq!(trace.mode, "auto");
    assert_eq!(trace.checked_intervals, result.checked_intervals);
    assert_eq!(trace.targets.len(), r.targets.len());
    for (index, point) in trace.targets.iter().enumerate() {
        assert_eq!(point.target_index, index);
        assert_eq!(point.position, r.targets[index].position);
        assert_eq!(point.attempts, 1);
        assert!(point.ik_solutions > 0 && point.accepted > 0);
        assert_eq!(point.ik_solutions, point.accepted + point.rejected);
        assert_eq!(point.selected.as_ref().unwrap().roll_deg, 0.);
        assert_eq!(point.selected.as_ref().unwrap().joints, result.waypoints[index].joints);
        assert_eq!(trace.events.iter().filter(|event| event.stage == "candidate" && event.target_index == Some(index)).count(), point.ik_solutions);
    }
    assert!(trace.events.iter().any(|event| event.code == "combination_filter"));
    assert!(trace.events.iter().any(|event| event.stage == "connection" && event.outcome == "passed"));
    let wire = serde_json::to_value(&result).unwrap();
    assert!(wire["diagnostics"]["targets"][0]["selected"]["joints"].is_array());
}

#[test]
fn uncertain_model_interior_is_distinguished_from_confirmed_collision() {
    let mut r = request();
    let corners = [[-1.,-1.,-1.],[1.,-1.,-1.],[1.,1.,-1.],[-1.,1.,-1.],[-1.,-1.,1.],[1.,-1.,1.],[1.,1.,1.],[-1.,1.,1.]];
    let faces = [[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[1,2,6],[1,6,5],[2,3,7],[2,7,6]];
    r.collision_meshes = vec![emulation_core::grinding_collision::GrindingCollisionMesh {
        id: "open-shell".into(), positions: faces.iter().flat_map(|face|face.iter().flat_map(|&i| corners[i].map(|v| v * 1000.))).collect()
    }];
    let result = failure(&r);
    assert_eq!(result.code, "uncertain");
    assert!(result.message.contains("内外关系无法确定"));
    let trace = result.diagnostics.unwrap();
    let event = trace.events.iter().find(|event|event.stage == "start" && event.outcome == "rejected").unwrap();
    let hit = event.collision.as_ref().unwrap();
    assert_eq!(hit.object_id, "open-shell"); assert_eq!(hit.reason, "uncertain");
    assert_eq!(hit.kind, "model"); assert_eq!(hit.body_index, 0);
    assert!(trace.targets.iter().all(|point|point.attempts == 0));
}

#[test]
fn unreachable_targets_report_each_roll_without_inventing_candidates() {
    let mut r = request(); r.auto_adjust = true; r.orientation = None;
    r.targets = vec![Pose { position: [99999., 0., 0.], ..ID }, Pose { position: [99998., 0., 0.], ..ID }];
    let result = failure(&r);
    assert_eq!(result.code, "unreachable");
    let trace = result.diagnostics.unwrap();
    assert!(trace.targets.iter().all(|point| point.attempts == 24 && point.ik_solutions == 0 && point.accepted == 0 && point.rejected == 0));
    assert_eq!(trace.events.iter().filter(|event|event.code == "no_ik").count(), 48);
    assert_eq!(trace.events.iter().filter(|event|event.code == "roll_stage").count(), 13);
}
