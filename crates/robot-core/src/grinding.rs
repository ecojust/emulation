//! Bounded TCP path construction with conservative swept-envelope certification.
//!
//! The certificate concerns the returned piecewise-linear joint trajectory and
//! the declared robot/tool envelopes against world-axis-aligned exclusion boxes.
//! It is not a self-collision, controller, calibration or dynamics certificate.
use crate::collision::{
    link_bounding_boxes, obb_intersects_danger_zone, validate_danger_zone, CollisionZone,
    OrientedBox,
};
use crate::configuration::get_configuration;
use crate::generic_kinematics::{
    forward_unchecked, generic_joints_within_limits, solve_task_unchecked, validate_generic_chain,
    GenericChain,
};
use crate::kinematics::{forward_kinematics, inverse_kinematics_cancellable, joints_within_limits};
use crate::math::{
    matrix_to_quaternion, multiply_matrices, norm, normalize_orientation, quaternion_distance_deg,
    quaternion_to_matrix, slerp_quaternion, sub, translation, IDENTITY,
};
use crate::model::get_robot_model;
use crate::types::{JointAngles, Mat4, MotionSample, Pose, Quaternion, RobConf, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

pub const MAX_TARGETS: usize = 256;
pub const MAX_RETURN_SAMPLES: usize = 8192;
pub const MAX_IK_CALLS: usize = 32768;
pub const MAX_INTERVAL_CHECKS: usize = 100000;
pub const MAX_CERT_DEPTH: usize = 12;
pub const TRANSLATION_STEP_MM: f64 = 2.;
pub const ORIENTATION_STEP_DEG: f64 = 1.;
pub const MAX_JOINT_STEP_DEG: f64 = 15.;
pub const FIXED_ORIENTATION_TOLERANCE_DEG: f64 = 0.1;
pub const SEARCH_BEAM_WIDTH: usize = 4;
pub const MAX_LEG_REFINEMENTS: usize = 3;

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "camelCase")]
pub struct GrindingBody {
    /// Number of completed root-to-flange chain steps (0 is the root frame).
    pub step_index: usize,
    pub center_mm: Vec3,
    pub half_size_mm: Vec3,
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum GrindingRobot {
    Abb {
        #[serde(rename = "modelId")]
        model_id: String,
    },
    Generic {
        chain: GenericChain,
        bodies: Vec<GrindingBody>,
    },
}
fn default_detours() -> bool {
    true
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "camelCase")]
pub struct GrindingRequest {
    pub robot: GrindingRobot,
    pub base_pose: Pose,
    pub tool_pose: Pose,
    pub tool_radius_mm: f64,
    pub start_joints: JointAngles,
    pub targets: Vec<Pose>,
    #[serde(default)]
    pub orientation: Option<Quaternion>,
    pub zones: Vec<CollisionZone>,
    pub clearance_mm: f64,
    pub speed_mm_per_second: f64,
    #[serde(default = "default_detours")]
    pub allow_detours: bool,
    #[serde(default)]
    pub auto_adjust: bool,
    #[serde(default)]
    pub auto_strategy: Option<String>,
    #[serde(default = "default_detours")]
    pub check_robot: bool,
    #[serde(default)]
    pub check_tool: bool,
    #[serde(default)]
    pub collision_meshes: Vec<crate::grinding_collision::GrindingCollisionMesh>,
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "camelCase")]
pub struct GrindingWaypoint {
    pub pose: Pose,
    pub joints: JointAngles,
    pub configuration: Option<RobConf>,
    pub target_index: Option<usize>,
    pub kind: String,
}
/// Diagnostic evidence describes the checks actually performed, including failed searches.
/// Event storage is bounded independently from exact per-target counters.
const MAX_DIAGNOSTIC_EVENTS: usize = 20_000;
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "camelCase")]
pub struct GrindingCollisionEvidence {
    pub kind: String,
    pub object_id: String,
    pub body_index: usize,
    pub body_kind: String,
    pub reason: String,
    pub padding_mm: f64,
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "camelCase")]
pub struct GrindingSelectedCandidate {
    pub joints: JointAngles,
    pub configuration: Option<RobConf>,
    pub roll_deg: f64,
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "camelCase")]
pub struct GrindingTargetDiagnostic {
    pub target_index: usize,
    pub position: Vec3,
    pub attempts: usize,
    pub ik_solutions: usize,
    pub accepted: usize,
    pub rejected: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub selected: Option<GrindingSelectedCandidate>,
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "camelCase")]
pub struct GrindingDiagnosticCandidate {
    pub target_index: usize,
    pub candidate_index: usize,
    pub roll_deg: f64,
    /// World TCP pose; diagnostic renderers use basePose to express robtarget coordinates.
    pub pose: Pose,
    pub joints: JointAngles,
    pub configuration: RobConf,
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "camelCase")]
pub struct GrindingDiagnosticEvent {
    pub stage: String,
    pub outcome: String,
    pub code: String,
    pub message: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub target_index: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub from_target_index: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub roll_deg: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub candidate_index: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub joints: Option<JointAngles>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub configuration: Option<RobConf>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub collision: Option<GrindingCollisionEvidence>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sample_t: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub from_candidate: Option<GrindingDiagnosticCandidate>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub to_candidate: Option<GrindingDiagnosticCandidate>,
}
impl GrindingDiagnosticEvent {
    fn new(stage: &str, outcome: &str, code: &str, message: &str) -> Self {
        Self { stage: stage.into(), outcome: outcome.into(), code: code.into(), message: message.into(),
            target_index: None, from_target_index: None, roll_deg: None, candidate_index: None,
            joints: None, configuration: None, collision: None, sample_t: None, from_candidate: None, to_candidate: None }
    }
    fn failure(stage: &str, error: &GrindingFailure) -> Self {
        let mut event = Self::new(stage, "rejected", &error.code, &error.message);
        event.target_index = error.failed_target;
        event.collision = error.collision.clone(); event.sample_t = error.sample_t;
        event
    }
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "camelCase")]
pub struct GrindingDiagnostics {
    pub version: usize,
    pub mode: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub auto_strategy: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub base_pose: Option<Pose>,
    pub clearance_mm: f64,
    pub checked_intervals: usize,
    pub ik_calls: usize,
    pub dropped_events: usize,
    pub targets: Vec<GrindingTargetDiagnostic>,
    pub events: Vec<GrindingDiagnosticEvent>,
}
impl GrindingDiagnostics {
    fn new(request: &GrindingRequest) -> Self {
        Self { version: 1, mode: if request.auto_adjust { "auto" } else { "fixed" }.into(),
            auto_strategy: request.auto_adjust.then(|| request.auto_strategy.clone().unwrap_or_else(|| "global".into())),
            base_pose: Some(request.base_pose),
            clearance_mm: request.clearance_mm, checked_intervals: 0, ik_calls: 0, dropped_events: 0,
            targets: request.targets.iter().enumerate().map(|(target_index, pose)| GrindingTargetDiagnostic {
                target_index, position: pose.position, attempts: 0, ik_solutions: 0, accepted: 0, rejected: 0, selected: None }).collect(),
            events: vec![] }
    }
    fn push(&mut self, event: GrindingDiagnosticEvent) {
        // Never overwrite an event already streamed to the UI. Reserve one
        // slot so a truncated search still retains its actual terminal cause.
        let terminal = event.stage == "result" && event.code != "selected";
        let limit = MAX_DIAGNOSTIC_EVENTS - usize::from(!terminal);
        if self.events.len() < limit { self.events.push(event); }
        else { self.dropped_events += 1; }
    }
}
/// Delta events with cumulative metadata. eventOffset is the full-event count
/// already delivered; concatenate events in callback order to reconstruct the log.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "camelCase")]
pub struct GrindingProgress {
    pub event_offset: usize,
    pub diagnostics: GrindingDiagnostics,
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "camelCase")]
pub struct GrindingSuccess {
    pub path: Vec<MotionSample>,
    pub waypoints: Vec<GrindingWaypoint>,
    pub duration_seconds: f64,
    pub length_mm: f64,
    pub orientation: Option<Quaternion>,
    pub checked_intervals: usize,
    pub warnings: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub diagnostics: Option<GrindingDiagnostics>,
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "camelCase")]
pub struct GrindingFailure {
    pub code: String,
    pub message: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub failed_target: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub diagnostics: Option<GrindingDiagnostics>,
    // Internal evidence follows the exact error through retries, never a stale last-hit cache.
    #[serde(skip)]
    collision: Option<GrindingCollisionEvidence>,
    #[serde(skip)]
    sample_t: Option<f64>,
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "status", rename_all = "snake_case")]
pub enum GrindingResult {
    Success(GrindingSuccess),
    Failure(GrindingFailure),
}
fn fail(code: &str, message: &str) -> GrindingFailure {
    GrindingFailure {
        code: code.into(),
        message: message.into(),
        failed_target: None, diagnostics: None, collision: None, sample_t: None,
    }
}
type Checked<T> = Result<T, GrindingFailure>;
fn cancelled() -> GrindingFailure {
    fail("cancelled", "路径规划已取消，未返回部分结果。")
}

fn pose_matrix(pose: &Pose) -> Checked<Mat4> {
    if pose
        .position
        .iter()
        .any(|x| !x.is_finite() || x.abs() > 1e6)
    {
        return Err(fail(
            "invalid_input",
            "位置必须是 ±1000000 mm 范围内的有限数值。",
        ));
    }
    let q = normalize_orientation(&pose.orientation).map_err(|m| fail("invalid_input", &m))?;
    let mut m = quaternion_to_matrix(&q).map_err(|m| fail("invalid_input", &m))?;
    for i in 0..3 {
        m[i * 4 + 3] = pose.position[i];
    }
    Ok(m)
}
fn matrix_pose(m: &Mat4) -> Pose {
    Pose {
        position: translation(m),
        orientation: matrix_to_quaternion(m),
    }
}
fn inverse(m: &Mat4) -> Mat4 {
    let mut out = IDENTITY;
    for r in 0..3 {
        for c in 0..3 {
            out[r * 4 + c] = m[c * 4 + r];
        }
        out[r * 4 + 3] = -(0..3).map(|k| out[r * 4 + k] * m[k * 4 + 3]).sum::<f64>();
    }
    out
}
fn point(m: &Mat4, p: &Vec3) -> Vec3 {
    std::array::from_fn(|r| m[r * 4 + 3] + (0..3).map(|k| m[r * 4 + k] * p[k]).sum::<f64>())
}
fn rotation(axis: &Vec3, degrees: f64) -> Mat4 {
    let [x, y, z] = *axis;
    let (s, c) = degrees.to_radians().sin_cos();
    let d = 1. - c;
    [
        c + x * x * d,
        x * y * d - z * s,
        x * z * d + y * s,
        0.,
        y * x * d + z * s,
        c + y * y * d,
        y * z * d - x * s,
        0.,
        z * x * d - y * s,
        z * y * d + x * s,
        c + z * z * d,
        0.,
        0.,
        0.,
        0.,
        1.,
    ]
}
fn transformed_box(m: &Mat4, center: Vec3, half: Vec3) -> Checked<OrientedBox> {
    OrientedBox::new(
        point(m, &center),
        std::array::from_fn(|i| [m[i], m[4 + i], m[8 + i]]),
        half,
    )
    .map_err(|m| fail("invalid_input", &m))
}

struct Context<'a> {
    request: &'a GrindingRequest,
    base: Mat4,
    base_inverse: Mat4,
    tool: Mat4,
    tool_inverse: Mat4,
    radius_bound: f64,
    speed_limits: [f64; 6],
    ik_calls: usize,
    checked_intervals: usize,
    collision: crate::grinding_collision::PreparedGrindingCollision,
    diagnostics: GrindingDiagnostics,
    progress: Option<&'a mut dyn FnMut(GrindingProgress)>,
    emitted_events: usize,
    progress_at: Instant,
}
impl<'a> Context<'a> {
    fn new<F: FnMut() -> bool>(request: &'a GrindingRequest, cancel: &mut F) -> Checked<Self> {
        if !(1..=MAX_TARGETS).contains(&request.targets.len())
            || request.zones.len() > 64
            || !request.clearance_mm.is_finite()
            || !(0. ..=1000.).contains(&request.clearance_mm)
            || !request.tool_radius_mm.is_finite()
            || !(0. ..=1000.).contains(&request.tool_radius_mm)
            || !request.speed_mm_per_second.is_finite()
            || !(1. ..=2000.).contains(&request.speed_mm_per_second)
        {
            return Err(fail(
                "invalid_input",
                "目标数量、禁入区数量、工具半径、安全间距或速度超出范围。",
            ));
        }
        if request.auto_strategy.as_ref().is_some_and(|strategy|
            !request.auto_adjust || !matches!(strategy.as_str(), "global" | "backtracking")) {
            return Err(fail("invalid_input", "自动搜索方案仅适用于自动规划，须选择 global 或 backtracking。"));
        }
        if request.auto_adjust && (!matches!(request.robot, GrindingRobot::Abb { .. }) || request.orientation.is_some()) {
            return Err(fail("invalid_input", "自动调整仅支持 ABB，且不能同时指定固定方向约束。"));
        }
        let base = pose_matrix(&request.base_pose)?;
        let tool = pose_matrix(&request.tool_pose)?;
        for target in &request.targets {
            pose_matrix(target)?;
        }
        if let Some(q) = request.orientation {
            let expected = normalize_orientation(&q).map_err(|m| fail("invalid_input", &m))?;
            for target in &request.targets {
                let actual = normalize_orientation(&target.orientation)
                    .map_err(|m| fail("invalid_input", &m))?;
                if quaternion_distance_deg(&expected, &actual) > 1e-5 {
                    return Err(fail(
                        "invalid_input",
                        "旧版统一方向参数与目标姿态不一致；不会覆盖输入目标。",
                    ));
                }
            }
        }
        let mut ids = std::collections::HashSet::new();
        for zone in &request.zones {
            if zone.id.trim().is_empty() || zone.id.len() > 128 || !ids.insert(&zone.id) {
                return Err(fail("invalid_input", "禁入区标识无效或重复。"));
            }
            validate_danger_zone(&zone.danger_zone()).map_err(|m| fail("invalid_input", &m))?;
        }
        let (reach, limits) = match &request.robot {
            GrindingRobot::Abb { model_id } => {
                let model = get_robot_model(model_id)
                    .ok_or_else(|| fail("invalid_input", "不支持的机器人型号。"))?;
                if !joints_within_limits(&model, &request.start_joints) {
                    return Err(fail("joint_limit", "起点关节超出限位。"));
                }
                let boxes = link_bounding_boxes(model_id, &[0.; 6])
                    .map_err(|m| fail("invalid_input", &m))?;
                let reach = 2.
                    * model
                        .dh
                        .iter()
                        .map(|row| row.a_mm.hypot(row.d_mm))
                        .sum::<f64>()
                    + boxes
                        .iter()
                        .map(|b| norm(&b.center_mm()) + norm(&b.half_size_mm()))
                        .fold(0., f64::max);
                (reach, model.limits.map(|l| l.max_speed_deg))
            }
            GrindingRobot::Generic { chain, bodies } => {
                validate_generic_chain(chain).map_err(|m| fail("invalid_input", &m))?;
                if !generic_joints_within_limits(chain, &request.start_joints) {
                    return Err(fail("joint_limit", "起点关节超出限位。"));
                }
                if bodies.is_empty()
                    || bodies.len() > 128
                    || bodies.iter().any(|b| {
                        b.step_index > chain.steps.len()
                            || b.center_mm
                                .iter()
                                .any(|x| !x.is_finite() || x.abs() > 100000.)
                            || b.half_size_mm
                                .iter()
                                .any(|x| !x.is_finite() || *x <= 0. || *x > 100000.)
                    })
                {
                    return Err(fail(
                        "invalid_input",
                        "需要完整有效的已加载机器人几何包络。",
                    ));
                }
                let mut stages = [false; 7];
                for body in bodies {
                    let stage = chain.steps[..body.step_index]
                        .iter()
                        .filter(|s| s.joint_index.is_some())
                        .count();
                    stages[stage] = true;
                }
                if stages.iter().any(|present| !*present) {
                    return Err(fail(
                        "invalid_input",
                        "机器人包络必须覆盖基座和全部六个运动轴。",
                    ));
                }
                let reach = chain
                    .steps
                    .iter()
                    .map(|s| norm(&translation(&s.origin)))
                    .sum::<f64>()
                    + bodies
                        .iter()
                        .map(|b| norm(&b.center_mm) + norm(&b.half_size_mm))
                        .fold(0., f64::max);
                (reach, chain.limits.map(|l| l.max_speed_deg))
            }
        };
        Ok(Self {
            request,
            base,
            base_inverse: inverse(&base),
            tool,
            tool_inverse: inverse(&tool),
            radius_bound: reach
                + norm(&request.tool_pose.position)
                + 3_f64.sqrt() * request.tool_radius_mm.max(1e-6),
            speed_limits: limits,
            ik_calls: 0,
            checked_intervals: 0,
            diagnostics: GrindingDiagnostics::new(request),
            progress: None, emitted_events: 0, progress_at: Instant::now(),
            collision: crate::grinding_collision::PreparedGrindingCollision::new(&request.collision_meshes,cancel).map_err(|m| fail(if m.contains("已取消") {"cancelled"} else {"invalid_input"}, &m))?,
        })
    }
    fn record(&mut self, event: GrindingDiagnosticEvent) {
        let force = self.diagnostics.events.len() < MAX_DIAGNOSTIC_EVENTS - 1 &&
            (event.stage == "start" || matches!(event.code.as_str(), "roll_stage" | "select_first" | "connection_attempt"));
        self.diagnostics.push(event);
        self.flush_progress(force);
    }
    fn record_edge_event(&mut self, event: GrindingDiagnosticEvent, record_pair: bool) {
        if record_pair { self.record(event); }
        else {
            self.diagnostics.dropped_events += 1;
            self.flush_progress(false);
        }
    }
    fn flush_progress(&mut self, force: bool) {
        if self.progress.is_none() { return; }
        let pending = self.diagnostics.events.len() - self.emitted_events;
        if !force && pending < 128 && self.progress_at.elapsed() < Duration::from_millis(100) { return; }
        self.diagnostics.ik_calls = self.ik_calls;
        self.diagnostics.checked_intervals = self.checked_intervals;
        loop {
            let end = (self.emitted_events + 128).min(self.diagnostics.events.len());
            let diagnostics = GrindingDiagnostics {
                version: self.diagnostics.version, mode: self.diagnostics.mode.clone(),
                auto_strategy: self.diagnostics.auto_strategy.clone(), base_pose: self.diagnostics.base_pose,
                clearance_mm: self.diagnostics.clearance_mm, ik_calls: self.ik_calls,
                checked_intervals: self.checked_intervals, dropped_events: self.diagnostics.dropped_events,
                targets: self.diagnostics.targets.clone(), events: self.diagnostics.events[self.emitted_events..end].to_vec(),
            };
            self.progress.as_mut().unwrap()(GrindingProgress { event_offset: self.emitted_events, diagnostics });
            self.emitted_events = end;
            if end == self.diagnostics.events.len() { break; }
        }
        self.progress_at = Instant::now();
    }
    fn tcp<F: FnMut() -> bool>(&self, q: &JointAngles, cancel: &mut F) -> Checked<Pose> {
        if cancel() {
            return Err(cancelled());
        }
        let flange = match &self.request.robot {
            GrindingRobot::Abb { model_id } => {
                let model = get_robot_model(model_id).unwrap();
                forward_kinematics(&model, q)
                    .map_err(|m| fail("invalid_input", &m))?
                    .frames[6]
            }
            GrindingRobot::Generic { chain, .. } => {
                forward_unchecked(chain, q, cancel)
                    .map_err(|_| cancelled())?
                    .transform
            }
        };
        Ok(matrix_pose(&multiply_matrices(
            &multiply_matrices(&self.base, &flange),
            &self.tool,
        )))
    }
    fn config(&self, q: &JointAngles) -> Checked<Option<RobConf>> {
        match &self.request.robot {
            GrindingRobot::Abb { model_id } => {
                let model = get_robot_model(model_id).unwrap();
                let fk = forward_kinematics(&model, q).map_err(|m| fail("invalid_input", &m))?;
                let result = get_configuration(&model, q, &fk);
                if result.singular {
                    Err(fail("singular_path", "路径进入奇异区域，未生成连续路径。"))
                } else {
                    Ok(result.configuration)
                }
            }
            _ => Ok(None),
        }
    }
    fn ik_candidates<F: FnMut() -> bool>(
        &mut self,
        pose: &Pose,
        seed: &JointAngles,
        explore: bool,
        cancel: &mut F,
    ) -> Checked<Vec<JointAngles>> {
        if cancel() {
            return Err(cancelled());
        }
        let base_tcp = matrix_pose(&multiply_matrices(&self.base_inverse, &pose_matrix(pose)?));
        let target = matrix_pose(&multiply_matrices(
            &pose_matrix(&base_tcp)?,
            &self.tool_inverse,
        ));
        let mut candidates = Vec::new();
        match &self.request.robot {
            GrindingRobot::Abb { model_id } => {
                self.ik_calls += 1;
                if self.ik_calls > MAX_IK_CALLS {
                    return Err(fail(
                        "resource_limit",
                        "路径搜索达到逆解预算，未返回部分路径。",
                    ));
                }
                let model = get_robot_model(model_id).unwrap();
                let conf = self
                    .config(seed)?
                    .ok_or_else(|| fail("singular_path", "起点没有有效机器人配置。"))?;
                // cf1/cf4/cf6 are quadrant counters, not branch identities. Crossing
                // 0/90 degrees smoothly must not be mistaken for a wrist flip.
                candidates = inverse_kinematics_cancellable(&model, &target, seed, &mut *cancel)
                    .map_err(|_| cancelled())?
                    .into_iter()
                    .filter(|s| s.configuration[3] == conf[3])
                    .map(|s| s.joints)
                    .collect();
            }
            GrindingRobot::Generic { chain, .. } => {
                let mut seeds = vec![*seed];
                if explore {
                    for axis in 0..6 {
                        for offset in [-10., 10.] {
                            let mut next = *seed;
                            next[axis] = (next[axis] + offset)
                                .clamp(chain.limits[axis].min_deg, chain.limits[axis].max_deg);
                            seeds.push(next);
                        }
                    }
                }
                for trial in seeds {
                    if cancel() {
                        return Err(cancelled());
                    }
                    self.ik_calls += 1;
                    if self.ik_calls > MAX_IK_CALLS {
                        return Err(fail(
                            "resource_limit",
                            "路径搜索达到逆解预算，未返回部分路径。",
                        ));
                    }
                    if let Some(q) = solve_task_unchecked(
                        chain,
                        &base_tcp,
                        &trial,
                        Some(&self.tool),
                        false,
                        cancel,
                    )
                    .map_err(|_| cancelled())?
                    {
                        if !candidates.iter().any(|old| same_joints(old, &q)) {
                            candidates.push(q);
                        }
                    }
                }
            }
        }
        let had_candidates = !candidates.is_empty();
        candidates.retain(|q| {
            q.iter()
                .zip(seed)
                .all(|(a, b)| (a - b).abs() <= MAX_JOINT_STEP_DEG + 1e-8)
        });
        if had_candidates && candidates.is_empty() {
            return Err(fail(
                "configuration_change",
                "相邻采样关节变化超过15°，需要细化路径。",
            ));
        }
        candidates.sort_by(|a, b| {
            joint_cost(seed, a)
                .total_cmp(&joint_cost(seed, b))
                .then_with(|| compare_joints(a, b))
        });
        if candidates.is_empty() {
            return Err(fail(
                "unreachable",
                "未找到保持目标姿态且连续的逆解，不能跳换关节分支。",
            ));
        }
        Ok(candidates)
    }
    fn boxes<F: FnMut() -> bool>(
        &self,
        q: &JointAngles,
        cancel: &mut F,
    ) -> Checked<Vec<OrientedBox>> {
        if cancel() {
            return Err(cancelled());
        }
        let (mut boxes, flange) = match &self.request.robot {
            GrindingRobot::Abb { model_id } => {
                let source =
                    link_bounding_boxes(model_id, q).map_err(|m| fail("invalid_input", &m))?;
                let boxes = source
                    .iter()
                    .map(|b| {
                        let axes = b.axes();
                        let m = [
                            axes[0][0],
                            axes[1][0],
                            axes[2][0],
                            b.center_mm()[0],
                            axes[0][1],
                            axes[1][1],
                            axes[2][1],
                            b.center_mm()[1],
                            axes[0][2],
                            axes[1][2],
                            axes[2][2],
                            b.center_mm()[2],
                            0.,
                            0.,
                            0.,
                            1.,
                        ];
                        transformed_box(
                            &multiply_matrices(&self.base, &m),
                            [0.; 3],
                            b.half_size_mm(),
                        )
                    })
                    .collect::<Checked<Vec<_>>>()?;
                (
                    boxes,
                    forward_kinematics(&get_robot_model(model_id).unwrap(), q)
                        .map_err(|m| fail("invalid_input", &m))?
                        .frames[6],
                )
            }
            GrindingRobot::Generic { chain, bodies } => {
                let mut frames = vec![IDENTITY];
                let mut m = IDENTITY;
                for step in &chain.steps {
                    if cancel() {
                        return Err(cancelled());
                    }
                    m = multiply_matrices(&m, &step.origin);
                    if let Some(j) = step.joint_index {
                        m = multiply_matrices(&m, &rotation(&step.axis, q[j]));
                    }
                    frames.push(m);
                }
                let boxes = bodies
                    .iter()
                    .map(|b| {
                        transformed_box(
                            &multiply_matrices(&self.base, &frames[b.step_index]),
                            b.center_mm,
                            b.half_size_mm,
                        )
                    })
                    .collect::<Checked<Vec<_>>>()?;
                (boxes, m)
            }
        };
        let offset = self.request.tool_pose.position;
        let radius = self.request.tool_radius_mm.max(1e-6);
        boxes.push(transformed_box(
            &multiply_matrices(&self.base, &flange),
            offset.map(|x| x / 2.),
            offset.map(|x| x.abs() / 2. + radius),
        )?);
        Ok(boxes)
    }
    fn inspect<F: FnMut() -> bool>(&self, boxes: &[OrientedBox], padding: f64, cancel: &mut F) -> Checked<Option<GrindingCollisionEvidence>> {
        let tool_index = boxes.len().saturating_sub(1);
        for (body_index, b) in boxes.iter().enumerate() {
            if cancel() { return Err(cancelled()); }
            let expanded = OrientedBox::new(b.center_mm(), b.axes(), b.half_size_mm().map(|v| v + padding))
                .map_err(|m| fail("invalid_input", &m))?;
            for z in self.request.zones.iter().filter(|z| z.enabled) {
                if obb_intersects_danger_zone(&expanded, &z.danger_zone()).map_err(|m| fail("invalid_input", &m))? {
                    return Ok(Some(GrindingCollisionEvidence { kind: "zone".into(), object_id: z.id.clone(), body_index,
                        body_kind: if body_index == tool_index { "tool" } else { "robot" }.into(), reason: "hit".into(), padding_mm: padding }));
                }
            }
        }
        let first = if self.request.check_robot { 0 } else { tool_index };
        let end = if self.request.check_tool { boxes.len() } else { tool_index };
        let contact = self.collision.inspect(&boxes[first..end], padding, cancel)
            .map_err(|m| fail(if m.contains("已取消") {"cancelled"} else {"invalid_input"}, &m))?;
        Ok(contact.map(|hit| {
            let body_index = first + hit.body_index;
            GrindingCollisionEvidence { kind: "model".into(), object_id: hit.object_id, body_index,
                body_kind: if body_index == tool_index { "tool" } else { "robot" }.into(), reason: hit.reason, padding_mm: padding }
        }))
    }
    fn clear<F: FnMut() -> bool>(&self, boxes: &[OrientedBox], padding: f64, cancel: &mut F) -> Checked<bool> {
        self.inspect(boxes, padding, cancel).map(|contact| contact.is_none())
    }
    /// L*sum(|dq|)/2 bounds every point's displacement from the midpoint of a
    /// joint-linear interval. Inflating each OBB by this radius contains its
    /// entire swept body, including rotation; endpoint-only tests cannot do so.
    fn certify<F: FnMut() -> bool>(
        &mut self,
        a: &JointAngles,
        b: &JointAngles,
        depth: usize,
        expected: Option<(&Quaternion, &Quaternion)>,
        cancel: &mut F,
    ) -> Checked<()> {
        self.certify_with_configuration(a, b, depth, expected, true, cancel)
    }
    // Direct joint jogging can cross a Cartesian singularity/configuration
    // boundary. Its swept bodies still require the same collision certificate.
    fn certify_with_configuration<F: FnMut() -> bool>(
        &mut self,
        a: &JointAngles,
        b: &JointAngles,
        depth: usize,
        expected: Option<(&Quaternion, &Quaternion)>,
        check_configuration: bool,
        cancel: &mut F,
    ) -> Checked<()> {
        if cancel() {
            return Err(cancelled());
        }
        self.checked_intervals += 1;
        if self.checked_intervals > MAX_INTERVAL_CHECKS {
            return Err(fail(
                "resource_limit",
                "连续包络检查达到预算，不能确认路径安全。",
            ));
        }
        let mid = std::array::from_fn(|i| (a[i] + b[i]) / 2.);
        let boxes = self.boxes(&mid, cancel)?;
        let sweep = self.radius_bound
            * a.iter()
                .zip(b)
                .map(|(x, y)| (x - y).to_radians().abs())
                .sum::<f64>()
            / 2.;
        let expected_mid = expected.map(|(a, b)| slerp_quaternion(a, b, 0.5));
        if check_configuration && matches!(self.request.robot, GrindingRobot::Abb { .. }) {
            if self.config(&mid)?.map(|q| q[3]) != self.config(a)?.map(|q| q[3]) {
                return Err(fail(
                    "configuration_change",
                    "关节插值跨越机器人分支，未生成路径。",
                ));
            }
        }
        let orientation_clear = if let Some((expected_a, expected_b)) = expected {
            let error = quaternion_distance_deg(
                &self.tcp(&mid, cancel)?.orientation,
                &expected_mid.unwrap(),
            );
            if error > FIXED_ORIENTATION_TOLERANCE_DEG + 1e-8 {
                return Err(fail(
                    "orientation_tolerance",
                    "关节插值偏离目标姿态插值超过0.1°，需要细化路径。",
                ));
            }
            error
                + a.iter().zip(b).map(|(x, y)| (x - y).abs()).sum::<f64>() / 2.
                + quaternion_distance_deg(expected_a, expected_b) / 2.
                <= FIXED_ORIENTATION_TOLERANCE_DEG
        } else {
            true
        };
        if orientation_clear && self.clear(&boxes, self.request.clearance_mm + sweep + 1e-7, cancel)? {
            return Ok(());
        }
        if let Some(contact) = self.inspect(&boxes, self.request.clearance_mm, cancel)? {
            let body = if contact.body_kind == "tool" { "工具包络".into() } else { format!("机器人包络 #{}", contact.body_index + 1) };
            let object = if contact.kind == "zone" { "禁入区" } else { "模型" };
            let message = if contact.reason == "uncertain" {
                format!("{}与{} {} 的内外关系无法确定（开放网格或射线判定不一致），不能确认间距 {} mm。", body, object, contact.object_id, contact.padding_mm)
            } else {
                format!("{}（含安全间距 {} mm）与{} {} 相交或包含；这是保守包络判定。", body, contact.padding_mm, object, contact.object_id)
            };
            let mut error = fail(if contact.reason == "uncertain" { "uncertain" } else { "collision" }, &message);
            error.collision = Some(contact);
            return Err(error);
        }
        if depth >= MAX_CERT_DEPTH {
            return Err(fail(
                "uncertain",
                "连续运动包络或姿态插值无法在检查精度内完成验证，未生成路径。",
            ));
        }
        self.certify_with_configuration(
            a,
            &mid,
            depth + 1,
            expected.map(|(qa, _)| (qa, expected_mid.as_ref().unwrap())),
            check_configuration,
            cancel,
        )?;
        self.certify_with_configuration(
            &mid,
            b,
            depth + 1,
            expected.map(|(_, qb)| (expected_mid.as_ref().unwrap(), qb)),
            check_configuration,
            cancel,
        )
    }
    fn legs<F: FnMut() -> bool>(
        &mut self,
        start: JointAngles,
        target: Pose,
        explore: bool,
        cancel: &mut F,
    ) -> Checked<Vec<Leg>> {
        let origin = self.tcp(&start, cancel)?;
        let length = norm(&sub(&target.position, &origin.position));
        let angle = quaternion_distance_deg(&origin.orientation, &target.orientation);
        let initial = (length / TRANSLATION_STEP_MM)
            .ceil()
            .max((angle / ORIENTATION_STEP_DEG).ceil())
            .max(1.) as usize;
        let mut last_error = fail("unreachable", "未找到连续运动。");
        for refinement in 0..=MAX_LEG_REFINEMENTS {
            let count = initial.saturating_mul(1 << refinement);
            if count >= MAX_RETURN_SAMPLES {
                return Err(fail("sample_limit", "单段路径超过采样上限。"));
            }
            match self
                .legs_at_resolution(start, origin, target, length, angle, count, explore, cancel)
            {
                Ok(legs) => return Ok(legs),
                Err(error)
                    if matches!(
                        error.code.as_str(),
                        "orientation_tolerance" | "configuration_change"
                    ) =>
                {
                    last_error = error
                }
                Err(error) => return Err(error),
            }
        }
        Err(last_error)
    }
    #[allow(clippy::too_many_arguments)]
    fn legs_at_resolution<F: FnMut() -> bool>(
        &mut self,
        start: JointAngles,
        origin: Pose,
        target: Pose,
        length: f64,
        angle: f64,
        count: usize,
        explore: bool,
        cancel: &mut F,
    ) -> Checked<Vec<Leg>> {
        let mut beam = vec![Leg {
            samples: Vec::with_capacity(count),
            duration: (length / self.request.speed_mm_per_second)
                .max(angle / 500.)
                .max(0.001),
            length,
            cost: length * 0.01,
        }];
        for index in 1..=count {
            if cancel() {
                return Err(cancelled());
            }
            let t = index as f64 / count as f64;
            let wanted = Pose {
                position: std::array::from_fn(|i| {
                    origin.position[i] + t * (target.position[i] - origin.position[i])
                }),
                orientation: slerp_quaternion(&origin.orientation, &target.orientation, t),
            };
            let previous_orientation = slerp_quaternion(
                &origin.orientation,
                &target.orientation,
                (index - 1) as f64 / count as f64,
            );
            let mut next = Vec::new();
            let mut error = fail("unreachable", "未找到连续运动。");
            for state in &beam {
                let previous = state.samples.last().map(|s| s.joints).unwrap_or(start);
                let candidates = match self.ik_candidates(&wanted, &previous, explore, cancel) {
                    Ok(candidates) => candidates,
                    Err(e) if retryable(&e) => {
                        error = e;
                        continue;
                    }
                    Err(e) => return Err(e),
                };
                let mut accepted = 0;
                for q in candidates {
                    match self.certify(
                        &previous,
                        &q,
                        0,
                        Some((&previous_orientation, &wanted.orientation)),
                        cancel,
                    ) {
                        Ok(()) => (),
                        Err(e) if retryable(&e) => {
                            error = e;
                            continue;
                        }
                        Err(e) => return Err(e),
                    }
                    let actual = self.tcp(&q, cancel)?;
                    if norm(&sub(&actual.position, &wanted.position)) > 0.002
                        || quaternion_distance_deg(&actual.orientation, &wanted.orientation) > 0.002
                    {
                        error = fail("unreachable", "实际TCP未达到输入位姿精度，未生成路径。");
                        continue;
                    }
                    let mut child = state.clone();
                    for j in 0..6 {
                        child.duration = child
                            .duration
                            .max((q[j] - previous[j]).abs() / self.speed_limits[j] * count as f64);
                    }
                    if !child.duration.is_finite() {
                        return Err(fail(
                            "invalid_input",
                            "关节速度产生非有限运动时间，未生成路径。",
                        ));
                    }
                    child.cost += joint_cost(&previous, &q);
                    child.samples.push(MotionSample {
                        t,
                        pose: actual,
                        joints: q,
                    });
                    next.push(child);
                    accepted += 1;
                    if accepted == SEARCH_BEAM_WIDTH {
                        break;
                    }
                }
            }
            next.sort_by(|a, b| {
                a.cost.total_cmp(&b.cost).then_with(|| {
                    compare_joints(
                        &a.samples.last().unwrap().joints,
                        &b.samples.last().unwrap().joints,
                    )
                })
            });
            let mut distinct: Vec<Leg> = Vec::new();
            for state in next {
                if !distinct.iter().any(|s| {
                    same_joints(
                        &s.samples.last().unwrap().joints,
                        &state.samples.last().unwrap().joints,
                    )
                }) {
                    distinct.push(state);
                    if distinct.len() == SEARCH_BEAM_WIDTH {
                        break;
                    }
                }
            }
            if distinct.is_empty() {
                error.sample_t = Some(t);
                return Err(error);
            }
            beam = distinct;
        }
        Ok(beam)
    }
}
#[derive(Clone)]
struct Leg {
    samples: Vec<MotionSample>,
    duration: f64,
    length: f64,
    cost: f64,
}
fn same_joints(a: &JointAngles, b: &JointAngles) -> bool {
    a.iter().zip(b).all(|(a, b)| (a - b).abs() <= 0.001)
}
fn compare_joints(a: &JointAngles, b: &JointAngles) -> std::cmp::Ordering {
    a.iter()
        .zip(b)
        .map(|(a, b)| a.total_cmp(b))
        .find(|order| *order != std::cmp::Ordering::Equal)
        .unwrap_or(std::cmp::Ordering::Equal)
}
fn joint_cost(a: &JointAngles, b: &JointAngles) -> f64 {
    a.iter()
        .zip(b)
        .enumerate()
        .map(|(i, (a, b))| (a - b).abs() * if i >= 3 { 1.5 } else { 1. })
        .sum()
}
fn retryable(error: &GrindingFailure) -> bool {
    matches!(
        error.code.as_str(),
        "collision"
            | "uncertain"
            | "unreachable"
            | "configuration_change"
            | "singular_path"
            | "orientation_tolerance"
            | "sample_limit"
    )
}

pub fn plan_grinding_cancellable<F: FnMut() -> bool>(request: &GrindingRequest, mut cancel: F) -> GrindingResult {
    grinding_result(run(request, &mut cancel, None))
}
pub fn plan_grinding_cancellable_with_progress<F: FnMut() -> bool, P: FnMut(GrindingProgress)>(
    request: &GrindingRequest, mut cancel: F, mut progress: P,
) -> GrindingResult {
    grinding_result(run(request, &mut cancel, Some(&mut progress)))
}
fn grinding_result(result: Checked<GrindingSuccess>) -> GrindingResult {
    match result {
        Ok(value) => GrindingResult::Success(value),
        Err(mut error) => {
            if error.code == "sample_limit" {
                error.code = "resource_limit".into();
            }
            GrindingResult::Failure(error)
        }
    }
}
pub fn plan_grinding(request: &GrindingRequest, cancel: &AtomicBool) -> GrindingResult {
    plan_grinding_cancellable(request, || cancel.load(Ordering::Relaxed))
}
#[derive(Clone)]
struct SearchState {
    current: JointAngles,
    path: Vec<MotionSample>,
    waypoints: Vec<GrindingWaypoint>,
    duration: f64,
    length: f64,
    cost: f64,
    used_detour: bool,
}
fn prune_states(mut states: Vec<SearchState>) -> Vec<SearchState> {
    states.sort_by(|a, b| {
        a.cost
            .total_cmp(&b.cost)
            .then_with(|| compare_joints(&a.current, &b.current))
    });
    let mut kept: Vec<SearchState> = Vec::new();
    for state in states {
        if !kept
            .iter()
            .any(|other| same_joints(&other.current, &state.current))
        {
            kept.push(state);
            if kept.len() == SEARCH_BEAM_WIDTH {
                break;
            }
        }
    }
    kept
}
fn routes(request: &GrindingRequest, start: Pose, target: Pose, explore: bool) -> Vec<Vec<Pose>> {
    let mut routes = vec![vec![target]];
    if !explore || !request.allow_detours || !request.zones.iter().any(|z| z.enabled) {
        return routes;
    }
    for extra in [25., 75.] {
        for axis in 0..3 {
            for sign in [-1., 1.] {
                let edge = request
                    .zones
                    .iter()
                    .filter(|z| z.enabled)
                    .map(|z| z.center_mm[axis] + sign * z.size_mm[axis] / 2.)
                    .fold(
                        if sign < 0. {
                            f64::INFINITY
                        } else {
                            f64::NEG_INFINITY
                        },
                        |a, b| if sign < 0. { a.min(b) } else { a.max(b) },
                    );
                let plane = edge + sign * (request.tool_radius_mm + request.clearance_mm + extra);
                let mut p1 = start;
                p1.position[axis] = plane;
                // Transfer orientations follow the endpoint interpolation; input target is untouched.
                p1.orientation = slerp_quaternion(&start.orientation, &target.orientation, 1. / 3.);
                let mut p2 = target;
                p2.position[axis] = plane;
                p2.orientation = slerp_quaternion(&start.orientation, &target.orientation, 2. / 3.);
                if [p1, p2]
                    .iter()
                    .all(|p| p.position.iter().all(|x| x.is_finite() && x.abs() <= 1e6))
                {
                    routes.push(vec![p1, p2, target]);
                }
            }
        }
    }
    routes
}
fn search<F: FnMut() -> bool>(
    context: &mut Context,
    initial: &SearchState,
    explore: bool,
    cancel: &mut F,
) -> Checked<SearchState> {
    let mut beam = vec![initial.clone()];
    for target_index in 0..context.request.targets.len() {
        let input = context.request.targets[target_index];
        let target = Pose {
            position: input.position,
            orientation: normalize_orientation(&input.orientation)
                .map_err(|m| fail("invalid_input", &m))?,
        };
        let mut next = Vec::new();
        let mut failure = fail("unreachable", "有界搜索未找到保留全部目标位姿的连续路径。");
        for state in &beam {
            let start = context.tcp(&state.current, cancel)?;
            for route in routes(context.request, start, target, explore) {
                let mut origin = start;
                let mut estimate = state.path.len();
                for pose in &route {
                    estimate += (norm(&sub(&pose.position, &origin.position)) / TRANSLATION_STEP_MM)
                        .ceil()
                        .max(
                            (quaternion_distance_deg(&origin.orientation, &pose.orientation)
                                / ORIENTATION_STEP_DEG)
                                .ceil(),
                        )
                        .max(1.) as usize;
                    origin = *pose;
                }
                if estimate > MAX_RETURN_SAMPLES {
                    failure = fail("sample_limit", "整条路径超过采样上限，未返回部分结果。");
                    continue;
                }
                let detour = route.len() > 1;
                let mut partial = vec![state.clone()];
                for (route_index, pose) in route.iter().enumerate() {
                    let mut children = Vec::new();
                    for prefix in &partial {
                        context.diagnostics.targets[target_index].attempts += 1;
                        let legs = match context.legs(prefix.current, *pose, explore, cancel) {
                            Ok(legs) => {
                                let mut event = GrindingDiagnosticEvent::new("connection", "passed", "connection_clear",
                                    &format!("第 {} 点的{}连接通过，得到 {} 个连续结果；固定姿态模式直接求解插值采样，不独立枚举端点。", target_index + 1, if detour { "绕行分段" } else { "直线" }, legs.len()));
                                event.target_index = Some(target_index); event.from_target_index = target_index.checked_sub(1);
                                context.record(event); legs
                            }
                            Err(mut error) => {
                                error.failed_target = Some(target_index);
                                let mut event = GrindingDiagnosticEvent::failure("connection", &error);
                                event.from_target_index = target_index.checked_sub(1);
                                event.message = format!("第 {} 点的{}连接失败：{}", target_index + 1, if detour { "绕行分段" } else { "直线" }, error.message);
                                context.record(event);
                                if !retryable(&error) { return Err(error); }
                                failure = error; continue;
                            }
                        };
                        for leg in legs {
                            if prefix.path.len() + leg.samples.len() > MAX_RETURN_SAMPLES {
                                failure =
                                    fail("sample_limit", "整条路径超过采样上限，未返回部分结果。");
                                continue;
                            }
                            let mut child = prefix.clone();
                            let endpoint = leg.samples.last().unwrap();
                            child.current = endpoint.joints;
                            child.waypoints.push(GrindingWaypoint {
                                pose: *pose,
                                joints: endpoint.joints,
                                configuration: context.config(&endpoint.joints)?,
                                target_index: if route_index == route.len() - 1 {
                                    Some(target_index)
                                } else {
                                    None
                                },
                                kind: if !detour && target_index > 0 {
                                    "process"
                                } else {
                                    "transfer"
                                }
                                .into(),
                            });
                            for mut sample in leg.samples {
                                sample.t = child.duration + sample.t * leg.duration;
                                child.path.push(sample);
                            }
                            child.duration += leg.duration;
                            child.length += leg.length;
                            child.cost += leg.cost;
                            child.used_detour |= detour;
                            if !child.duration.is_finite()
                                || !child.length.is_finite()
                                || !child.cost.is_finite()
                            {
                                return Err(fail(
                                    "resource_limit",
                                    "累计路径长度或时间超过数值范围。",
                                ));
                            }
                            children.push(child);
                        }
                    }
                    partial = prune_states(children);
                    if partial.is_empty() {
                        break;
                    }
                }
                next.extend(partial);
                // Keep memory bounded while still comparing every deterministic route.
                next = prune_states(next);
                if target_index + 1 == context.request.targets.len() && !next.is_empty() {
                    return Ok(next.remove(0));
                }
            }
        }
        if next.is_empty() {
            failure.failed_target = Some(target_index);
            return Err(failure);
        }
        beam = prune_states(next);
    }
    beam.into_iter()
        .next()
        .ok_or_else(|| fail("unreachable", "未找到完整路径。"))
}
fn roll_pose(pose: &Pose, roll: f64) -> Checked<Pose> {
    Ok(Pose { position: pose.position, orientation: matrix_to_quaternion(&multiply_matrices(
        &quaternion_to_matrix(&pose.orientation).map_err(|m| fail("invalid_input", &m))?,
        &rotation(&[0., 0., 1.], roll),
    )) })
}
/// Endpoint alternatives are never pruned by branch or by a beam width. A node
/// includes actual joint turns, so equivalent TCP poses remain distinct nodes.
const MAX_AUTO_GRAPH_CHECKS: usize = 5_000_000;
#[derive(Clone)]
struct AutoCandidate {
    pose: Pose,
    joints: JointAngles,
    configuration: RobConf,
    roll: f64,
    candidate_index: usize,
}
impl AutoCandidate {
    fn diagnostic(&self, target_index: usize) -> GrindingDiagnosticCandidate {
        GrindingDiagnosticCandidate { target_index, candidate_index: self.candidate_index,
            roll_deg: self.roll, pose: self.pose, joints: self.joints, configuration: self.configuration }
    }
}
fn candidate_event(stage: &str, outcome: &str, code: &str, message: &str,
    from: Option<(usize, &AutoCandidate)>, to: (usize, &AutoCandidate)) -> GrindingDiagnosticEvent {
    let mut event = GrindingDiagnosticEvent::new(stage, outcome, code, message);
    event.target_index = Some(to.0); event.roll_deg = Some(to.1.roll);
    event.candidate_index = Some(to.1.candidate_index); event.joints = Some(to.1.joints);
    event.configuration = Some(to.1.configuration); event.to_candidate = Some(to.1.diagnostic(to.0));
    if let Some((index, candidate)) = from { event.from_target_index = Some(index); event.from_candidate = Some(candidate.diagnostic(index)); }
    event
}
type AutoEdge = (usize, usize, usize); // target layer, parent index, child index

fn add_auto_candidates<F: FnMut() -> bool>(
    context: &mut Context,
    layers: &mut [Vec<AutoCandidate>],
    failures: &mut [GrindingFailure],
    new_rolls: &[f64],
    cancel: &mut F,
) -> Checked<()> {
    let model = match &context.request.robot {
        GrindingRobot::Abb { model_id } => get_robot_model(model_id).unwrap(),
        _ => return Err(fail("invalid_input", "自动调整 robconf 目前仅支持 ABB。")),
    };
    for (index, layer) in layers.iter_mut().enumerate() {
        for &roll in new_rolls {
            if cancel() { return Err(cancelled()); }
            let pose = if roll == 0. {
                context.request.targets[index]
            } else { roll_pose(&context.request.targets[index], roll)? };
            let target = matrix_pose(&multiply_matrices(
                &multiply_matrices(&context.base_inverse, &pose_matrix(&pose)?), &context.tool_inverse));
            context.ik_calls += 1;
            if context.ik_calls > MAX_IK_CALLS {
                return Err(fail("resource_limit", "路径搜索达到逆解预算，未返回部分路径。"));
            }
            // Same complete analytic IK enumeration as the endpoint inspector.
            context.diagnostics.targets[index].attempts += 1;
            let solutions = inverse_kinematics_cancellable(&model, &target,
                &context.request.start_joints, &mut *cancel).map_err(|_| cancelled())?;
            context.diagnostics.targets[index].ik_solutions += solutions.len();
            let mut event = GrindingDiagnosticEvent::new("ik", if solutions.is_empty() { "rejected" } else { "info" },
                if solutions.is_empty() { "no_ik" } else { "ik_solutions" },
                &format!("第 {} 点 RZ {}°：枚举得到 {} 个限位内有效逆解，随后逐个检查包络。", index + 1, roll, solutions.len()));
            event.target_index = Some(index); event.roll_deg = Some(roll); context.record(event);
            for (candidate_index, solution) in solutions.into_iter().enumerate() {
                if cancel() { return Err(cancelled()); }
                let check = if layer.iter().any(|old| same_joints(&old.joints, &solution.joints)) {
                    Err(fail("duplicate", "与已保留的实际关节解重复，合并候选。"))
                } else {
                    context.certify(&solution.joints, &solution.joints, 0, None, cancel).and_then(|()| {
                        let actual = context.tcp(&solution.joints, cancel)?;
                        if norm(&sub(&actual.position, &pose.position)) > 0.002
                            || quaternion_distance_deg(&actual.orientation, &pose.orientation) > 0.002 {
                            Err(fail("unreachable", "逆解FK复核未达到目标位置/姿态精度。"))
                        } else { Ok(()) }
                    })
                };
                let mut event = match check {
                    Ok(()) => {
                        context.diagnostics.targets[index].accepted += 1;
                        layer.push(AutoCandidate { pose, joints: solution.joints, configuration: solution.configuration, roll, candidate_index });
                        GrindingDiagnosticEvent::new("candidate", "passed", "candidate_clear", "配置、包络间距及FK复核通过，保留候选。")
                    }
                    Err(error) => {
                        context.diagnostics.targets[index].rejected += 1;
                        let event = GrindingDiagnosticEvent::failure("candidate", &error);
                        if error.code != "duplicate" {
                            if !retryable(&error) {
                                let mut event = event; event.target_index = Some(index); event.roll_deg = Some(roll);
                                event.candidate_index = Some(candidate_index); event.joints = Some(solution.joints);
                                event.configuration = Some(solution.configuration); context.record(event);
                                return Err(error);
                            }
                            failures[index] = error;
                        }
                        event
                    }
                };
                event.target_index = Some(index); event.roll_deg = Some(roll); event.candidate_index = Some(candidate_index);
                event.joints = Some(solution.joints); event.configuration = Some(solution.configuration);
                event.to_candidate = Some(GrindingDiagnosticCandidate { target_index: index, candidate_index, roll_deg: roll,
                    pose, joints: solution.joints, configuration: solution.configuration });
                context.record(event);
            }
        }
    }
    Ok(())
}

/// Find the least-cost whole candidate combination. Segment certificates are
/// evaluated lazily; a failed edge is removed and the complete graph is searched
/// again, including alternatives that are locally more expensive.
fn auto_combination<F: FnMut() -> bool>(
    layers: &[Vec<AutoCandidate>], start: &JointAngles, blocked: &HashSet<AutoEdge>,
    graph_checks: &mut usize, cancel: &mut F, mut emit: Option<&mut dyn FnMut(GrindingDiagnosticEvent)>,
) -> Checked<Vec<usize>> {
    let mut costs: Vec<f64> = layers[0].iter().map(|candidate|
        candidate.roll.abs() * 0.05 + joint_cost(start, &candidate.joints) * 0.001).collect();
    let mut parents: Vec<Vec<usize>> = vec![vec![]];
    for index in 1..layers.len() {
        if cancel() { return Err(cancelled()); }
        let mut next = vec![f64::INFINITY; layers[index].len()];
        let mut preceding = vec![usize::MAX; layers[index].len()];
        let (mut prefix_count, mut blocked_count, mut branch_count, mut jump_count, mut allowed_count) = (0, 0, 0, 0, 0);
        for (child_index, child) in layers[index].iter().enumerate() {
            if cancel() { return Err(cancelled()); }
            for (parent_index, parent) in layers[index - 1].iter().enumerate() {
                *graph_checks += 1;
                if *graph_checks > MAX_AUTO_GRAPH_CHECKS {
                    return Err(fail("resource_limit", "端点组合搜索达到预算，未返回部分路径。"));
                }
                if !costs[parent_index].is_finite() { prefix_count += 1; continue; }
                if blocked.contains(&(index, parent_index, child_index)) { blocked_count += 1; continue; }
                // These are graph comparisons, not attempted robot motions.
                // Keep exact aggregate counts without flooding the trace before
                // the selected candidate sequence is actually certified.
                if parent.configuration[3] != child.configuration[3] { branch_count += 1; continue; }
                if parent.joints.iter().zip(&child.joints).any(|(a,b)| (a-b).abs() > 180. + 1e-8) { jump_count += 1; continue; }
                allowed_count += 1;
                let cost = costs[parent_index] + joint_cost(&parent.joints, &child.joints)
                    + (parent.roll - child.roll).abs() * 0.05;
                if cost < next[child_index] {
                    next[child_index] = cost;
                    preceding[child_index] = parent_index;
                }
            }
        }
        if let Some(callback) = emit.as_mut() {
            let mut event = GrindingDiagnosticEvent::new("search", "info", "combination_filter",
                &format!("第 {} → {} 点组合筛选：前缀不可达 {}，已排除连接 {}，cfX不同 {}，实际轴差超过180° {}，允许组合 {}（连接仍需连续认证）。", index, index + 1, prefix_count, blocked_count, branch_count, jump_count, allowed_count));
            event.from_target_index = Some(index - 1); event.target_index = Some(index); callback(event);
        }
        if !next.iter().any(|cost| cost.is_finite()) {
            let mut error = fail("configuration_change", "无碰撞端点解之间没有姿态连续的完整组合。");
            error.failed_target = Some(index);
            return Err(error);
        }
        costs = next;
        parents.push(preceding);
    }
    let mut selected = vec![0; layers.len()];
    selected[layers.len() - 1] = costs.iter().enumerate()
        .min_by(|a,b| a.1.total_cmp(b.1)).map(|(index,_)|index)
        .ok_or_else(|| fail("unreachable", "目标点没有无碰撞逆解。"))?;
    for index in (1..layers.len()).rev() { selected[index - 1] = parents[index][selected[index]]; }
    Ok(selected)
}

fn auto_leg<F: FnMut() -> bool>(
    context: &mut Context, parent: &AutoCandidate, child: &AutoCandidate, cancel: &mut F,
) -> Checked<Leg> {
    let mut leg = context.legs(parent.joints, child.pose, false, cancel)?.into_iter()
        .filter(|leg| same_joints(&leg.samples.last().unwrap().joints, &child.joints))
        .min_by(|a,b|a.cost.total_cmp(&b.cost))
        .ok_or_else(|| fail("configuration_change", "连接运动未到达已筛选的端点关节解。"))?;
    let count = leg.samples.len();
    let previous = if count > 1 { leg.samples[count-2].clone() }
        else { MotionSample {t:0.,pose:context.tcp(&parent.joints,cancel)?,joints:parent.joints} };
    // Use the exact graph node for the next cached edge, and recertify the last
    // segment rather than silently snapping an approximately matching IK result.
    if previous.joints.iter().zip(&child.joints).any(|(a,b)| (a-b).abs() > MAX_JOINT_STEP_DEG + 1e-8) {
        return Err(fail("configuration_change", "相邻采样关节变化超过15°，不能连接选定端点。"));
    }
    context.certify(&previous.joints, &child.joints, 0,
        Some((&previous.pose.orientation, &child.pose.orientation)), cancel)?;
    for j in 0..6 {
        leg.duration = leg.duration.max((child.joints[j]-previous.joints[j]).abs()
            / context.speed_limits[j] * count as f64);
    }
    let last = leg.samples.last_mut().unwrap();
    last.joints = child.joints;
    last.pose = context.tcp(&child.joints,cancel)?;
    Ok(leg)
}

/// Certify one logical attempt, including repeated uses of cached edges. The
/// identities of both endpoints are logged before any potentially long solve.
fn attempt_auto_edge<F: FnMut() -> bool>(context: &mut Context, layers: &[Vec<AutoCandidate>], key: AutoEdge,
    blocked: &mut HashSet<AutoEdge>, errors: &mut HashMap<AutoEdge, GrindingFailure>,
    certified: &mut HashMap<AutoEdge, Leg>, cancel: &mut F) -> Checked<()> {
    if cancel() { return Err(cancelled()); }
    let (index, parent_index, child_index) = key;
    let from = &layers[index - 1][parent_index]; let to = &layers[index][child_index];
    // Admit an attempt and its outcome together. auto_leg does not emit trace
    // events, so its result slot cannot be consumed while this edge is checked.
    // The final overall outcome still has its own reserved slot.
    let record_pair = context.diagnostics.events.len() <= MAX_DIAGNOSTIC_EVENTS - 3;
    context.record_edge_event(candidate_event("connection", "info", "connection_attempt", "开始验证这两个候选之间的连续运动。",
        Some((index - 1, from)), (index, to)), record_pair);
    if !cancel() && certified.contains_key(&key) {
        context.record_edge_event(candidate_event("connection", "passed", "cache_clear", "复用此前已认证的同一对候选连接。",
            Some((index - 1, from)), (index, to)), record_pair); return Ok(());
    }
    let cached = errors.get(&key).cloned();
    let result = if cancel() { Err(cancelled()) }
        else if let Some(error) = cached.clone() { Err(error) }
        else if from.configuration[3] != to.configuration[3] {
            Err(fail("configuration_change", "两个候选的 cfX 分支不同。"))
        } else if from.joints.iter().zip(&to.joints).any(|(a,b)| (a-b).abs() > 180. + 1e-8) {
            Err(fail("configuration_change", "两个候选的实际关节差超过180°。"))
        } else { auto_leg(context, from, to, cancel) };
    match result {
        Ok(leg) => {
            certified.insert(key, leg);
            context.record_edge_event(candidate_event("connection", "passed", "connection_clear", "两个候选之间的连续插值和扫掠包络认证通过。",
                Some((index - 1, from)), (index, to)), record_pair); Ok(())
        }
        Err(mut error) => {
            error.failed_target = Some(index);
            let mut event = candidate_event("connection", "rejected", if cached.is_some() { "cache_failed" } else { "connection_failed" },
                &format!("第 {} → {} 点连接失败（{}）：{}", index, index + 1, error.code, error.message),
                Some((index - 1, from)), (index, to));
            event.collision = error.collision.clone(); event.sample_t = error.sample_t;
            context.record_edge_event(event, record_pair);
            if retryable(&error) { blocked.insert(key); errors.insert(key, error.clone()); }
            Err(error)
        }
    }
}

/// Sequential depth-first search. An edge must be certified before descending;
/// exhausted suffixes return to the preceding point, including the first point.
fn backtracking_sequence<F: FnMut() -> bool>(context: &mut Context, layers: &[Vec<AutoCandidate>],
    blocked: &mut HashSet<AutoEdge>, errors: &mut HashMap<AutoEdge, GrindingFailure>,
    certified: &mut HashMap<AutoEdge, Leg>, graph_checks: &mut usize, cancel: &mut F) -> Checked<Vec<usize>> {
    fn descend<F: FnMut() -> bool>(context: &mut Context, layers: &[Vec<AutoCandidate>], selected: &mut Vec<usize>,
        dead: &mut HashSet<(usize, usize)>, blocked: &mut HashSet<AutoEdge>, errors: &mut HashMap<AutoEdge, GrindingFailure>,
        certified: &mut HashMap<AutoEdge, Leg>, graph_checks: &mut usize, failure: &mut GrindingFailure, cancel: &mut F) -> Checked<bool> {
        if cancel() { return Err(cancelled()); }
        let index = selected.len(); if index == layers.len() { return Ok(true); }
        let parent_index = selected[index - 1]; let parent = &layers[index - 1][parent_index];
        if dead.contains(&(index - 1, parent_index)) {
            context.record(candidate_event("search", "rejected", "cache_dead_end", "此候选的全部后继已在本轮范围内搜索完毕，复用无完整后缀结论。",
                if index > 1 { Some((index - 2, &layers[index - 2][selected[index - 2]])) } else { None }, (index - 1, parent)));
            return Ok(false);
        }
        let mut children: Vec<usize> = (0..layers[index].len()).collect();
        children.sort_by(|&a, &b| {
            let cost = |child: &AutoCandidate| joint_cost(&parent.joints, &child.joints) + (parent.roll - child.roll).abs() * 0.05;
            cost(&layers[index][a]).total_cmp(&cost(&layers[index][b])).then(a.cmp(&b))
        });
        for child_index in children {
            if cancel() { return Err(cancelled()); }
            *graph_checks += 1;
            if *graph_checks > MAX_AUTO_GRAPH_CHECKS { return Err(fail("resource_limit", "顺序回溯达到候选连接预算，未返回部分路径。")); }
            match attempt_auto_edge(context, layers, (index, parent_index, child_index), blocked, errors, certified, cancel) {
                Ok(()) => (), Err(error) if retryable(&error) => { *failure = error; continue; }, Err(error) => return Err(error),
            }
            selected.push(child_index);
            if descend(context, layers, selected, dead, blocked, errors, certified, graph_checks, failure, cancel)? { return Ok(true); }
            selected.pop();
            context.record(candidate_event("search", "info", "backtrack", "该后继无法延伸到末点，退回前一点并尝试下一个候选。",
                Some((index - 1, parent)), (index, &layers[index][child_index])));
        }
        dead.insert((index - 1, parent_index)); Ok(false)
    }
    let mut first_indices: Vec<usize> = (0..layers[0].len()).collect();
    first_indices.sort_by(|&a, &b| {
        let cost = |candidate: &AutoCandidate| candidate.roll.abs() * 0.05 + joint_cost(&context.request.start_joints, &candidate.joints) * 0.001;
        cost(&layers[0][a]).total_cmp(&cost(&layers[0][b])).then(a.cmp(&b))
    });
    let mut dead = HashSet::new();
    let mut failure = fail("configuration_change", "顺序回溯已尝试本轮所有首点和连续后继，未找到完整路径。");
    for first_index in first_indices {
        if cancel() { return Err(cancelled()); }
        let first = &layers[0][first_index];
        context.record(candidate_event("search", "info", "select_first", "顺序回溯选择此首点候选，开始向后逐点连接。", None, (0, first)));
        let mut selected = vec![first_index];
        if descend(context, layers, &mut selected, &mut dead, blocked, errors, certified, graph_checks, &mut failure, cancel)? { return Ok(selected); }
        context.record(candidate_event("search", "info", "backtrack", "此首点所有连续后继均已失败，回退并改选首点。", None, (0, first)));
    }
    Err(failure)
}

fn assemble_auto<F: FnMut() -> bool>(context: &mut Context, layers: &[Vec<AutoCandidate>], selected: &[usize],
    certified: &HashMap<AutoEdge, Leg>, cancel: &mut F) -> Checked<SearchState> {
    let first = &layers[0][selected[0]];
    let actual = context.tcp(&first.joints,cancel)?;
    let mut state = SearchState {current:first.joints,
        path:vec![MotionSample {t:0.,pose:actual,joints:first.joints},MotionSample {t:0.001,pose:actual,joints:first.joints}],
        waypoints:vec![GrindingWaypoint {pose:first.pose,joints:first.joints,configuration:Some(first.configuration),target_index:Some(0),kind:"transfer".into()}],
        duration:0.001,length:0.,cost:first.roll.abs()*0.05+joint_cost(&context.request.start_joints,&first.joints)*0.001,used_detour:false};
    for index in 1..layers.len() {
        if cancel() { return Err(cancelled()); }
        let candidate = &layers[index][selected[index]];
        let leg = &certified[&(index,selected[index-1],selected[index])];
        if state.path.len()+leg.samples.len() > MAX_RETURN_SAMPLES { return Err(fail("resource_limit", "整条路径超过采样上限，未返回部分路径。")); }
        state.current = candidate.joints;
        state.waypoints.push(GrindingWaypoint {pose:candidate.pose,joints:candidate.joints,
            configuration:Some(candidate.configuration),target_index:Some(index),kind:"process".into()});
        for sample in &leg.samples { let mut sample = sample.clone(); sample.t=state.duration+sample.t*leg.duration;state.path.push(sample); }
        state.duration+=leg.duration;state.length+=leg.length;state.cost+=leg.cost;
        if !state.duration.is_finite() || !state.length.is_finite() || !state.cost.is_finite() { return Err(fail("resource_limit", "累计路径长度或时间超过数值范围。")); }
    }
    for (index, &selected_index) in selected.iter().enumerate() {
        let candidate = &layers[index][selected_index];
        context.diagnostics.targets[index].selected = Some(GrindingSelectedCandidate {
            joints: candidate.joints, configuration: Some(candidate.configuration), roll_deg: candidate.roll });
    }
    Ok(state)
}

fn auto_search<F: FnMut() -> bool>(context: &mut Context, cancel: &mut F) -> Checked<SearchState> {
    let mut layers = vec![Vec::new(); context.request.targets.len()];
    let mut failures = vec![fail("unreachable", "目标点没有无碰撞逆解。"); layers.len()];
    let mut blocked = HashSet::new(); let mut errors = HashMap::new();
    let mut certified = HashMap::new(); let mut graph_checks = 0;
    let mut failure_from_connection = false;
    let mut failure = fail("unreachable", "有界 RZ 搜索未找到无碰撞且姿态连续的完整路径。");
    for radius in 0..=12 {
        let new_rolls = if radius == 0 { vec![0.] } else if radius == 12 {vec![180.]}
            else { vec![radius as f64*15., -(radius as f64)*15.] };
        let mut stage = GrindingDiagnosticEvent::new("search", "info", "roll_stage",
            &format!("开始 RZ 范围 ±{}°；保持此前保留候选，新增滚转 {:?}。", radius * 15, new_rolls));
        stage.roll_deg = Some((radius * 15) as f64); context.record(stage);
        add_auto_candidates(context, &mut layers, &mut failures, &new_rolls, cancel)?;
        if let Some(index) = layers.iter().position(|layer|layer.is_empty()) {
            failure = failures[index].clone(); failure.failed_target = Some(index); failure_from_connection = false;
            let mut event = GrindingDiagnosticEvent::failure("search", &failure);
            event.message = format!("第 {} 点截至当前RZ范围没有保留候选：{}", index + 1, failure.message);
            context.record(event); continue;
        }
        if context.request.auto_strategy.as_deref() == Some("backtracking") {
            match backtracking_sequence(context, &layers, &mut blocked, &mut errors, &mut certified, &mut graph_checks, cancel) {
                Ok(selected) => return assemble_auto(context, &layers, &selected, &certified, cancel),
                Err(error) if retryable(&error) => { context.record(GrindingDiagnosticEvent::failure("search", &error)); failure = error; continue; }
                Err(error) => return Err(error),
            }
        }
        loop {
            let start = context.request.start_joints;
            let selected = match auto_combination(&layers, &start, &blocked, &mut graph_checks, cancel, Some(&mut |event|context.record(event))) {
                Ok(selected) => selected,
                Err(error) if retryable(&error) => {
                    context.record(GrindingDiagnosticEvent::failure("search", &error));
                    if !failure_from_connection || failure.failed_target != error.failed_target { failure = error; failure_from_connection = false; }
                    break;
                }
                Err(error) => return Err(error),
            };
            context.record(candidate_event("search", "info", "select_first", "全局组合选择此首点候选，开始按顺序认证整条组合。", None, (0, &layers[0][selected[0]])));
            let mut complete = true;
            for index in 1..layers.len() {
                let key = (index, selected[index-1], selected[index]);
                match attempt_auto_edge(context, &layers, key, &mut blocked, &mut errors, &mut certified, cancel) {
                    Ok(()) => (),
                    Err(error) if retryable(&error) => {
                        failure = error; failure_from_connection = true; complete = false;
                        context.record(candidate_event("search", "info", "backtrack", "当前组合连接失败，撤回组合并重新搜索（可重新选择更早的点）。",
                            Some((index - 1, &layers[index-1][selected[index-1]])), (index, &layers[index][selected[index]])));
                        break;
                    }
                    Err(error) => return Err(error),
                }
            }
            if complete { return assemble_auto(context, &layers, &selected, &certified, cancel); }
        }
    }
    Err(failure)
}
fn run<'a, F: FnMut() -> bool>(request: &'a GrindingRequest, cancel: &mut F, progress: Option<&'a mut dyn FnMut(GrindingProgress)>) -> Checked<GrindingSuccess> {
    if cancel() {
        return Err(cancelled());
    }
    let mut context = Context::new(request, cancel)?;
    context.progress = progress;
    context.record(GrindingDiagnosticEvent::new("start", "info", "planning_started",
        if request.auto_adjust { "从首点开始：原姿态逐点枚举逆解、包络筛选、连续组合及连接认证；失败后按15°扩展RZ。" }
        else { "先检查当前起点，再按目标顺序搜索固定姿态的连续连接；必要时尝试有界绕行。" }));
    let result = run_with_context(&mut context, cancel);
    context.diagnostics.checked_intervals = context.checked_intervals;
    context.diagnostics.ik_calls = context.ik_calls;
    match result {
        Ok(mut value) => {
            for index in 0..context.diagnostics.targets.len() {
                if let Some(selected) = &context.diagnostics.targets[index].selected {
                    let mut event = GrindingDiagnosticEvent::new("result", "passed", "selected", "完整路径最终选用此关节解。");
                    event.target_index = Some(index); event.joints = Some(selected.joints);
                    event.configuration = selected.configuration; event.roll_deg = Some(selected.roll_deg);
                    context.record(event);
                }
            }
            context.record(GrindingDiagnosticEvent::new("result", "passed", "success", "全部目标及连接已通过规划检查。"));
            context.flush_progress(true);
            value.diagnostics = Some(context.diagnostics); Ok(value)
        }
        Err(mut error) => {
            for point in &mut context.diagnostics.targets { point.selected = None; }
            if let Some(index) = error.failed_target { error.message = format!("第 {} 点：{}", index + 1, error.message); }
            context.record(GrindingDiagnosticEvent::failure("result", &error));
            context.flush_progress(true);
            error.diagnostics = Some(context.diagnostics); Err(error)
        }
    }
}
fn run_with_context<F: FnMut() -> bool>(context: &mut Context, cancel: &mut F) -> Checked<GrindingSuccess> {
    let request = context.request;
    let orientation = request
        .orientation
        .as_ref()
        .map(normalize_orientation)
        .transpose()
        .map_err(|m| fail("invalid_input", &m))?;
    if !request.auto_adjust {
    let start_check = (|| {
    context.config(&request.start_joints)?;
    context.certify(
        &request.start_joints,
        &request.start_joints,
        0,
        None,
        cancel,
    )
    })();
    match start_check {
        Ok(()) => context.record(GrindingDiagnosticEvent::new("start", "passed", "start_clear", "当前起始姿态通过配置及包络检查。")),
        Err(mut error) => { error.message = format!("当前起始姿态：{}", error.message); context.record(GrindingDiagnosticEvent::failure("start", &error)); return Err(error); }
    }
    }
    let initial = SearchState {
        current: request.start_joints,
        path: vec![MotionSample {
            t: 0.,
            pose: context.tcp(&request.start_joints, cancel)?,
            joints: request.start_joints,
        }],
        waypoints: Vec::new(),
        duration: 0.,
        length: 0.,
        cost: 0.,
        used_detour: false,
    };
    let mut found = if request.auto_adjust { auto_search(context,cancel)? } else { match search(context, &initial, false, cancel) {
        Ok(found) => found,
        Err(error) if retryable(&error) => search(context, &initial, true, cancel)?,
        Err(error) => return Err(error),
    }};
    if cancel() {
        return Err(cancelled());
    }
    let mut previous = -1.;
    for sample in &mut found.path {
        sample.t /= found.duration;
        if !sample.t.is_finite() || !(0. ..=1.).contains(&sample.t) || sample.t <= previous {
            return Err(fail(
                "resource_limit",
                "路径采样时间超出数值精度，未返回部分路径。",
            ));
        }
        previous = sample.t;
    }
    if !request.auto_adjust {
        for waypoint in &found.waypoints {
            if let Some(index) = waypoint.target_index {
                context.diagnostics.targets[index].selected = Some(GrindingSelectedCandidate {
                    joints: waypoint.joints, configuration: waypoint.configuration, roll_deg: 0. });
            }
        }
    }
    let mut warnings = vec!["输入目标的位置和姿态保持不变；使用有界候选搜索选择连续关节路径，不保证全局最优或穷举全部解。".into(), "已验证声明的机器人／工具保守包络与禁入区在关节插值全程分离；姿态跟随目标间的四元数插值；所选模型使用实际三角网格与保守包络检查；未包含自碰撞、工艺接触、控制器或动力学验收。".into()];
    if request.auto_adjust { warnings[0]="先逐点筛选原姿态的无碰撞 robconf 并搜索完整连续组合；无解时才按 15° 扩展局部 RZ 旋转并重复筛选。保留目标位置和工具 Z 轴、实际关节连续及 cfX，允许 cf1/cf4/cf6 正常象限变化。路径从所选首点开始，不包含当前姿态到首点的接近运动；有界搜索不保证找到所有可行解。".into(); }
    if found.used_detour {
        warnings.push(
            "绕行点为转移运动，须在加工工艺中关闭打磨接触；不得将绕行当作表面加工轨迹。".into(),
        );
    }
    Ok(GrindingSuccess {
        path: found.path,
        waypoints: found.waypoints,
        duration_seconds: found.duration,
        length_mm: found.length,
        orientation,
        checked_intervals: context.checked_intervals,
        warnings,
        diagnostics: None,
    })
}

/// Shared bounded geometry checks for the separate pendant numerical API.
/// Reuses the exact robot/tool swept envelopes used by path planning. Joint
/// mode deliberately has no Cartesian branch/singularity restriction.
pub(crate) fn pendant_step<F: FnMut() -> bool>(
    request: &crate::pendant_jog::JogRequest,
    cancel: &mut F,
) -> Checked<crate::pendant_jog::JogSuccess> {
    use crate::pendant_jog::{JogMode, JogSpace, JogSuccess};
    if !request.step_seconds.is_finite() || request.step_seconds <= 0. || request.step_seconds > 0.05
        || !request.speed_scale.is_finite() || !(0. ..=1.).contains(&request.speed_scale)
        || request.axes.iter().any(|axis| !axis.is_finite() || axis.abs() > 1.)
        || request.start_joints.iter().any(|joint| !joint.is_finite())
        || request.mode == JogMode::Linear && request.axes[3..].iter().any(|axis| *axis != 0.)
    { return Err(fail("invalid_input", "示教方向、速度或步长无效。")); }
    let context_request = GrindingRequest {
        robot: request.robot.clone(), base_pose: request.base_pose, tool_pose: request.tool_pose,
        tool_radius_mm: request.tool_radius_mm, start_joints: request.start_joints,
        targets: vec![Pose { position: [0.; 3], orientation: [1., 0., 0., 0.] }],
        orientation: None, zones: request.zones.clone(), clearance_mm: 0.,
        speed_mm_per_second: (100. * request.speed_scale).max(1.), allow_detours: false,
        auto_adjust: false, auto_strategy: None, check_robot: true, check_tool: false, collision_meshes: vec![],
    };
    let mut context = Context::new(&context_request, cancel)?;
    let origin = context.tcp(&request.start_joints, cancel)?;
    let magnitude = request.axes.iter().map(|axis| axis * axis).sum::<f64>().sqrt();
    if magnitude < 1e-12 || request.speed_scale == 0. {
        return Ok(JogSuccess { joints: request.start_joints, pose: origin });
    }
    let unit = request.axes.map(|axis| axis / magnitude.max(1.));
    let start_boxes = context.boxes(&request.start_joints, cancel)?;
    if !context.clear(&start_boxes, 0., cancel)? { return Err(fail("collision", "机器人或工具的保守包络与禁入区相交，请先调整场景。")); }
    let (joints, pose) = match request.mode {
        JogMode::Joint => {
            let candidate = std::array::from_fn(|index| request.start_joints[index]
                + unit[index] * request.speed_scale * request.step_seconds * 30_f64.min(context.speed_limits[index]));
            let valid = match &request.robot {
                GrindingRobot::Abb { model_id } => joints_within_limits(&get_robot_model(model_id).unwrap(), &candidate),
                GrindingRobot::Generic { chain, .. } => generic_joints_within_limits(chain, &candidate),
            };
            if !valid { return Err(fail("joint_limit", "该轴已到达关节限位，已停止示教移动。")); }
            context.certify_with_configuration(&request.start_joints, &candidate, 0, None, false, cancel)?;
            (candidate, context.tcp(&candidate, cancel)?)
        }
        JogMode::Linear => {
            context.config(&request.start_joints).map_err(|mut error| { error.message = "当前姿态接近奇异位置，请先使用轴模式调整关节。".into(); error })?;
            let mut direction: Vec3 = [unit[0], unit[1], unit[2]];
            if request.space == JogSpace::Tool {
                let matrix = quaternion_to_matrix(&origin.orientation).map_err(|m| fail("invalid_input", &m))?;
                direction = std::array::from_fn(|row| (0..3).map(|column| matrix[row * 4 + column] * direction[column]).sum());
            }
            let target = Pose { position: std::array::from_fn(|index| origin.position[index]
                + direction[index] * 100. * request.speed_scale * request.step_seconds), orientation: origin.orientation };
            let legs = context.legs(request.start_joints, target, false, cancel)?;
            let selected = legs.first().and_then(|leg| leg.samples.last()).ok_or_else(|| fail("unreachable", "未找到连续示教位姿。"))?;
            let candidate = selected.joints;
            for index in 0..6 {
                if (candidate[index] - request.start_joints[index]).abs() > context.speed_limits[index] * request.step_seconds + 1e-8 {
                    return Err(fail("joint_speed", "当前直线方向超过关节速度，请降低示教速度或使用轴模式。"));
                }
            }
            // The UI applies one endpoint per tick, so also certify the direct
            // joint segment instead of relying only on internal IK samples.
            context.certify(&request.start_joints, &candidate, 0, Some((&origin.orientation, &target.orientation)), cancel)?;
            (candidate, context.tcp(&candidate, cancel)?)
        }
    };
    if cancel() { return Err(cancelled()); }
    Ok(JogSuccess { joints, pose })
}

#[cfg(test)]
mod auto_candidate_tests {
    use super::*;

    fn candidate(turn: f64) -> AutoCandidate {
        AutoCandidate {
            pose: Pose { position: [0.;3], orientation: [1.,0.,0.,0.] },
            joints: [0.,0.,0.,turn,0.,0.], configuration: [0,0,0,0], roll: 0., candidate_index: 0,
        }
    }

    #[test]
    fn bounded_trace_reserves_the_terminal_cause_without_overwriting_prior_events() {
        let mut trace = GrindingDiagnostics {
            version: 1, mode: "auto".into(), auto_strategy: Some("global".into()), base_pose: None,
            clearance_mm: 0., checked_intervals: 0, ik_calls: 0, dropped_events: 0,
            targets: vec![], events: vec![],
        };
        for index in 0..MAX_DIAGNOSTIC_EVENTS + 3 {
            trace.push(GrindingDiagnosticEvent::new("connection", "info", "connection_attempt", &index.to_string()));
        }
        assert_eq!(trace.events.len(), MAX_DIAGNOSTIC_EVENTS - 1);
        assert_eq!(trace.dropped_events, 4);
        let already_delivered = trace.events.clone();
        trace.push(GrindingDiagnosticEvent::new("result", "rejected", "resource_limit", "最终预算耗尽原因"));
        assert_eq!(trace.events.len(), MAX_DIAGNOSTIC_EVENTS);
        assert_eq!(&trace.events[..MAX_DIAGNOSTIC_EVENTS - 1], already_delivered.as_slice());
        assert_eq!(trace.events.last().unwrap().code, "resource_limit");
        assert_eq!(trace.dropped_events, 4);
    }

    #[test]
    fn trace_cap_keeps_complete_attempt_outcome_pairs_for_passed_and_failed_edges() {
        let request: GrindingRequest = serde_json::from_value(serde_json::json!({
            "robot":{"kind":"abb","modelId":"irb1100-4-0.58"},
            "basePose":{"position":[0,0,0],"orientation":[1,0,0,0]},
            "toolPose":{"position":[0,0,0],"orientation":[1,0,0,0]},
            "toolRadiusMm":1,"startJoints":[0,20,-30,0,40,0],
            "targets":[{"position":[0,0,0],"orientation":[1,0,0,0]}],
            "zones":[],"clearanceMm":0,"speedMmPerSecond":50,"autoAdjust":true
        })).unwrap();
        for initial_length in [MAX_DIAGNOSTIC_EVENTS - 3, MAX_DIAGNOSTIC_EVENTS - 2, MAX_DIAGNOSTIC_EVENTS - 1] {
            for passed in [false, true] {
                let mut context = Context::new(&request, &mut ||false).unwrap();
                context.diagnostics.events = vec![GrindingDiagnosticEvent::new("search", "info", "prior", "prior"); initial_length];
                let mut child = candidate(1.); if !passed { child.configuration[3] = 1; }
                let layers = vec![vec![candidate(0.)], vec![child]];
                let mut blocked = HashSet::new(); let mut errors = HashMap::new(); let mut certified = HashMap::new();
                if passed { certified.insert((1,0,0), Leg { samples: vec![], duration: 1., length: 0., cost: 0. }); }
                let result = attempt_auto_edge(&mut context, &layers, (1,0,0), &mut blocked, &mut errors, &mut certified, &mut ||false);
                assert_eq!(result.is_ok(), passed);
                let recorded = initial_length == MAX_DIAGNOSTIC_EVENTS - 3;
                let tail = &context.diagnostics.events[initial_length..];
                assert_eq!(tail.len(), if recorded { 2 } else { 0 });
                assert_eq!(context.diagnostics.dropped_events, if recorded { 0 } else { 2 });
                if recorded {
                    assert_eq!(tail[0].code, "connection_attempt");
                    assert_eq!(tail[1].outcome, if passed { "passed" } else { "rejected" });
                    assert_eq!(tail[0].from_candidate, tail[1].from_candidate);
                    assert_eq!(tail[0].to_candidate, tail[1].to_candidate);
                }
                context.record(GrindingDiagnosticEvent::new("result", "rejected", "resource_limit", "final"));
                assert!(context.diagnostics.events.len() <= MAX_DIAGNOSTIC_EVENTS);
                assert_eq!(context.diagnostics.events.last().unwrap().code, "resource_limit");
            }
        }
    }

    #[test]
    fn full_path_search_keeps_a_third_same_branch_alternative() {
        // The two locally closest alternatives cannot connect to the last
        // point without a >180-degree turn. Keeping two per branch loses it.
        let layers = vec![vec![candidate(0.),candidate(50.),candidate(200.)],
            vec![candidate(350.)]];
        let selected = auto_combination(&layers, &[0.;6], &HashSet::new(), &mut 0, &mut ||false, None).unwrap();
        assert_eq!(selected, vec![2,0]);
    }

    #[test]
    fn a_failed_connection_reopens_an_earlier_endpoint_choice() {
        let layers = vec![vec![candidate(0.),candidate(10.)],vec![candidate(0.)],vec![candidate(0.)]];
        let blocked = HashSet::from([(1,0,0)]);
        assert_eq!(auto_combination(&layers, &[0.;6], &blocked, &mut 0, &mut ||false, None).unwrap(),vec![1,0,0]);
    }

    #[test]
    fn equivalent_angles_do_not_hide_full_turn_discontinuities() {
        let layers = vec![vec![candidate(0.)],vec![candidate(360.)]];
        let error = auto_combination(&layers, &[0.;6], &HashSet::new(), &mut 0, &mut ||false, None).unwrap_err();
        assert_eq!(error.code,"configuration_change");
        assert_eq!(error.failed_target,Some(1));
    }

    #[test]
    fn candidate_graph_cancellation_and_budget_are_terminal() {
        let layers = vec![vec![candidate(0.)],vec![candidate(1.)]];
        let error = auto_combination(&layers, &[0.;6], &HashSet::new(), &mut 0, &mut ||true, None).unwrap_err();
        assert_eq!(error.code,"cancelled");
        let mut checks = MAX_AUTO_GRAPH_CHECKS;
        let error = auto_combination(&layers, &[0.;6], &HashSet::new(), &mut checks, &mut ||false, None).unwrap_err();
        assert_eq!(error.code,"resource_limit");
    }
}
