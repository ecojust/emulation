//! Discrete path collision against selected imported model triangles.
//! Clear covers only the supplied poses, not continuous motion between samples.
use crate::collision::{
    collision_link_transforms,
    mesh::{pinned_mesh, Contact, TriangleMesh},
    rigid_inverse,
};
use crate::generic_collision::{
    generic_collision_descriptor, generic_collision_transforms, GenericCollisionModel,
};
use crate::generic_kinematics::generic_joints_within_limits;
use crate::kinematics::joints_within_limits;
use crate::math::{multiply_matrices, quaternion_to_matrix};
use crate::model::get_robot_model;
use crate::types::{JointAngles, Mat4, Pose};
use serde::{Deserialize, Serialize};
use std::collections::HashSet;
use std::sync::atomic::{AtomicBool, Ordering};

pub const MAX_PATH_COLLISION_SAMPLES: usize = 256;
pub const PATH_COLLISION_QUERY_BUDGET: usize = 2_000_000;

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct PathCollisionSurface {
    pub id: String,
    /// Non-indexed model-local triangles in millimetres; no geometry count cap.
    pub positions: Vec<f64>,
    pub pose: Pose,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct PathCollisionRequest {
    pub model_id: String,
    pub base_pose: Pose,
    pub surfaces: Vec<PathCollisionSurface>,
    pub samples: Vec<JointAngles>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum PathCollisionStatus {
    Clear,
    Collision,
    Uncertain,
}

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct PathCollisionResult {
    pub status: PathCollisionStatus,
    pub sample_index: Option<usize>,
    pub surface_id: Option<String>,
    pub link_index: Option<usize>,
    /// Fully checked samples before the first collision/uncertainty, or all on clear.
    pub checked_samples: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub message: Option<String>,
}

fn cancelled(cancel: &AtomicBool) -> Result<(), String> {
    if cancel.load(Ordering::Relaxed) {
        Err("路径碰撞检查已取消。".into())
    } else {
        Ok(())
    }
}

fn pose_matrix(pose: &Pose) -> Result<Mat4, String> {
    if pose
        .position
        .iter()
        .any(|v| !v.is_finite() || v.abs() > 1_000_000.)
        || pose.orientation.iter().any(|v| !v.is_finite())
        || (pose.orientation.iter().map(|v| v * v).sum::<f64>().sqrt() - 1.).abs() > 1e-6
    {
        return Err("路径碰撞检查的世界位姿无效。".into());
    }
    let mut matrix = quaternion_to_matrix(&pose.orientation)?;
    for row in 0..3 {
        matrix[row * 4 + 3] = pose.position[row];
    }
    Ok(matrix)
}

/// Cheap validation precedes cache reads and mesh indexing on the bounded worker.
pub fn validate_path_collision_request(request: &PathCollisionRequest) -> Result<(), String> {
    if request.samples.is_empty() || request.samples.len() > MAX_PATH_COLLISION_SAMPLES {
        return Err("每批路径碰撞检查需要 1 至 256 个姿态。".into());
    }
    pose_matrix(&request.base_pose)?;
    let mut ids = HashSet::new();
    for surface in &request.surfaces {
        if surface.id.trim().is_empty() || surface.id.len() > 128 || !ids.insert(&surface.id) {
            return Err("碰撞模型标识必须非空且唯一。".into());
        }
        pose_matrix(&surface.pose)?;
        if surface.positions.is_empty() || surface.positions.len() % 9 != 0 {
            return Err("碰撞模型需要完整的三角形。".into());
        }
    }
    if let Some(model) = get_robot_model(&request.model_id) {
        if request
            .samples
            .iter()
            .any(|joints| !joints_within_limits(&model, joints))
        {
            return Err("路径碰撞采样关节角无效或超出限位。".into());
        }
    } else {
        let descriptor = generic_collision_descriptor(&request.model_id)?;
        if request
            .samples
            .iter()
            .any(|joints| !generic_joints_within_limits(&descriptor.chain, joints))
        {
            return Err("路径碰撞采样关节角无效或超出限位。".into());
        }
    }
    Ok(())
}

/// Cached robot meshes are shared with endpoint inspection. Imported BVHs live
/// for one bounded request and are never replaced by bounding-box collision.
pub fn check_path_collisions(
    request: &PathCollisionRequest,
    generic: Option<&GenericCollisionModel>,
    cancel: &AtomicBool,
) -> Result<PathCollisionResult, String> {
    cancelled(cancel)?;
    validate_path_collision_request(request)?;
    let abb = get_robot_model(&request.model_id).is_some();
    if !abb && generic.map(|m| m.descriptor.model_id.as_str()) != Some(request.model_id.as_str()) {
        return Err("路径碰撞检查缺少对应型号的已验证网格。".into());
    }
    let base = pose_matrix(&request.base_pose)?;
    let mut surfaces = Vec::with_capacity(request.surfaces.len());
    for surface in &request.surfaces {
        cancelled(cancel)?;
        surfaces.push((
            surface,
            TriangleMesh::from_positions(&surface.positions, cancel)?,
            pose_matrix(&surface.pose)?,
        ));
    }
    let mut budget = PATH_COLLISION_QUERY_BUDGET;
    for (sample_index, joints) in request.samples.iter().enumerate() {
        cancelled(cancel)?;
        let transforms = if abb {
            collision_link_transforms(&request.model_id, joints)?.to_vec()
        } else {
            generic_collision_transforms(&request.model_id, joints)?
        };
        for (surface, mesh, world) in &surfaces {
            for (link_index, transform) in transforms.iter().enumerate() {
                cancelled(cancel)?;
                let contact = if budget == 0 {
                    Contact::Uncertain
                } else {
                    budget -= 1;
                    let robot = if abb {
                        pinned_mesh(&request.model_id, link_index, cancel)?
                    } else {
                        &generic.expect("validated generic cache").meshes[link_index]
                    };
                    let link_world = multiply_matrices(&base, transform);
                    let relative = multiply_matrices(&rigid_inverse(&link_world), world);
                    robot.query_mesh(mesh, &relative, cancel, &mut budget)?
                };
                if contact != Contact::Clear {
                    return Ok(PathCollisionResult {
                        status: if contact == Contact::Hit {
                            PathCollisionStatus::Collision
                        } else {
                            PathCollisionStatus::Uncertain
                        },
                        sample_index: Some(sample_index),
                        surface_id: Some(surface.id.clone()),
                        link_index: Some(link_index),
                        checked_samples: sample_index,
                        message: Some(
                            if contact == Contact::Hit {
                                "机器人网格与所选模型发生接触或包含。"
                            } else {
                                "网格内部或计算预算无法完成验证，请调整模型或缩小检查范围。"
                            }
                            .into(),
                        ),
                    });
                }
            }
        }
    }
    cancelled(cancel)?;
    Ok(PathCollisionResult {
        status: PathCollisionStatus::Clear,
        sample_index: None,
        surface_id: None,
        link_index: None,
        checked_samples: request.samples.len(),
        message: None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    fn pose() -> Pose {
        Pose {
            position: [0.; 3],
            orientation: [1., 0., 0., 0.],
        }
    }
    fn request() -> PathCollisionRequest {
        PathCollisionRequest {
            model_id: "irb1100-4-0.58".into(),
            base_pose: pose(),
            surfaces: vec![PathCollisionSurface {
                id: "fixture".into(),
                positions: vec![-300., -300., 40., 300., -300., 40., 0., 300., 40.],
                pose: pose(),
            }],
            samples: vec![[0.; 6], [0., 10., -10., 0., 10., 0.]],
        }
    }
    #[test]
    fn actual_robot_mesh_contact_and_far_samples() {
        let idle = AtomicBool::new(false);
        let mut input = request();
        let hit = check_path_collisions(&input, None, &idle).unwrap();
        assert_eq!(hit.status, PathCollisionStatus::Collision);
        assert_eq!(hit.sample_index, Some(0));
        assert_eq!(hit.surface_id.as_deref(), Some("fixture"));
        assert_eq!(hit.link_index, Some(0));
        assert_eq!(hit.checked_samples, 0);
        input.surfaces[0].pose.position = [50_000.; 3];
        let clear = check_path_collisions(&input, None, &idle).unwrap();
        assert_eq!(clear.status, PathCollisionStatus::Clear);
        assert_eq!(clear.checked_samples, 2);
        assert_eq!(clear.sample_index, None);
    }
    #[test]
    fn shared_rotated_base_and_surface_preserve_contact() {
        let mut input = request();
        input.base_pose = Pose {
            position: [230., -80., 65.],
            orientation: [
                std::f64::consts::FRAC_1_SQRT_2,
                0.,
                std::f64::consts::FRAC_1_SQRT_2,
                0.,
            ],
        };
        input.surfaces[0].pose = input.base_pose.clone();
        assert_eq!(
            check_path_collisions(&input, None, &AtomicBool::new(false))
                .unwrap()
                .status,
            PathCollisionStatus::Collision
        );
    }
    #[test]
    fn invalid_or_cancelled_requests_never_clear() {
        let idle = AtomicBool::new(false);
        assert!(check_path_collisions(&request(), None, &AtomicBool::new(true)).is_err());
        let mut input = request();
        input.samples = vec![];
        assert!(check_path_collisions(&input, None, &idle).is_err());
        input = request();
        input.samples = vec![[0.; 6]; 257];
        assert!(check_path_collisions(&input, None, &idle).is_err());
        input = request();
        input.samples[1][0] = f64::NAN;
        assert!(check_path_collisions(&input, None, &idle).is_err());
        input = request();
        input.surfaces[0].positions[0] = f64::INFINITY;
        assert!(check_path_collisions(&input, None, &idle).is_err());
        input = request();
        input.model_id = "yaskawa-gp7".into();
        assert!(check_path_collisions(&input, None, &idle).is_err());
    }

    #[test]
    fn generic_cached_meshes_use_their_pinned_link_transforms_and_model_identity() {
        let idle = AtomicBool::new(false);
        let mut input = request();
        input.model_id = "yaskawa-gp7".into();
        let descriptor = generic_collision_descriptor(&input.model_id).unwrap();
        let meshes = descriptor
            .parts
            .iter()
            .map(|_| TriangleMesh::from_positions(&input.surfaces[0].positions, &idle).unwrap())
            .collect();
        let model = GenericCollisionModel { descriptor, meshes };
        assert_eq!(
            check_path_collisions(&input, Some(&model), &idle)
                .unwrap()
                .status,
            PathCollisionStatus::Collision
        );
        input.surfaces[0].pose.position = [50_000.; 3];
        assert_eq!(
            check_path_collisions(&input, Some(&model), &idle)
                .unwrap()
                .checked_samples,
            2
        );
        input.model_id = "yaskawa-gp8".into();
        assert!(check_path_collisions(&input, Some(&model), &idle).is_err());
    }
}
