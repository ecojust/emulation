//! Rectangular tangent-plane sampling with real mesh anchors. No robot motion claims.
use crate::{
    math::{cross, dot, matrix_to_quaternion, norm, quaternion_distance_deg, sub, unit},
    surface::{SurfaceAnchor, SurfaceFailure, SurfaceMesh, SurfacePoint},
    types::{Pose, Vec3},
};
use serde::{Deserialize, Serialize};
use std::{
    collections::BTreeMap,
    sync::atomic::{AtomicBool, Ordering},
};

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct ProjectionSettings {
    pub width_mm: f64,
    pub height_mm: f64,
    pub u_spacing_mm: f64,
    pub v_spacing_mm: f64,
    pub offset_mm: f64,
    pub reverse_normal: bool,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct ProjectionRequest {
    pub mesh: SurfaceMesh,
    pub anchor: SurfaceAnchor,
    pub settings: ProjectionSettings,
    pub max_normal_step_deg: f64,
    pub max_points: usize,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct ProjectionSuccess {
    pub points: Vec<SurfacePoint>,
    pub row_offsets: Vec<usize>,
    pub plane_pose: Pose,
    pub width_mm: f64,
    pub height_mm: f64,
    pub max_orientation_step_deg: f64,
    pub warnings: Vec<String>,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "status", rename_all = "snake_case")]
pub enum ProjectionResult {
    Success(ProjectionSuccess),
    Failure(SurfaceFailure),
}
type Checked<T> = Result<T, SurfaceFailure>;
type V2 = [f64; 2];
fn fail(code: &str, message: &str) -> SurfaceFailure {
    SurfaceFailure {
        code: code.into(),
        message: message.into(),
    }
}
fn plus(a: Vec3, b: Vec3) -> Vec3 {
    std::array::from_fn(|i| a[i] + b[i])
}
fn scale(a: Vec3, s: f64) -> Vec3 {
    a.map(|v| v * s)
}
fn vertex(v: &[f64], t: usize, i: usize) -> Vec3 {
    let p = t * 9 + i * 3;
    [v[p], v[p + 1], v[p + 2]]
}
fn angle(a: Vec3, b: Vec3) -> f64 {
    dot(&a, &b).clamp(-1., 1.).acos().to_degrees()
}
fn cross2(a: V2, b: V2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn sub2(a: V2, b: V2) -> V2 {
    [a[0] - b[0], a[1] - b[1]]
}
struct Budget<'a> {
    work: usize,
    cancel: &'a AtomicBool,
}
impl Budget<'_> {
    fn check(&mut self, n: usize) -> Checked<()> {
        if self.cancel.load(Ordering::Acquire) {
            return Err(fail("cancelled", "平面投影已取消。"));
        }
        self.work += n;
        if self.work > 8_000_000 {
            return Err(fail(
                "resource_limit",
                "投影计算超出工作量上限，请简化模型或减少点数。",
            ));
        }
        Ok(())
    }
}
#[derive(Clone, Copy)]
struct Sample {
    position: Vec3,
    normal: Vec3,
    anchor: SurfaceAnchor,
}
fn sample(mesh: &SurfaceMesh, anchor: SurfaceAnchor) -> Checked<Sample> {
    if anchor.triangle_index >= mesh.positions.len() / 9
        || anchor
            .barycentric
            .iter()
            .any(|v| !v.is_finite() || *v < -1e-7 || *v > 1. + 1e-7)
        || (anchor.barycentric.iter().sum::<f64>() - 1.).abs() > 1e-6
    {
        return Err(fail("invalid_input", "投影中心的表面锚点无效。"));
    }
    let mut position = [0.; 3];
    let mut normal = [0.; 3];
    for i in 0..3 {
        position = plus(
            position,
            scale(
                vertex(&mesh.positions, anchor.triangle_index, i),
                anchor.barycentric[i],
            ),
        );
        normal = plus(
            normal,
            scale(
                vertex(&mesh.normals, anchor.triangle_index, i),
                anchor.barycentric[i],
            ),
        );
    }
    Ok(Sample {
        position,
        normal: unit(&normal).ok_or_else(|| fail("invalid_input", "表面法向无效。"))?,
        anchor,
    })
}
fn frame(position: Vec3, z: Vec3, reference_x: Vec3) -> Checked<Pose> {
    let x = unit(&sub(&reference_x, &scale(z, dot(&reference_x, &z)))).ok_or_else(|| {
        fail(
            "normal_discontinuity",
            "法向与平面横向重合，无法保持连续姿态。",
        )
    })?;
    let y = unit(&cross(&z, &x)).unwrap();
    Ok(Pose {
        position,
        orientation: matrix_to_quaternion(&[
            x[0], y[0], z[0], 0., x[1], y[1], z[1], 0., x[2], y[2], z[2], 0., 0., 0., 0., 1.,
        ]),
    })
}
struct Triangle {
    index: usize,
    p: [V2; 3],
    denominator: f64,
}
impl Triangle {
    fn barycentric(&self, p: V2) -> Vec3 {
        let b = cross2(sub2(p, self.p[0]), sub2(self.p[2], self.p[0])) / self.denominator;
        let c = cross2(sub2(self.p[1], self.p[0]), sub2(p, self.p[0])) / self.denominator;
        [1. - b - c, b, c]
    }
}
#[derive(Clone)]
struct Edge {
    a: Vec3,
    b: Vec3,
    na: Vec3,
    nb: Vec3,
    face: Vec3,
    forward: bool,
}
// Liang-Barsky clipping against the OPEN rectangle; perimeter edges are allowed.
fn crosses_interior(a: V2, b: V2, w: f64, h: f64) -> bool {
    let mut lo: f64 = 0.;
    let mut hi: f64 = 1.;
    for axis in 0..2 {
        let half = if axis == 0 { w / 2. } else { h / 2. };
        let lower = -half + 1e-7;
        let upper = half - 1e-7;
        let d = b[axis] - a[axis];
        if d.abs() < 1e-12 {
            if a[axis] <= lower || a[axis] >= upper {
                return false;
            }
        } else {
            let t0 = (lower - a[axis]) / d;
            let t1 = (upper - a[axis]) / d;
            lo = lo.max(t0.min(t1));
            hi = hi.min(t0.max(t1));
        }
    }
    hi - lo > 1e-10 && hi >= 0. && lo <= 1.
}
fn generate(request: &ProjectionRequest, cancel: &AtomicBool) -> Checked<ProjectionSuccess> {
    let mut budget = Budget { work: 0, cancel };
    budget.check(1)?;
    let m = &request.mesh;
    let s = &request.settings;
    if m.positions.is_empty()
        || m.positions.len() % 9 != 0
        || m.normals.len() != m.positions.len()
        || request.max_points < 4
        || request.max_points > 256
        || !request.max_normal_step_deg.is_finite()
        || request.max_normal_step_deg <= 0.
        || request.max_normal_step_deg > 45.
        || [s.width_mm, s.height_mm, s.u_spacing_mm, s.v_spacing_mm]
            .iter()
            .any(|v| !v.is_finite() || *v <= 0. || *v > 1e6)
        || !s.offset_mm.is_finite()
        || s.offset_mm < 0.
        || s.offset_mm > 1e6
    {
        return Err(fail(
            "invalid_input",
            "模型、矩形尺寸、间距或法向连续性参数无效。",
        ));
    }
    let columns = (s.width_mm / s.u_spacing_mm - 1e-10).ceil().max(1.) + 1.;
    let rows = (s.height_mm / s.v_spacing_mm - 1e-10).ceil().max(1.) + 1.;
    if columns * rows > request.max_points as f64 {
        return Err(fail(
            "point_limit",
            "投影网格超过256点，请缩小矩形或增大间距。",
        ));
    }
    for t in 0..m.positions.len() / 9 {
        budget.check(0)?;
        let p: [Vec3; 3] = std::array::from_fn(|i| vertex(&m.positions, t, i));
        if p.iter().flatten().any(|v| !v.is_finite() || v.abs() > 1e6) {
            return Err(fail("invalid_input", "模型坐标超出有效毫米范围。"));
        }
        let face = unit(&cross(&sub(&p[1], &p[0]), &sub(&p[2], &p[0])))
            .ok_or_else(|| fail("invalid_input", "模型含退化三角形。"))?;
        for i in 0..3 {
            let n = vertex(&m.normals, t, i);
            if n.iter().any(|v| !v.is_finite())
                || (norm(&n) - 1.).abs() > 1e-4
                || dot(&n, &face) <= 1e-6
            {
                return Err(fail(
                    "invalid_input",
                    "模型法向必须归一化且与三角形绕序同向。",
                ));
            }
        }
    }
    let origin = sample(m, request.anchor)?;
    let z = origin.normal;
    let reference = if norm(&sub(&[1., 0., 0.], &scale(z, z[0]))) < 1e-8 {
        [0., 1., 0.]
    } else {
        [1., 0., 0.]
    };
    let x = unit(&sub(&reference, &scale(z, dot(&reference, &z)))).unwrap();
    let y = unit(&cross(&z, &x)).unwrap();
    let project = |p: Vec3| {
        let d = sub(&p, &origin.position);
        [dot(&d, &x), dot(&d, &y)]
    };
    let plane_pose = frame(plus(origin.position, scale(z, s.offset_mm)), z, x)?;
    let mut triangles = vec![];
    let mut edges: BTreeMap<([i64; 3], [i64; 3]), Vec<Edge>> = BTreeMap::new();
    for t in 0..m.positions.len() / 9 {
        budget.check(1)?;
        let world: [Vec3; 3] = std::array::from_fn(|i| vertex(&m.positions, t, i));
        let p = world.map(project);
        let denominator = cross2(sub2(p[1], p[0]), sub2(p[2], p[0]));
        let face = unit(&cross(
            &sub(&world[1], &world[0]),
            &sub(&world[2], &world[0]),
        ))
        .unwrap();
        if dot(&face, &z) <= 1e-8
            || world
                .iter()
                .all(|p| dot(&sub(p, &origin.position), &z) > s.offset_mm + 1e-7)
        {
            continue;
        }
        // Only triangles intersecting the rectangle's bounds can contribute to its topology.
        if (0..2).any(|axis| {
            let half = if axis == 0 {
                s.width_mm / 2.
            } else {
                s.height_mm / 2.
            };
            p.iter().all(|v| v[axis] < -half - 1e-7) || p.iter().all(|v| v[axis] > half + 1e-7)
        }) {
            continue;
        }
        triangles.push(Triangle {
            index: t,
            p,
            denominator,
        });
        let face = unit(&cross(
            &sub(&world[1], &world[0]),
            &sub(&world[2], &world[0]),
        ))
        .unwrap();
        for (a, b) in [(0, 1), (1, 2), (2, 0)] {
            budget.check(1)?;
            let ka = world[a].map(|v| (v * 1e6 + 0.5).floor() as i64);
            let kb = world[b].map(|v| (v * 1e6 + 0.5).floor() as i64);
            let forward = ka < kb;
            let (a, b, key) = if forward {
                (a, b, (ka, kb))
            } else {
                (b, a, (kb, ka))
            };
            edges.entry(key).or_default().push(Edge {
                a: world[a],
                b: world[b],
                na: vertex(&m.normals, t, a),
                nb: vertex(&m.normals, t, b),
                face,
                forward,
            });
        }
    }
    for adjacent in edges.values() {
        budget.check(1)?;
        let e = &adjacent[0];
        if !crosses_interior(project(e.a), project(e.b), s.width_mm, s.height_mm) {
            continue;
        }
        if adjacent.len() != 2 || adjacent[0].forward == adjacent[1].forward {
            return Err(fail(
                "surface_hole",
                "矩形跨越孔洞、模型边缘或非流形表面，请缩小矩形。",
            ));
        }
        let other = &adjacent[1];
        if angle(e.face, other.face) > 45. + 1e-6
            || angle(e.na, other.na) > request.max_normal_step_deg + 1e-6
            || angle(e.nb, other.nb) > request.max_normal_step_deg + 1e-6
        {
            return Err(fail(
                "normal_discontinuity",
                "矩形跨越锐边或不连续法向，请缩小矩形。",
            ));
        }
    }
    let mut points: Vec<SurfacePoint> = vec![];
    let mut row_offsets = vec![];
    let mut max_orientation_step_deg: f64 = 0.;
    for row in 0..rows as usize {
        row_offsets.push(points.len());
        for column_order in 0..columns as usize {
            let column = if row % 2 == 0 {
                column_order
            } else {
                columns as usize - 1 - column_order
            };
            let u = if column == columns as usize - 1 {
                s.width_mm
            } else {
                (column as f64 * s.u_spacing_mm).min(s.width_mm)
            };
            let v = if row == rows as usize - 1 {
                s.height_mm
            } else {
                (row as f64 * s.v_spacing_mm).min(s.height_mm)
            };
            let p = [u - s.width_mm / 2., v - s.height_mm / 2.];
            let mut hit: Option<Sample> = None;
            for t in &triangles {
                budget.check(1)?;
                let bary = t.barycentric(p);
                if bary.iter().any(|v| *v < -1e-8 || *v > 1. + 1e-8) {
                    continue;
                }
                let clamped = bary.map(|v| v.clamp(0., 1.));
                let total = clamped.iter().sum::<f64>();
                let candidate = sample(
                    m,
                    SurfaceAnchor {
                        triangle_index: t.index,
                        barycentric: clamped.map(|v| v / total),
                    },
                )?;
                if dot(&sub(&candidate.position, &origin.position), &z) > s.offset_mm + 1e-7 {
                    continue;
                }
                if let Some(previous) = hit {
                    if norm(&sub(&previous.position, &candidate.position)) > 1e-5 {
                        return Err(fail(
                            "ambiguous_surface",
                            "矩形投影遇到重叠多层表面，请选择单值区域。",
                        ));
                    }
                    if angle(previous.normal, candidate.normal) > request.max_normal_step_deg + 1e-6
                    {
                        return Err(fail("normal_discontinuity", "投影交点法向不连续。"));
                    }
                    if candidate.anchor.triangle_index < previous.anchor.triangle_index {
                        hit = Some(candidate);
                    }
                } else {
                    hit = Some(candidate);
                }
            }
            let hit = hit.ok_or_else(|| {
                fail(
                    "surface_hole",
                    "投影点未命中表面，请缩小矩形或增大平面偏移。",
                )
            })?;
            let normal = scale(hit.normal, if s.reverse_normal { -1. } else { 1. });
            let mut pose = frame(hit.position, normal, x)?;
            if let Some(previous) = points.last() {
                if previous
                    .pose
                    .orientation
                    .iter()
                    .zip(pose.orientation)
                    .map(|(a, b)| a * b)
                    .sum::<f64>()
                    < 0.
                {
                    pose.orientation = pose.orientation.map(|v| -v);
                }
                let step = quaternion_distance_deg(&previous.pose.orientation, &pose.orientation);
                if angle(previous.normal, normal) > request.max_normal_step_deg + 1e-6
                    || step > request.max_normal_step_deg + 1e-6
                {
                    return Err(fail(
                        "normal_discontinuity",
                        "相邻投影点的法向或姿态变化过大，请增大密集度。",
                    ));
                }
                max_orientation_step_deg = max_orientation_step_deg.max(step);
            }
            points.push(SurfacePoint {
                pose,
                normal,
                anchor: hit.anchor,
                uv: [u / s.width_mm, v / s.height_mm],
                row,
            });
        }
    }
    budget.check(1)?;
    Ok(ProjectionSuccess {
        points,
        row_offsets,
        plane_pose,
        width_mm: s.width_mm,
        height_mm: s.height_mm,
        max_orientation_step_deg,
        warnings: vec!["点间距在投影平面内测量；曲面上的实际间距可能更大。".into()],
    })
}
pub fn plan_projection(request: &ProjectionRequest, cancel: &AtomicBool) -> ProjectionResult {
    match generate(request, cancel) {
        Ok(value) => ProjectionResult::Success(value),
        Err(error) => ProjectionResult::Failure(error),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn request() -> ProjectionRequest {
        ProjectionRequest {
            mesh: SurfaceMesh {
                positions: vec![
                    -10., -10., 0., 10., -10., 0., 10., 10., 0., -10., -10., 0., 10., 10., 0.,
                    -10., 10., 0.,
                ],
                normals: [0., 0., 1.].repeat(6),
            },
            anchor: SurfaceAnchor {
                triangle_index: 0,
                barycentric: [0.5, 0., 0.5],
            },
            settings: ProjectionSettings {
                width_mm: 8.,
                height_mm: 6.,
                u_spacing_mm: 3.,
                v_spacing_mm: 3.,
                offset_mm: 10.,
                reverse_normal: false,
            },
            max_normal_step_deg: 30.,
            max_points: 256,
        }
    }
    #[test]
    fn grid_has_real_anchors_and_fixed_roll() {
        let r = request();
        let ProjectionResult::Success(result) = plan_projection(&r, &AtomicBool::new(false)) else {
            panic!("expected grid")
        };
        assert_eq!(result.points.len(), 12);
        assert_eq!(result.row_offsets, vec![0, 4, 8]);
        assert_eq!(result.plane_pose.position, [0., 0., 10.]);
        assert!(norm(&sub(&result.points[0].pose.position, &[-4., -3., 0.])) < 1e-10);
        assert!(norm(&sub(&result.points[4].pose.position, &[4., 0., 0.])) < 1e-10);
        assert!(result
            .points
            .iter()
            .all(|p| p.pose.orientation == [1., 0., 0., 0.]));
    }
    #[test]
    fn mesh_beyond_100000_triangles_preserves_high_index_anchors() {
        let mut r = request();
        let mut positions = [100., 0., 0., 100., 1., 0., 100., 0., 1.].repeat(100_000);
        let mut normals = [1., 0., 0.].repeat(300_000);
        positions.extend(r.mesh.positions);
        normals.extend(r.mesh.normals);
        r.mesh = SurfaceMesh { positions, normals };
        r.anchor.triangle_index += 100_000;
        let result = plan_projection(&r, &AtomicBool::new(false));
        let ProjectionResult::Success(result) = result else {
            panic!("expected large-mesh projection: {result:?}")
        };
        assert_eq!(result.points.len(), 12);
        assert!(result.points.iter().all(|point| point.anchor.triangle_index >= 100_000));
        assert!(norm(&sub(&result.points[0].pose.position, &[-4., -3., 0.])) < 1e-10);
    }
    #[test]
    fn reverse_only_changes_tool_normal() {
        let mut r = request();
        r.settings.reverse_normal = true;
        let ProjectionResult::Success(result) = plan_projection(&r, &AtomicBool::new(false)) else {
            panic!("expected grid")
        };
        assert_eq!(result.points[0].normal, [0., 0., -1.]);
        assert_eq!(result.plane_pose.orientation, [1., 0., 0., 0.]);
        assert!(norm(&sub(&result.points[0].pose.position, &[-4., -3., 0.])) < 1e-10);
    }
    #[test]
    fn rejects_holes_and_layers() {
        let mut r = request();
        r.settings.width_mm = 30.;
        assert!(matches!(
            plan_projection(&r, &AtomicBool::new(false)),
            ProjectionResult::Failure(_)
        ));
        r = request();
        let extra = r
            .mesh
            .positions
            .iter()
            .enumerate()
            .map(|(i, v)| if i % 3 == 2 { v - 1. } else { *v })
            .collect::<Vec<_>>();
        r.mesh.positions.extend(extra);
        r.mesh.normals.extend([0., 0., 1.].repeat(6));
        let ProjectionResult::Failure(failure) = plan_projection(&r, &AtomicBool::new(false))
        else {
            panic!("expected ambiguous")
        };
        assert_eq!(failure.code, "ambiguous_surface");
    }
    #[test]
    fn catches_unsampled_hole_and_ignores_opposite_backface() {
        let mut r = request();
        r.mesh.positions.clear();
        r.mesh.normals.clear();
        let coordinates = [-10., -1., 1., 10.];
        for x in 0..3 {
            for y in 0..3 {
                if x == 1 && y == 1 {
                    continue;
                }
                let (a, b, c, d) = (
                    coordinates[x],
                    coordinates[x + 1],
                    coordinates[y],
                    coordinates[y + 1],
                );
                r.mesh
                    .positions
                    .extend([a, c, 0., b, c, 0., b, d, 0., a, c, 0., b, d, 0., a, d, 0.]);
                r.mesh.normals.extend([0., 0., 1.].repeat(6));
            }
        }
        r.anchor = SurfaceAnchor {
            triangle_index: 0,
            barycentric: [0., 0., 1.],
        };
        r.settings.width_mm = 8.;
        r.settings.height_mm = 8.;
        r.settings.u_spacing_mm = 8.;
        r.settings.v_spacing_mm = 8.;
        let ProjectionResult::Failure(failure) = plan_projection(&r, &AtomicBool::new(false))
        else {
            panic!("hole between samples must fail")
        };
        assert_eq!(failure.code, "surface_hole");
        r = request();
        r.mesh.positions.extend([
            -10., -10., -1., 10., 10., -1., 10., -10., -1., -10., -10., -1., -10., 10., -1., 10.,
            10., -1.,
        ]);
        r.mesh.normals.extend([0., 0., -1.].repeat(6));
        assert!(matches!(
            plan_projection(&r, &AtomicBool::new(false)),
            ProjectionResult::Success(_)
        ));
    }
    #[test]
    fn rejects_invalid_and_cancelled() {
        let mut r = request();
        r.settings.u_spacing_mm = 0.;
        assert!(matches!(
            plan_projection(&r, &AtomicBool::new(false)),
            ProjectionResult::Failure(_)
        ));
        r = request();
        r.settings.u_spacing_mm = 0.001;
        assert!(matches!(
            plan_projection(&r, &AtomicBool::new(false)),
            ProjectionResult::Failure(_)
        ));
        r = request();
        let ProjectionResult::Failure(failure) = plan_projection(&r, &AtomicBool::new(true)) else {
            panic!("expected cancel")
        };
        assert_eq!(failure.code, "cancelled");
    }
}
