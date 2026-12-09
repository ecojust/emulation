//! Actual pinned CAD triangles, with a reusable BVH and explicit uncertain interiors.
//! A topologically closed mesh defines an even/odd volume here; this is
//! not a certification of manufacturing geometry, absence of self-intersections,
//! robot self-collision, or continuous path clearance.
use crate::math::{cross, dot, norm, sub};
use crate::types::Vec3;
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::OnceLock;

pub(crate) const CONTACT_EPSILON_MM: f64 = 1e-6;
const LEAF_TRIANGLES: usize = 8;
const MAX_TRIANGLES: usize = 500_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Contact {
    Hit,
    Clear,
    Uncertain,
}

#[derive(Clone, Copy)]
pub(crate) struct QueryBox {
    pub center: Vec3,
    pub axes: [Vec3; 3],
    pub half: Vec3,
}

#[derive(Clone, Copy, Debug)]
struct Bounds {
    min: Vec3,
    max: Vec3,
}

impl Bounds {
    fn empty() -> Self {
        Self {
            min: [f64::INFINITY; 3],
            max: [f64::NEG_INFINITY; 3],
        }
    }
    fn add(&mut self, point: &Vec3) {
        for axis in 0..3 {
            self.min[axis] = self.min[axis].min(point[axis]);
            self.max[axis] = self.max[axis].max(point[axis]);
        }
    }
    fn overlaps(&self, other: &Self) -> bool {
        (0..3).all(|axis| {
            self.max[axis] + CONTACT_EPSILON_MM >= other.min[axis]
                && other.max[axis] + CONTACT_EPSILON_MM >= self.min[axis]
        })
    }
    fn ray_intersects(&self, origin: &Vec3, direction: &Vec3) -> bool {
        let mut near: f64 = 0.;
        let mut far = f64::INFINITY;
        for axis in 0..3 {
            if direction[axis].abs() < 1e-15 {
                if origin[axis] < self.min[axis] - CONTACT_EPSILON_MM
                    || origin[axis] > self.max[axis] + CONTACT_EPSILON_MM
                {
                    return false;
                }
            } else {
                let a = (self.min[axis] - CONTACT_EPSILON_MM - origin[axis]) / direction[axis];
                let b = (self.max[axis] + CONTACT_EPSILON_MM - origin[axis]) / direction[axis];
                near = near.max(a.min(b));
                far = far.min(a.max(b));
                if near > far {
                    return false;
                }
            }
        }
        true
    }
}

#[derive(Clone, Copy)]
struct Triangle {
    vertices: [Vec3; 3],
    bounds: Bounds,
}

impl Triangle {
    fn new(vertices: [Vec3; 3]) -> Self {
        let mut bounds = Bounds::empty();
        for vertex in &vertices {
            bounds.add(vertex);
        }
        Self { vertices, bounds }
    }
    fn centroid(&self, axis: usize) -> f64 {
        (self.vertices[0][axis] + self.vertices[1][axis] + self.vertices[2][axis]) / 3.
    }
}

struct Node {
    bounds: Bounds,
    children: Option<[usize; 2]>,
    start: usize,
    count: usize,
}

pub(crate) struct TriangleMesh {
    triangles: Vec<Triangle>,
    order: Vec<usize>,
    nodes: Vec<Node>,
    closed_oriented: bool,
    component_points: Vec<Vec3>,
}

fn cancelled(cancel: &AtomicBool) -> Result<(), String> {
    if cancel.load(Ordering::Relaxed) {
        Err("干涉检查已取消。".into())
    } else {
        Ok(())
    }
}

fn check_cancel<F: FnMut() -> bool>(cancel: &mut F) -> Result<(), String> {
    if cancel() { Err("干涉检查已取消。".into()) } else { Ok(()) }
}

impl TriangleMesh {
    pub(crate) fn from_stl(bytes: &[u8], cancel: &AtomicBool) -> Result<Self, String> {
        Self::from_stl_scaled(bytes, &[1.; 3], cancel)
    }
    pub(crate) fn from_stl_scaled(
        bytes: &[u8],
        scale: &Vec3,
        cancel: &AtomicBool,
    ) -> Result<Self, String> {
        if scale
            .iter()
            .any(|value| !value.is_finite() || *value <= 0. || *value > 1_000_000.)
        {
            return Err("机器人网格缩放无效。".into());
        }
        cancelled(cancel)?;
        if bytes.len() < 84 {
            return Err("机器人三角网格资料不完整。".into());
        }
        let count = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
        if count == 0 || count > MAX_TRIANGLES || bytes.len() != 84 + count * 50 {
            return Err("机器人 STL 三角数量或文件长度无效。".into());
        }
        let mut triangles = Vec::with_capacity(count);
        let mut vertices: HashMap<[u32; 3], u32> = HashMap::new();
        let mut edges: HashMap<(u32, u32), (u32, i32)> = HashMap::new();
        let mut closed_oriented = true;
        for index in 0..count {
            if index % 256 == 0 {
                cancelled(cancel)?;
            }
            let mut points = [[0.; 3]; 3];
            let mut ids = [0; 3];
            for vertex in 0..3 {
                let mut key = [0; 3];
                for axis in 0..3 {
                    let offset = 84 + index * 50 + 12 + vertex * 12 + axis * 4;
                    let value = f32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap());
                    if !value.is_finite() || value.abs() > 1_000_000. {
                        return Err("机器人 STL 包含无效顶点。".into());
                    }
                    key[axis] = if value == 0. { 0 } else { value.to_bits() };
                    points[vertex][axis] = f64::from(value) * scale[axis];
                    if points[vertex][axis].abs() > 1_000_000. {
                        return Err("机器人网格缩放后超出有效范围。".into());
                    }
                }
                let next = vertices.len() as u32;
                ids[vertex] = *vertices.entry(key).or_insert(next);
            }
            let area = norm(&cross(
                &sub(&points[1], &points[0]),
                &sub(&points[2], &points[0]),
            ));
            // Do not repair or weld the source. Degenerate facets make the
            // interior uncertain and are excluded from surface-contact hits.
            if area <= 1e-12 {
                closed_oriented = false;
            } else {
                for edge in 0..3 {
                    let (a, b) = (ids[edge], ids[(edge + 1) % 3]);
                    let entry = edges.entry((a.min(b), a.max(b))).or_default();
                    entry.0 += 1;
                    entry.1 += if a < b { 1 } else { -1 };
                }
            }
            triangles.push(Triangle::new(points));
        }
        for (index, edge) in edges.values().enumerate() {
            if index % 512 == 0 {
                cancelled(cancel)?;
            }
            closed_oriented &= edge.0 == 2 && edge.1 == 0;
        }
        drop(vertices);
        drop(edges);
        let component_points = component_points(&triangles, &mut || cancel.load(Ordering::Relaxed))?;
        let mut order: Vec<_> = (0..count).collect();
        let mut nodes = Vec::with_capacity(count / 2);
        build_node(&triangles, &mut order, 0, &mut nodes, &mut || cancel.load(Ordering::Relaxed))?;
        cancelled(cancel)?;
        Ok(Self {
            triangles,
            order,
            nodes,
            closed_oriented,
            component_points,
        })
    }

    /// Imported geometry is already in millimetres, with all source scale baked in.
    /// There is no model triangle-count limit; construction remains cancellable.
    pub(crate) fn from_positions(positions: &[f64], cancel: &AtomicBool) -> Result<Self, String> {
        Self::from_positions_cancellable(positions, &mut || cancel.load(Ordering::Relaxed))
    }

    pub(crate) fn from_positions_cancellable<F: FnMut() -> bool>(positions: &[f64], cancel: &mut F) -> Result<Self, String> {
        check_cancel(cancel)?;
        if positions.is_empty() || positions.len() % 9 != 0 {
            return Err("工件网格需包含完整的三角形顶点。".into());
        }
        let mut triangles = Vec::with_capacity(positions.len() / 9);
        let mut vertices: HashMap<[u64; 3], usize> = HashMap::new();
        let mut edges: HashMap<(usize, usize), (usize, i64)> = HashMap::new();
        for (index, values) in positions.chunks_exact(9).enumerate() {
            if index % 256 == 0 {
                check_cancel(cancel)?;
            }
            if values
                .iter()
                .any(|value| !value.is_finite() || value.abs() > 1_000_000.)
            {
                return Err("工件网格包含无效的毫米顶点。".into());
            }
            let points: [Vec3; 3] =
                std::array::from_fn(|vertex| std::array::from_fn(|axis| values[vertex * 3 + axis]));
            if norm(&cross(
                &sub(&points[1], &points[0]),
                &sub(&points[2], &points[0]),
            )) <= 1e-10
            {
                return Err("工件网格包含退化三角形。".into());
            }
            let ids: [usize; 3] = points.map(|point| {
                let next = vertices.len();
                *vertices.entry(vertex_key(&point)).or_insert(next)
            });
            for edge in 0..3 {
                let (a, b) = (ids[edge], ids[(edge + 1) % 3]);
                let entry = edges.entry((a.min(b), a.max(b))).or_default();
                entry.0 += 1;
                entry.1 += if a < b { 1 } else { -1 };
            }
            triangles.push(Triangle::new(points));
        }
        let mut closed_oriented = true;
        for (index, edge) in edges.values().enumerate() {
            if index % 512 == 0 {
                check_cancel(cancel)?;
            }
            closed_oriented &= edge.0 == 2 && edge.1 == 0;
        }
        drop(vertices);
        drop(edges);
        let component_points = component_points(&triangles, cancel)?;
        let mut order: Vec<_> = (0..triangles.len()).collect();
        let mut nodes = Vec::with_capacity(triangles.len() / 2);
        build_node(&triangles, &mut order, 0, &mut nodes, cancel)?;
        check_cancel(cancel)?;
        Ok(Self {
            triangles,
            order,
            nodes,
            closed_oriented,
            component_points,
        })
    }

    /// True mesh contact, followed by complete-component containment checks.
    /// `other_to_self` is a rigid row-major transform in millimetres. Exhausted
    /// work or ambiguous open interiors never produce a clear result.
    pub(crate) fn query_mesh(
        &self,
        other: &Self,
        other_to_self: &[f64; 16],
        cancel: &AtomicBool,
        budget: &mut usize,
    ) -> Result<Contact, String> {
        cancelled(cancel)?;
        validate_rigid(other_to_self)?;
        if !self.nodes[0]
            .bounds
            .overlaps(&transform_bounds(&other.nodes[0].bounds, other_to_self))
        {
            return Ok(Contact::Clear);
        }
        let mut stack = vec![(0, 0)];
        while let Some((left_index, right_index)) = stack.pop() {
            cancelled(cancel)?;
            if !spend(budget) {
                return Ok(Contact::Uncertain);
            }
            let left = &self.nodes[left_index];
            let right = &other.nodes[right_index];
            if !left
                .bounds
                .overlaps(&transform_bounds(&right.bounds, other_to_self))
            {
                continue;
            }
            match (left.children, right.children) {
                (Some(children), _) if right.children.is_none() || left.count >= right.count => {
                    stack.extend(children.map(|child| (child, right_index)));
                }
                (_, Some(children)) => stack.extend(children.map(|child| (left_index, child))),
                (None, None) => {
                    for b in right.start..right.start + right.count {
                        let original = &other.triangles[other.order[b]];
                        let transformed = Triangle::new(
                            original
                                .vertices
                                .map(|point| transform_point(&point, other_to_self)),
                        );
                        for a in left.start..left.start + left.count {
                            cancelled(cancel)?;
                            if !spend(budget) {
                                return Ok(Contact::Uncertain);
                            }
                            let triangle = &self.triangles[self.order[a]];
                            if triangle.bounds.overlaps(&transformed.bounds)
                                && triangles_intersect(triangle, &transformed)
                            {
                                return Ok(Contact::Hit);
                            }
                        }
                    }
                }
                _ => unreachable!(),
            }
        }
        // With disjoint surfaces, membership is constant within each connected
        // component. Test every component, including disconnected/nested shells.
        let mut uncertain = !self.closed_oriented || !other.closed_oriented;
        if self.closed_oriented {
            for point in &other.component_points {
                match self.contains_point(&transform_point(point, other_to_self), cancel, budget)? {
                    Contact::Hit => return Ok(Contact::Hit),
                    Contact::Uncertain => uncertain = true,
                    Contact::Clear => (),
                }
            }
        }
        if other.closed_oriented {
            for point in &self.component_points {
                match other.contains_point(
                    &inverse_transform_point(point, other_to_self),
                    cancel,
                    budget,
                )? {
                    Contact::Hit => return Ok(Contact::Hit),
                    Contact::Uncertain => uncertain = true,
                    Contact::Clear => (),
                }
            }
        }
        cancelled(cancel)?;
        Ok(if uncertain {
            Contact::Uncertain
        } else {
            Contact::Clear
        })
    }

    fn contains_point(
        &self,
        point: &Vec3,
        cancel: &AtomicBool,
        budget: &mut usize,
    ) -> Result<Contact, String> {
        let bounds = &self.nodes[0].bounds;
        if (0..3).any(|axis| {
            point[axis] < bounds.min[axis] - CONTACT_EPSILON_MM
                || point[axis] > bounds.max[axis] + CONTACT_EPSILON_MM
        }) {
            return Ok(Contact::Clear);
        }
        let mut classification = None;
        let mut confirmations = 0;
        for direction in [
            [1., 0.3713906763541037, 0.7135814171270493],
            [-0.519697, 1., 0.291731],
            [0.213127, -0.638273, 1.],
        ] {
            let length = norm(&direction);
            let direction = direction.map(|component| component / length);
            if let Some(crossings) =
                self.ray_crossings_bounded(point, &direction, &mut || cancel.load(Ordering::Relaxed), budget)?
            {
                let inside = crossings % 2 != 0;
                if classification.is_some_and(|previous| previous != inside) {
                    return Ok(Contact::Uncertain);
                }
                classification = Some(inside);
                confirmations += 1;
            }
        }
        Ok(if confirmations < 2 || *budget == 0 {
            Contact::Uncertain
        } else if classification == Some(true) {
            Contact::Hit
        } else {
            Contact::Clear
        })
    }

    pub(crate) fn query(&self, query: &QueryBox, cancel: &AtomicBool) -> Result<Contact, String> {
        self.query_cancellable(query, &mut || cancel.load(Ordering::Relaxed))
    }

    pub(crate) fn query_cancellable<F: FnMut() -> bool>(&self, query: &QueryBox, cancel: &mut F) -> Result<Contact, String> {
        check_cancel(cancel)?;
        let world_half: Vec3 = std::array::from_fn(|axis| {
            (0..3)
                .map(|i| query.axes[i][axis].abs() * (query.half[i] + CONTACT_EPSILON_MM))
                .sum()
        });
        let bounds = Bounds {
            min: std::array::from_fn(|axis| query.center[axis] - world_half[axis]),
            max: std::array::from_fn(|axis| query.center[axis] + world_half[axis]),
        };
        if !self.nodes[0].bounds.overlaps(&bounds) {
            return Ok(Contact::Clear);
        }
        let mut stack = vec![0];
        while let Some(index) = stack.pop() {
            check_cancel(cancel)?;
            let node = &self.nodes[index];
            if !node.bounds.overlaps(&bounds) {
                continue;
            }
            if let Some(children) = node.children {
                stack.extend(children);
            } else {
                for position in node.start..node.start + node.count {
                    let triangle = &self.triangles[self.order[position]];
                    if triangle.bounds.overlaps(&bounds) && triangle_intersects_box(triangle, query)
                    {
                        check_cancel(cancel)?;
                        return Ok(Contact::Hit);
                    }
                }
            }
        }
        if !self.closed_oriented {
            return Ok(Contact::Uncertain);
        }
        // Surface disjointness makes membership constant throughout this convex box.
        // Count crossings over the complete mesh to preserve nested cavities.
        let directions = [
            [1., 0.3713906763541037, 0.7135814171270493],
            [-0.519697, 1., 0.291731],
            [0.213127, -0.638273, 1.],
        ];
        let mut classification = None;
        let mut confirmations = 0;
        for direction in directions {
            let length = norm(&direction);
            let direction = direction.map(|component| component / length);
            if let Some(crossings) = self.ray_crossings_cancellable(&query.center, &direction, cancel)? {
                let inside = crossings % 2 != 0;
                if classification.is_some_and(|previous| previous != inside) {
                    return Ok(Contact::Uncertain);
                }
                classification = Some(inside);
                confirmations += 1;
            }
        }
        check_cancel(cancel)?;
        Ok(if confirmations < 2 {
            Contact::Uncertain
        } else if classification == Some(true) {
            Contact::Hit
        } else {
            Contact::Clear
        })
    }

    fn ray_crossings(
        &self,
        origin: &Vec3,
        direction: &Vec3,
        cancel: &AtomicBool,
    ) -> Result<Option<i32>, String> {
        self.ray_crossings_cancellable(origin, direction, &mut || cancel.load(Ordering::Relaxed))
    }

    fn ray_crossings_cancellable<F: FnMut() -> bool>(
        &self, origin: &Vec3, direction: &Vec3, cancel: &mut F,
    ) -> Result<Option<i32>, String> {
        let mut budget = usize::MAX;
        self.ray_crossings_bounded(origin, direction, cancel, &mut budget)
    }

    fn ray_crossings_bounded<F: FnMut() -> bool>(
        &self,
        origin: &Vec3,
        direction: &Vec3,
        cancel: &mut F,
        budget: &mut usize,
    ) -> Result<Option<i32>, String> {
        let mut stack = vec![0];
        let mut crossings = 0;
        while let Some(index) = stack.pop() {
            check_cancel(cancel)?;
            if !spend(budget) {
                return Ok(None);
            }
            let node = &self.nodes[index];
            if !node.bounds.ray_intersects(origin, direction) {
                continue;
            }
            if let Some(children) = node.children {
                stack.extend(children);
            } else {
                for position in node.start..node.start + node.count {
                    if !spend(budget) {
                        return Ok(None);
                    }
                    let triangle = &self.triangles[self.order[position]];
                    if !triangle.bounds.ray_intersects(origin, direction) {
                        continue;
                    }
                    match ray_crossing(triangle, origin, direction) {
                        Some(crossing) => crossings += crossing,
                        None => return Ok(None),
                    }
                }
            }
        }
        Ok(Some(crossings))
    }
}

fn spend(budget: &mut usize) -> bool {
    if *budget == 0 {
        false
    } else {
        *budget -= 1;
        true
    }
}

fn vertex_key(point: &Vec3) -> [u64; 3] {
    point.map(|value| if value == 0. { 0 } else { value.to_bits() })
}

fn component_points<F: FnMut() -> bool>(triangles: &[Triangle], cancel: &mut F) -> Result<Vec<Vec3>, String> {
    fn root(parents: &mut [usize], mut index: usize) -> usize {
        while parents[index] != index {
            parents[index] = parents[parents[index]];
            index = parents[index];
        }
        index
    }
    let mut parents: Vec<_> = (0..triangles.len()).collect();
    let mut vertices: HashMap<[u64; 3], usize> = HashMap::new();
    for (index, triangle) in triangles.iter().enumerate() {
        if index % 256 == 0 {
            check_cancel(cancel)?;
        }
        for point in &triangle.vertices {
            let previous = *vertices.entry(vertex_key(point)).or_insert(index);
            let a = root(&mut parents, index);
            let b = root(&mut parents, previous);
            parents[a.max(b)] = a.min(b);
        }
    }
    let mut points = Vec::new();
    for (index, triangle) in triangles.iter().enumerate() {
        if index % 256 == 0 {
            check_cancel(cancel)?;
        }
        if root(&mut parents, index) == index {
            points.push(triangle.vertices[0]);
        }
    }
    Ok(points)
}

fn validate_rigid(matrix: &[f64; 16]) -> Result<(), String> {
    if matrix.iter().any(|value| !value.is_finite())
        || matrix[12..15].iter().any(|value| value.abs() > 1e-10)
        || (matrix[15] - 1.).abs() > 1e-10
    {
        return Err("网格干涉变换无效。".into());
    }
    let rows: [Vec3; 3] =
        std::array::from_fn(|row| std::array::from_fn(|column| matrix[row * 4 + column]));
    for a in 0..3 {
        for b in 0..3 {
            if (dot(&rows[a], &rows[b]) - if a == b { 1. } else { 0. }).abs() > 1e-8 {
                return Err("网格干涉需要刚体变换。".into());
            }
        }
    }
    if (dot(&cross(&rows[0], &rows[1]), &rows[2]) - 1.).abs() > 1e-8 {
        return Err("网格干涉变换方向无效。".into());
    }
    Ok(())
}

fn transform_point(point: &Vec3, matrix: &[f64; 16]) -> Vec3 {
    std::array::from_fn(|row| {
        matrix[row * 4 + 3]
            + (0..3)
                .map(|column| matrix[row * 4 + column] * point[column])
                .sum::<f64>()
    })
}

fn inverse_transform_point(point: &Vec3, matrix: &[f64; 16]) -> Vec3 {
    let displacement: Vec3 = std::array::from_fn(|axis| point[axis] - matrix[axis * 4 + 3]);
    std::array::from_fn(|row| {
        (0..3)
            .map(|column| matrix[column * 4 + row] * displacement[column])
            .sum()
    })
}

fn transform_bounds(bounds: &Bounds, matrix: &[f64; 16]) -> Bounds {
    let mut result = Bounds::empty();
    for corner in 0..8 {
        let point = std::array::from_fn(|axis| {
            if corner & (1 << axis) == 0 {
                bounds.min[axis]
            } else {
                bounds.max[axis]
            }
        });
        result.add(&transform_point(&point, matrix));
    }
    result
}

/// Separating axes for two convex triangles, including in-plane axes for
/// coplanar faces; expanded projections treat contacts within 1e-6 mm as touch.
fn triangles_intersect(a: &Triangle, b: &Triangle) -> bool {
    let edges = |triangle: &Triangle| {
        [
            sub(&triangle.vertices[1], &triangle.vertices[0]),
            sub(&triangle.vertices[2], &triangle.vertices[1]),
            sub(&triangle.vertices[0], &triangle.vertices[2]),
        ]
    };
    let ae = edges(a);
    let be = edges(b);
    let an = cross(&ae[0], &ae[1]);
    let bn = cross(&be[0], &be[1]);
    if norm(&an) <= 1e-12 || norm(&bn) <= 1e-12 {
        return false;
    }
    let separated = |axis: Vec3| {
        let length = norm(&axis);
        if length <= 1e-30 {
            return false;
        }
        let axis = axis.map(|value| value / length);
        let projections = |triangle: &Triangle| {
            triangle
                .vertices
                .map(|point| dot(&sub(&point, &a.vertices[0]), &axis))
        };
        let ap = projections(a);
        let bp = projections(b);
        let amin = ap.into_iter().fold(f64::INFINITY, f64::min);
        let amax = ap.into_iter().fold(f64::NEG_INFINITY, f64::max);
        let bmin = bp.into_iter().fold(f64::INFINITY, f64::min);
        let bmax = bp.into_iter().fold(f64::NEG_INFINITY, f64::max);
        amax + CONTACT_EPSILON_MM < bmin || bmax + CONTACT_EPSILON_MM < amin
    };
    if separated(an) || separated(bn) {
        return false;
    }
    for edge in ae {
        if separated(cross(&an, &edge)) {
            return false;
        }
        for other in be {
            if separated(cross(&edge, &other)) {
                return false;
            }
        }
    }
    for edge in be {
        if separated(cross(&bn, &edge)) {
            return false;
        }
    }
    true
}

fn build_node<F: FnMut() -> bool>(
    triangles: &[Triangle],
    order: &mut [usize],
    start: usize,
    nodes: &mut Vec<Node>,
    cancel: &mut F,
) -> Result<usize, String> {
    check_cancel(cancel)?;
    let mut bounds = Bounds::empty();
    for (index, &triangle) in order.iter().enumerate() {
        if index % 512 == 0 {
            check_cancel(cancel)?;
        }
        bounds.add(&triangles[triangle].bounds.min);
        bounds.add(&triangles[triangle].bounds.max);
    }
    let index = nodes.len();
    nodes.push(Node {
        bounds,
        children: None,
        start,
        count: order.len(),
    });
    if order.len() > LEAF_TRIANGLES {
        let axis = (0..3)
            .max_by(|&a, &b| {
                (bounds.max[a] - bounds.min[a]).total_cmp(&(bounds.max[b] - bounds.min[b]))
            })
            .unwrap();
        let middle = order.len() / 2;
        order.select_nth_unstable_by(middle, |&a, &b| {
            triangles[a]
                .centroid(axis)
                .total_cmp(&triangles[b].centroid(axis))
                .then(a.cmp(&b))
        });
        check_cancel(cancel)?;
        let (left, right) = order.split_at_mut(middle);
        let children = [
            build_node(triangles, left, start, nodes, cancel)?,
            build_node(triangles, right, start + middle, nodes, cancel)?,
        ];
        nodes[index].children = Some(children);
    }
    Ok(index)
}

fn triangle_intersects_box(triangle: &Triangle, query: &QueryBox) -> bool {
    if norm(&cross(
        &sub(&triangle.vertices[1], &triangle.vertices[0]),
        &sub(&triangle.vertices[2], &triangle.vertices[0]),
    )) <= 1e-12
    {
        return false;
    }
    let points = triangle.vertices.map(|point| {
        let displacement = sub(&point, &query.center);
        std::array::from_fn(|axis| dot(&displacement, &query.axes[axis]))
    });
    let separated = |axis: Vec3| {
        let length = norm(&axis);
        if length <= 1e-15 {
            return false;
        }
        let values = points.map(|point| dot(&point, &axis));
        let min = values.into_iter().fold(f64::INFINITY, f64::min);
        let max = values.into_iter().fold(f64::NEG_INFINITY, f64::max);
        let radius: f64 = (0..3)
            .map(|i| (query.half[i] + CONTACT_EPSILON_MM) * axis[i].abs())
            .sum();
        min > radius || max < -radius
    };
    let world = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    if world.into_iter().any(separated) {
        return false;
    }
    let edges = [
        sub(&points[1], &points[0]),
        sub(&points[2], &points[1]),
        sub(&points[0], &points[2]),
    ];
    if separated(cross(&edges[0], &edges[1])) {
        return false;
    }
    !edges
        .into_iter()
        .any(|edge| world.into_iter().any(|axis| separated(cross(&edge, &axis))))
}

/// None means a ray touches an edge/vertex or lies in a facet plane: retry a different ray.
fn ray_crossing(triangle: &Triangle, origin: &Vec3, direction: &Vec3) -> Option<i32> {
    let a = triangle.vertices[0];
    let e1 = sub(&triangle.vertices[1], &a);
    let e2 = sub(&triangle.vertices[2], &a);
    let normal = cross(&e1, &e2);
    let area = norm(&normal);
    let p = cross(direction, &e2);
    let determinant = dot(&e1, &p);
    let displacement = sub(origin, &a);
    if determinant.abs() <= area * 1e-12 {
        return if dot(&normal, &displacement).abs() <= area * CONTACT_EPSILON_MM {
            None
        } else {
            Some(0)
        };
    }
    let u = dot(&displacement, &p) / determinant;
    if !(-1e-10..=1. + 1e-10).contains(&u) {
        return Some(0);
    }
    let q = cross(&displacement, &e1);
    let v = dot(direction, &q) / determinant;
    if v < -1e-10 || u + v > 1. + 1e-10 {
        return Some(0);
    }
    let distance = dot(&e2, &q) / determinant;
    if distance < -CONTACT_EPSILON_MM {
        return Some(0);
    }
    if distance <= CONTACT_EPSILON_MM || u <= 1e-9 || v <= 1e-9 || 1. - u - v <= 1e-9 {
        return None;
    }
    Some(1)
}

static MESHES: [OnceLock<TriangleMesh>; 14] = [const { OnceLock::new() }; 14];

pub(crate) fn pinned_mesh(
    model_id: &str,
    link: usize,
    cancel: &AtomicBool,
) -> Result<&'static TriangleMesh, String> {
    cancelled(cancel)?;
    let offset = match model_id {
        "irb1100-4-0.475" => 0,
        "irb1100-4-0.58" => 7,
        _ => return Err("该机器人尚无经过核对的网格干涉模型。".into()),
    };
    if link > 6 {
        return Err("机器人网格部件编号无效。".into());
    }
    let cell = &MESHES[offset + link];
    if let Some(mesh) = cell.get() {
        return Ok(mesh);
    }
    let sources: [&[u8]; 14] = [
        include_bytes!("../../../public/models/irb1100-4-0.475/base_link.stl"),
        include_bytes!("../../../public/models/irb1100-4-0.475/link_1.stl"),
        include_bytes!("../../../public/models/irb1100-4-0.475/link_2.stl"),
        include_bytes!("../../../public/models/irb1100-4-0.475/link_3.stl"),
        include_bytes!("../../../public/models/irb1100-4-0.475/link_4.stl"),
        include_bytes!("../../../public/models/irb1100-4-0.475/link_5.stl"),
        include_bytes!("../../../public/models/irb1100-4-0.475/link_6.stl"),
        include_bytes!("../../../public/models/irb1100-4-0.58/base_link.stl"),
        include_bytes!("../../../public/models/irb1100-4-0.58/link_1.stl"),
        include_bytes!("../../../public/models/irb1100-4-0.58/link_2.stl"),
        include_bytes!("../../../public/models/irb1100-4-0.58/link_3.stl"),
        include_bytes!("../../../public/models/irb1100-4-0.58/link_4.stl"),
        include_bytes!("../../../public/models/irb1100-4-0.58/link_5.stl"),
        include_bytes!("../../../public/models/irb1100-4-0.58/link_6.stl"),
    ];
    let mesh = TriangleMesh::from_stl(sources[offset + link], cancel)?;
    cancelled(cancel)?;
    // A cancelled build never poisons the reusable cache. Concurrent successful
    // builders may race, but all construct the same immutable pinned geometry.
    let _ = cell.set(mesh);
    cancelled(cancel)?;
    cell.get()
        .ok_or_else(|| "机器人三角网格缓存初始化失败。".into())
}

#[cfg(test)]
mod tests {
    use super::*;
    const WORLD: [Vec3; 3] = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];

    fn query(center: Vec3, half: Vec3) -> QueryBox {
        QueryBox {
            center,
            half,
            axes: WORLD,
        }
    }
    fn stl(triangles: &[[Vec3; 3]]) -> Vec<u8> {
        let mut bytes = vec![0; 84 + triangles.len() * 50];
        bytes[80..84].copy_from_slice(&(triangles.len() as u32).to_le_bytes());
        for (i, triangle) in triangles.iter().enumerate() {
            for (vertex, point) in triangle.iter().enumerate() {
                for axis in 0..3 {
                    let offset = 84 + i * 50 + 12 + vertex * 12 + axis * 4;
                    bytes[offset..offset + 4].copy_from_slice(&(point[axis] as f32).to_le_bytes());
                }
            }
        }
        bytes
    }
    fn cube(half: f64, inward: bool) -> Vec<[Vec3; 3]> {
        let corners: [Vec3; 8] = std::array::from_fn(|i| {
            std::array::from_fn(|axis| if i & (1 << axis) == 0 { -half } else { half })
        });
        [
            [0, 4, 6],
            [0, 6, 2],
            [1, 3, 7],
            [1, 7, 5],
            [0, 1, 5],
            [0, 5, 4],
            [2, 6, 7],
            [2, 7, 3],
            [0, 3, 1],
            [0, 2, 3],
            [4, 5, 7],
            [4, 7, 6],
        ]
        .map(|indices| {
            let mut triangle = indices.map(|i| corners[i]);
            if inward {
                triangle.swap(1, 2);
            }
            triangle
        })
        .to_vec()
    }

    fn mesh(triangles: &[[Vec3; 3]]) -> TriangleMesh {
        TriangleMesh::from_positions(
            &triangles
                .iter()
                .flatten()
                .flatten()
                .copied()
                .collect::<Vec<_>>(),
            &AtomicBool::new(false),
        )
        .unwrap()
    }

    fn contact(a: &TriangleMesh, b: &TriangleMesh, transform: &[f64; 16]) -> Contact {
        a.query_mesh(b, transform, &AtomicBool::new(false), &mut 1_000_000)
            .unwrap()
    }

    #[test]
    fn mesh_pair_detects_coplanar_edge_vertex_and_crossing_contacts() {
        let a = mesh(&[[[0., 0., 0.], [2., 0., 0.], [0., 2., 0.]]]);
        for vertices in [
            [[0.2, 0.2, 0.], [0.5, 0.2, 0.], [0.2, 0.5, 0.]],
            [[0., 0., 0.], [-1., 0., 0.], [0., -1., 0.]],
            [[0., 0., 0.], [2., 0., 0.], [0., -1., 0.]],
            [[0.5, 0.5, -1.], [0.5, 0.5, 1.], [0.5, 1., 0.]],
        ] {
            assert_eq!(
                contact(&a, &mesh(&[vertices]), &crate::math::IDENTITY),
                Contact::Hit
            );
        }
        let separated = mesh(&[[[1.5, 1.5, 0.], [3., 1.5, 0.], [1.5, 3., 0.]]]);
        assert!(!triangles_intersect(
            &a.triangles[0],
            &separated.triangles[0]
        ));
        assert_eq!(
            contact(&a, &separated, &crate::math::IDENTITY),
            Contact::Uncertain,
            "overlapping bounds of open meshes cannot prove volume clearance"
        );
    }

    #[test]
    fn mesh_pair_rejects_false_overlapping_bounds_for_disjoint_closed_solids() {
        let vertices = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
        let triangles = [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]]
            .map(|face| face.map(|index| vertices[index]));
        let opposite = triangles.map(|face| face.map(|point| point.map(|value| 1. - value)));
        let a = mesh(&triangles);
        let b = mesh(&opposite);
        assert!(a.closed_oriented && b.closed_oriented);
        assert!(a.nodes[0].bounds.overlaps(&b.nodes[0].bounds));
        assert_eq!(contact(&a, &b, &crate::math::IDENTITY), Contact::Clear);
        assert_eq!(contact(&b, &a, &crate::math::IDENTITY), Contact::Clear);
    }

    #[test]
    fn mesh_pair_applies_rigid_rotation_and_translation_to_actual_triangles() {
        let a = mesh(&cube(1., false));
        let b = mesh(&cube(1., false));
        let c = std::f64::consts::FRAC_1_SQRT_2;
        let mut transform = [c, -c, 0., 2.3, c, c, 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.];
        assert_eq!(contact(&a, &b, &transform), Contact::Hit);
        transform[3] = 2.5;
        assert_eq!(contact(&a, &b, &transform), Contact::Clear);
    }

    #[test]
    fn mesh_pair_checks_all_components_and_both_containment_directions_with_cavities() {
        let outer = mesh(&cube(2., false));
        let inner = mesh(&cube(0.1, false));
        assert_eq!(
            contact(&outer, &inner, &crate::math::IDENTITY),
            Contact::Hit
        );
        assert_eq!(
            contact(&inner, &outer, &crate::math::IDENTITY),
            Contact::Hit
        );
        let mut hollow = cube(2., false);
        hollow.extend(cube(1., true));
        let hollow = mesh(&hollow);
        assert_eq!(hollow.component_points.len(), 2);
        assert_eq!(
            contact(&hollow, &inner, &crate::math::IDENTITY),
            Contact::Clear
        );
        let mut disconnected: Vec<_> = cube(0.1, false)
            .into_iter()
            .map(|face| face.map(|point| [point[0] + 5., point[1], point[2]]))
            .collect();
        disconnected.extend(cube(0.1, false));
        let disconnected = mesh(&disconnected);
        assert_eq!(disconnected.component_points.len(), 2);
        assert_eq!(
            contact(&outer, &disconnected, &crate::math::IDENTITY),
            Contact::Hit
        );
    }

    #[test]
    fn mesh_pair_leaves_open_containment_and_exhausted_work_uncertain() {
        let mut open = cube(2., false);
        open.pop();
        let open = mesh(&open);
        let inner = mesh(&cube(0.1, false));
        assert_eq!(
            contact(&open, &inner, &crate::math::IDENTITY),
            Contact::Uncertain
        );
        assert_eq!(
            contact(&inner, &open, &crate::math::IDENTITY),
            Contact::Uncertain
        );
        let closed = mesh(&cube(2., false));
        let idle = AtomicBool::new(false);
        for mut budget in [0, 1, 3] {
            assert_eq!(
                closed
                    .query_mesh(&inner, &crate::math::IDENTITY, &idle, &mut budget)
                    .unwrap(),
                Contact::Uncertain
            );
        }
        assert!(closed
            .query_mesh(
                &inner,
                &crate::math::IDENTITY,
                &AtomicBool::new(true),
                &mut 100
            )
            .is_err());
        let mut invalid = crate::math::IDENTITY;
        invalid[0] = 2.;
        assert!(closed
            .query_mesh(&inner, &invalid, &idle, &mut 100)
            .is_err());
    }

    #[test]
    fn imported_mesh_rejects_nonfinite_degenerate_incomplete_and_cancelled_input() {
        let idle = AtomicBool::new(false);
        for positions in [vec![], vec![0.; 8], vec![0.; 9], vec![f64::NAN; 9]] {
            assert!(TriangleMesh::from_positions(&positions, &idle).is_err());
        }
        assert!(TriangleMesh::from_positions(
            &[0., 0., 0., 1., 0., 0., 0., 1., 0.],
            &AtomicBool::new(true)
        )
        .is_err());
    }

    #[test]
    fn triangle_sat_tests_faces_edges_plane_and_rotation_without_accepting_degeneracy() {
        let triangle = Triangle::new([[-2., -2., 0.], [2., -2., 0.], [0., 2., 0.]]);
        assert!(triangle_intersects_box(
            &triangle,
            &query([0., 0., 0.5], [0.5; 3])
        ));
        assert!(!triangle_intersects_box(
            &triangle,
            &query([0., 0., 0.50001], [0.5; 3])
        ));
        assert!(!triangle_intersects_box(
            &triangle,
            &query([1.8, 1.8, 0.], [0.1; 3])
        ));
        let c = std::f64::consts::FRAC_1_SQRT_2;
        assert!(triangle_intersects_box(
            &triangle,
            &QueryBox {
                center: [0., 0., 0.1],
                half: [0.3; 3],
                axes: [[c, 0., c], [0., 1., 0.], [-c, 0., c]]
            }
        ));
        assert!(!triangle_intersects_box(
            &Triangle::new([[0.; 3], [1., 0., 0.], [2., 0., 0.]]),
            &query([0.; 3], [1.; 3])
        ));
    }

    #[test]
    fn closed_mesh_detects_surface_and_both_directions_of_full_containment() {
        let idle = AtomicBool::new(false);
        let mesh = TriangleMesh::from_stl(&stl(&cube(2., false)), &idle).unwrap();
        assert!(mesh.closed_oriented);
        assert_eq!(
            mesh.query(&query([0.; 3], [0.1; 3]), &idle).unwrap(),
            Contact::Hit
        );
        assert_eq!(
            mesh.query(&query([0.; 3], [5.; 3]), &idle).unwrap(),
            Contact::Hit
        );
        assert_eq!(
            mesh.query(&query([2.1, 0., 0.], [0.1; 3]), &idle).unwrap(),
            Contact::Hit
        );
        assert_eq!(
            mesh.query(&query([2.1, 2.1, 0.], [0.1; 3]), &idle).unwrap(),
            Contact::Hit,
            "edge contact"
        );
        assert_eq!(
            mesh.query(&query([2.1; 3], [0.1; 3]), &idle).unwrap(),
            Contact::Hit,
            "point contact"
        );
        assert_eq!(
            mesh.query(&query([2.10001, 0., 0.], [0.1; 3]), &idle)
                .unwrap(),
            Contact::Clear
        );
        let d = 1. / 3_f64.sqrt();
        assert_eq!(
            mesh.ray_crossings(&[0.; 3], &[d; 3], &idle).unwrap(),
            None,
            "vertex rays must retry, not count three adjacent faces"
        );
    }

    #[test]
    fn complete_mesh_parity_preserves_cavity_instead_of_unioning_components() {
        let idle = AtomicBool::new(false);
        let mut triangles = cube(2., false);
        triangles.extend(cube(1., true));
        let mesh = TriangleMesh::from_stl(&stl(&triangles), &idle).unwrap();
        assert!(mesh.closed_oriented);
        assert_eq!(
            mesh.query(&query([0.; 3], [0.1; 3]), &idle).unwrap(),
            Contact::Clear
        );
        assert_eq!(
            mesh.query(&query([1.5, 0., 0.], [0.1; 3]), &idle).unwrap(),
            Contact::Hit
        );
        assert_eq!(
            mesh.query(&query([1., 0., 0.], [0.1; 3]), &idle).unwrap(),
            Contact::Hit
        );
    }

    #[test]
    fn open_inconsistent_and_degenerate_meshes_leave_interior_uncertain() {
        let idle = AtomicBool::new(false);
        let mut open = cube(2., false);
        open.pop();
        let mut inconsistent = cube(2., false);
        inconsistent[0].swap(1, 2);
        let mut degenerate = cube(2., false);
        degenerate.push([[0.; 3]; 3]);
        for triangles in [open, inconsistent, degenerate] {
            let mesh = TriangleMesh::from_stl(&stl(&triangles), &idle).unwrap();
            assert!(!mesh.closed_oriented);
            assert_eq!(
                mesh.query(&query([0.; 3], [0.1; 3]), &idle).unwrap(),
                Contact::Uncertain
            );
            assert_eq!(
                mesh.query(&query([2., 0., 0.], [0.1; 3]), &idle).unwrap(),
                Contact::Hit
            );
            assert_eq!(
                mesh.query(&query([5.; 3], [0.1; 3]), &idle).unwrap(),
                Contact::Clear
            );
        }
    }

    #[test]
    fn actual_pinned_base_mesh_removes_old_obb_false_positive_without_losing_containment() {
        let idle = AtomicBool::new(false);
        for model_id in ["irb1100-4-0.475", "irb1100-4-0.58"] {
            let mesh = pinned_mesh(model_id, 0, &idle).unwrap();
            assert!(mesh.closed_oriented);
            assert_eq!(
                mesh.query(&query([75., 75., 80.], [2.; 3]), &idle).unwrap(),
                Contact::Clear
            );
            assert_eq!(
                mesh.query(&query([0., 70., 100.], [2.; 3]), &idle).unwrap(),
                Contact::Hit
            );
            assert_eq!(
                mesh.query(&query([0., 0., 50.], [1.; 3]), &idle).unwrap(),
                Contact::Hit
            );
        }
    }

    #[test]
    fn actual_pinned_wrist_cavity_remains_empty() {
        let idle = AtomicBool::new(false);
        for (model, center) in [
            ("irb1100-4-0.58", [351.75, -16.708984375, 592.6882934570312]),
            (
                "irb1100-4-0.475",
                [301.75, -16.708984375, 537.6882934570312],
            ),
        ] {
            let mesh = pinned_mesh(model, 5, &idle).unwrap();
            assert!(mesh.closed_oriented);
            assert_eq!(
                mesh.query(&query(center, [0.05; 3]), &idle).unwrap(),
                Contact::Clear
            );
        }
    }

    #[test]
    fn cancellation_and_invalid_source_never_produce_clear_or_poison_a_mesh_cache() {
        let cancelled = AtomicBool::new(true);
        let idle = AtomicBool::new(false);
        let bytes = stl(&cube(2., false));
        assert!(TriangleMesh::from_stl(&bytes, &cancelled).is_err());
        assert!(TriangleMesh::from_stl(&bytes[..bytes.len() - 1], &idle).is_err());
        let mut invalid = bytes;
        invalid[96..100].copy_from_slice(&f32::NAN.to_le_bytes());
        assert!(TriangleMesh::from_stl(&invalid, &idle).is_err());
        assert!(pinned_mesh("irb1100-4-0.58", 6, &cancelled).is_err());
        let mesh = pinned_mesh("irb1100-4-0.58", 6, &idle).unwrap();
        assert!(mesh
            .query(&query([360., 0., 617.], [1.; 3]), &cancelled)
            .is_err());
        assert!(mesh.closed_oriented);
    }
}
