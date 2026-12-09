//! Imported obstacle triangles against the planner's conservative robot/tool boxes.
//! Expanded boxes certify swept separation; unknown interiors are never treated as clear.
use crate::collision::{mesh::{Contact, QueryBox, TriangleMesh}, OrientedBox};
use serde::{Deserialize, Serialize};
use std::collections::HashSet;

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "camelCase")]
pub struct GrindingCollisionMesh {
    pub id: String,
    /// Nonindexed world-space XYZ triangles, in mm. No triangle-count cap.
    pub positions: Vec<f64>,
}

pub struct PreparedGrindingCollision {
    meshes: Vec<(String, TriangleMesh)>,
}

/// Evidence for the first blocking pair. The body index is relative to the
/// supplied boxes; callers applying a selection slice restore its offset.
#[derive(Clone, Debug, PartialEq)]
pub struct GrindingMeshCollision {
    pub object_id: String,
    pub body_index: usize,
    pub reason: String,
}
impl PreparedGrindingCollision {
    pub fn new<F: FnMut() -> bool>(meshes: &[GrindingCollisionMesh], cancel: &mut F) -> Result<Self, String> {
        let mut ids = HashSet::new();
        let mut prepared = Vec::with_capacity(meshes.len());
        for mesh in meshes {
            if cancel() { return Err("干涉检查已取消。".into()); }
            if mesh.id.trim().is_empty() || mesh.id.len() > 128 || !ids.insert(&mesh.id) {
                return Err("碰撞模型标识无效或重复。".into());
            }
            prepared.push((mesh.id.clone(), TriangleMesh::from_positions_cancellable(&mesh.positions, cancel)?));
        }
        Ok(Self { meshes: prepared })
    }

    /// The caller chooses which boxes participate (robot and/or tool). Both a
    /// confirmed intersection and an uncertain solid interior block acceptance.
    pub fn clear<F: FnMut() -> bool>(&self, boxes: &[OrientedBox], padding: f64, cancel: &mut F) -> Result<bool, String> {
        Ok(self.inspect(boxes, padding, cancel)?.is_none())
    }

    pub fn inspect<F: FnMut() -> bool>(&self, boxes: &[OrientedBox], padding: f64, cancel: &mut F) -> Result<Option<GrindingMeshCollision>, String> {
        if !padding.is_finite() || padding < 0. { return Err("碰撞检查间距无效。".into()); }
        for (body_index, body) in boxes.iter().enumerate() {
            let query = QueryBox { center: body.center_mm(), axes: body.axes(), half: body.half_size_mm().map(|v| v + padding) };
            for (object_id, mesh) in &self.meshes {
                let reason = match mesh.query_cancellable(&query, cancel)? {
                    Contact::Clear => continue,
                    Contact::Hit => "hit",
                    Contact::Uncertain => "uncertain",
                };
                return Ok(Some(GrindingMeshCollision {
                    object_id: object_id.clone(), body_index, reason: reason.into(),
                }));
            }
        }
        if cancel() { return Err("干涉检查已取消。".into()); }
        Ok(None)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn cube() -> GrindingCollisionMesh {
        let p = [[-1.,-1.,-1.],[1.,-1.,-1.],[1.,1.,-1.],[-1.,1.,-1.],[-1.,-1.,1.],[1.,-1.,1.],[1.,1.,1.],[-1.,1.,1.]];
        let faces = [[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]];
        GrindingCollisionMesh { id: "cube".into(), positions: faces.iter().flat_map(|f| f.iter().flat_map(|&i| p[i])).collect() }
    }
    fn body(x: f64, half: f64) -> OrientedBox { OrientedBox::new([x,0.,0.], [[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]], [half;3]).unwrap() }
    #[test]
    fn imported_mesh_contact_containment_and_sweep_padding() {
        let c = PreparedGrindingCollision::new(&[cube()], &mut || false).unwrap();
        assert!(!c.clear(&[body(0.,0.1)],0.,&mut || false).unwrap());
        assert!(!c.clear(&[body(0.,2.)],0.,&mut || false).unwrap());
        assert!(!c.clear(&[body(1.1,0.2)],0.,&mut || false).unwrap());
        assert!(c.clear(&[body(2.,0.1)],0.,&mut || false).unwrap());
        assert!(!c.clear(&[body(2.,0.1)],1.,&mut || false).unwrap());
        let r = std::f64::consts::FRAC_1_SQRT_2;
        let outside = OrientedBox::new([1.2,1.2,0.], [[r,r,0.],[-r,r,0.],[0.,0.,1.]], [0.05,0.3,0.1]).unwrap();
        assert!(c.clear(&[outside],0.,&mut || false).unwrap());
    }
    #[test]
    fn open_interior_is_blocked_and_validation_is_cancellable() {
        let mut mesh = cube(); mesh.positions.truncate(9 * 10);
        let c = PreparedGrindingCollision::new(&[mesh.clone()], &mut || false).unwrap();
        assert!(!c.clear(&[body(0.,0.1)],0.,&mut || false).unwrap());
        assert!(c.clear(&[body(3.,0.1)],0.,&mut || false).unwrap());
        assert!(PreparedGrindingCollision::new(&[mesh.clone()], &mut || true).is_err());
        assert!(c.clear(&[body(0.,0.1)],0.,&mut || true).is_err());
        mesh.positions[0] = f64::NAN;
        assert!(PreparedGrindingCollision::new(&[mesh], &mut || false).is_err());
        assert!(PreparedGrindingCollision::new(&[cube(),cube()], &mut || false).is_err());
    }
    #[test]
    fn evidence_identifies_the_blocking_mesh_and_selected_body() {
        let mut distant = cube();
        distant.id = "distant".into();
        for x in distant.positions.iter_mut().step_by(3) { *x += 100.; }
        let selected = PreparedGrindingCollision::new(&[distant, cube()], &mut || false).unwrap();
        let evidence = selected.inspect(&[body(10.,0.1),body(1.1,0.2)],0.,&mut || false).unwrap().unwrap();
        assert_eq!(evidence, GrindingMeshCollision { object_id:"cube".into(),body_index:1,reason:"hit".into() });
        assert!(selected.inspect(&[body(10.,0.1)],0.,&mut || false).unwrap().is_none());
        // Padding is part of the queried envelope and can change a clear pair
        // into a hit without changing which object or body the evidence names.
        assert_eq!(selected.inspect(&[body(2.,0.1)],1.,&mut || false).unwrap().unwrap().reason,"hit");
    }
    #[test]
    fn evidence_distinguishes_uncertain_interiors_from_contact() {
        let mut open = cube(); open.positions.truncate(9 * 10);
        open.id = "open".into();
        let selected = PreparedGrindingCollision::new(&[open], &mut || false).unwrap();
        assert_eq!(selected.inspect(&[body(0.,0.1)],0.,&mut || false).unwrap().unwrap(),
            GrindingMeshCollision { object_id:"open".into(),body_index:0,reason:"uncertain".into() });
        assert_eq!(selected.inspect(&[body(1.1,0.2)],0.,&mut || false).unwrap().unwrap().reason,"hit");
        assert!(selected.inspect(&[body(0.,0.1)],0.,&mut || true).is_err());
        assert!(selected.inspect(&[],f64::NAN,&mut || false).is_err());
    }
}
