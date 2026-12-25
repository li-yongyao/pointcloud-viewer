//! Multi-file scene: several point clouds, each with a visibility flag.
//! Checked files are drawn (several checked = overlapping display);
//! selection, picking and framing only consider visible clouds.
//! Pure logic, no GPU/UI, so it is unit-testable headlessly.

use crate::cloud::PointCloud;
use crate::selection::{pick_point_scored, select_in_box, Box3};
use glam::Mat4;

pub struct CloudEntry {
    /// Stable id, survives removal of other entries.
    pub id: u64,
    pub cloud: PointCloud,
    pub visible: bool,
    /// Cached centroid for the info panel (recomputed on add/crop so
    /// the UI does not rescan a large cloud every frame).
    pub centroid: [f64; 3],
}

/// Snapshot for undoing one crop: (entry id, cloud before the crop)
/// for every entry the crop changed.
pub type CropUndo = Vec<(u64, PointCloud)>;

#[derive(Default)]
pub struct CloudSet {
    pub entries: Vec<CloudEntry>,
    next_id: u64,
}

impl CloudSet {
    pub fn new() -> Self {
        Self::default()
    }

    /// Append a cloud (visible by default); returns its stable id.
    pub fn add(&mut self, cloud: PointCloud) -> u64 {
        let id = self.next_id;
        self.next_id += 1;
        let centroid = cloud.centroid();
        self.entries.push(CloudEntry {
            id,
            cloud,
            visible: true,
            centroid,
        });
        id
    }

    /// Crop every visible cloud against the 3D box: `keep_inside`
    /// keeps only box points, otherwise box points are deleted.
    /// Hidden files are untouched. Returns (undo snapshot, number of
    /// points removed). In-memory only; source files are not modified.
    pub fn crop_visible(&mut self, b: &Box3, keep_inside: bool) -> (CropUndo, usize) {
        let mut undo = Vec::new();
        let mut removed = 0usize;
        for e in self.entries.iter_mut().filter(|e| e.visible) {
            let before = e.cloud.len();
            let cropped = e
                .cloud
                .filtered(|_, p| b.contains(p) == keep_inside);
            if cropped.len() != before {
                removed += before - cropped.len();
                undo.push((e.id, std::mem::replace(&mut e.cloud, cropped)));
                e.centroid = e.cloud.centroid();
            }
        }
        (undo, removed)
    }

    /// Restore clouds saved by [`Self::crop_visible`]. Entries removed
    /// since the crop are skipped. Returns restored entry ids.
    pub fn undo_crop(&mut self, undo: CropUndo) -> Vec<u64> {
        let mut restored = Vec::new();
        for (id, cloud) in undo {
            if let Some(e) = self.entries.iter_mut().find(|e| e.id == id) {
                e.centroid = cloud.centroid();
                e.cloud = cloud;
                restored.push(id);
            }
        }
        restored
    }

    pub fn remove(&mut self, id: u64) -> bool {
        let before = self.entries.len();
        self.entries.retain(|e| e.id != id);
        self.entries.len() != before
    }

    pub fn clear(&mut self) {
        self.entries.clear();
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    pub fn get(&self, id: u64) -> Option<&CloudEntry> {
        self.entries.iter().find(|e| e.id == id)
    }

    pub fn visible_entries(&self) -> impl Iterator<Item = &CloudEntry> {
        self.entries.iter().filter(|e| e.visible)
    }

    pub fn visible_point_count(&self) -> usize {
        self.visible_entries().map(|e| e.cloud.len()).sum()
    }

    /// Combined bbox of visible clouds; None when nothing visible/nonempty.
    pub fn visible_bbox(&self) -> Option<([f32; 3], [f32; 3])> {
        let mut min = [f32::INFINITY; 3];
        let mut max = [f32::NEG_INFINITY; 3];
        let mut any = false;
        for e in self.visible_entries() {
            if e.cloud.is_empty() {
                continue;
            }
            let (emin, emax) = e.cloud.bbox();
            for i in 0..3 {
                min[i] = min[i].min(emin[i]);
                max[i] = max[i].max(emax[i]);
            }
            any = true;
        }
        any.then_some((min, max))
    }

    /// (center, radius) framing all visible clouds; falls back to a
    /// 10 m sphere at the origin for an empty scene.
    pub fn visible_frame(&self) -> ([f32; 3], f32) {
        match self.visible_bbox() {
            Some((min, max)) => {
                let center = [
                    (min[0] + max[0]) * 0.5,
                    (min[1] + max[1]) * 0.5,
                    (min[2] + max[2]) * 0.5,
                ];
                let d = [max[0] - min[0], max[1] - min[1], max[2] - min[2]];
                let radius =
                    ((d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt() * 0.5).max(0.01);
                (center, radius)
            }
            None => ([0.0; 3], 10.0),
        }
    }

    /// Points of all visible clouds inside the 3D box,
    /// as (entry id, point index) pairs.
    pub fn select_in_box(&self, b: &Box3) -> Vec<(u64, usize)> {
        let mut out = Vec::new();
        for e in self.visible_entries() {
            for idx in select_in_box(&e.cloud.positions, b) {
                out.push((e.id, idx));
            }
        }
        out
    }

    /// Pick the screen-closest point across all visible clouds.
    /// Returns (entry id, point index, world position).
    pub fn pick(
        &self,
        mvp: &Mat4,
        rect_min: (f32, f32),
        rect_size: (f32, f32),
        click: (f32, f32),
        radius_px: f32,
    ) -> Option<(u64, usize, [f32; 3])> {
        let mut best: Option<(f32, f32, u64, usize)> = None; // (d2, z, id, idx)
        for e in self.visible_entries() {
            if let Some((idx, d2, z)) = pick_point_scored(
                &e.cloud.positions,
                mvp,
                rect_min,
                rect_size,
                click,
                radius_px,
            ) {
                let better = match best {
                    None => true,
                    Some(b) => d2 < b.0 - 4.0 || ((d2 - b.0).abs() <= 4.0 && z < b.1),
                };
                if better {
                    best = Some((d2, z, e.id, idx));
                }
            }
        }
        best.map(|(_, _, id, idx)| (id, idx, self.get(id).unwrap().cloud.positions[idx]))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::OrbitCamera;

    fn cloud(name: &str, pts: Vec<[f32; 3]>) -> PointCloud {
        PointCloud {
            positions: pts,
            name: name.to_owned(),
            ..Default::default()
        }
    }

    #[test]
    fn add_remove_clear_and_ids_stable() {
        let mut s = CloudSet::new();
        let a = s.add(cloud("a", vec![[0.0, 0.0, 0.0]]));
        let b = s.add(cloud("b", vec![[1.0, 0.0, 0.0]]));
        assert_ne!(a, b);
        assert!(s.remove(a));
        assert!(!s.remove(a));
        assert_eq!(s.entries.len(), 1);
        assert_eq!(s.entries[0].id, b);
        s.clear();
        assert!(s.is_empty());
        // Ids keep increasing after clear (no reuse colliding with GPU state).
        let c = s.add(cloud("c", vec![]));
        assert!(c > b);
    }

    #[test]
    fn visible_bbox_and_frame_respect_visibility() {
        let mut s = CloudSet::new();
        s.add(cloud("near", vec![[0.0, 0.0, 0.0], [2.0, 2.0, 2.0]]));
        let far = s.add(cloud("far", vec![[100.0, 0.0, 0.0]]));
        let (min, max) = s.visible_bbox().unwrap();
        assert_eq!(min, [0.0, 0.0, 0.0]);
        assert_eq!(max, [100.0, 2.0, 2.0]);
        // Hide the far cloud: bbox shrinks to the near one.
        s.entries.iter_mut().find(|e| e.id == far).unwrap().visible = false;
        let (min, max) = s.visible_bbox().unwrap();
        assert_eq!((min, max), ([0.0, 0.0, 0.0], [2.0, 2.0, 2.0]));
        let (center, radius) = s.visible_frame();
        assert_eq!(center, [1.0, 1.0, 1.0]);
        assert!((radius - (12.0f32).sqrt() / 2.0).abs() < 1e-6);
        assert_eq!(s.visible_point_count(), 2);
        // Nothing visible -> fallback frame.
        for e in &mut s.entries {
            e.visible = false;
        }
        assert!(s.visible_bbox().is_none());
        assert_eq!(s.visible_frame(), ([0.0; 3], 10.0));
    }

    #[test]
    fn select_in_box_across_visible_files() {
        let mut s = CloudSet::new();
        let a = s.add(cloud("a", vec![[0.0, 0.0, 0.0], [5.0, 5.0, 5.0]]));
        let b = s.add(cloud("b", vec![[0.5, 0.5, 0.5], [9.0, 9.0, 9.0]]));
        let bx = Box3 {
            center: [0.0, 0.0, 0.0],
            size: [2.0, 2.0, 2.0],
        };
        let sel = s.select_in_box(&bx);
        assert_eq!(sel, vec![(a, 0), (b, 0)]);
        // Hidden file contributes nothing.
        s.entries.iter_mut().find(|e| e.id == b).unwrap().visible = false;
        assert_eq!(s.select_in_box(&bx), vec![(a, 0)]);
    }

    #[test]
    fn pick_across_visible_files() {
        let mut s = CloudSet::new();
        s.add(cloud("a", vec![[5.0, 0.0, 0.0]]));
        let b = s.add(cloud("b", vec![[0.0, 0.0, 0.0]]));
        let mut cam = OrbitCamera::default();
        cam.frame([0.0, 0.0, 0.0], 10.0);
        let mvp = cam.view_proj(800.0 / 600.0);
        // Click at viewport center: the origin point of file b wins.
        let hit = s.pick(&mvp, (0.0, 0.0), (800.0, 600.0), (400.0, 300.0), 12.0);
        assert_eq!(hit, Some((b, 0, [0.0, 0.0, 0.0])));
        // Hide b: nothing within radius of center.
        s.entries.iter_mut().find(|e| e.id == b).unwrap().visible = false;
        assert!(s
            .pick(&mvp, (0.0, 0.0), (800.0, 600.0), (400.0, 300.0), 12.0)
            .is_none());
    }

    #[test]
    fn crop_visible_and_undo() {
        let mut s = CloudSet::new();
        let mut a_cloud = cloud("a", vec![[0.0, 0.0, 0.0], [5.0, 5.0, 5.0], [6.0, 0.0, 0.0]]);
        a_cloud.intensity = Some(vec![1.0, 2.0, 3.0]);
        a_cloud.colors = Some(vec![[1, 0, 0], [0, 1, 0], [0, 0, 1]]);
        let a = s.add(a_cloud);
        let b = s.add(cloud("b", vec![[0.5, 0.5, 0.5], [9.0, 9.0, 9.0]]));
        let bx = Box3 {
            center: [0.0, 0.0, 0.0],
            size: [2.0, 2.0, 2.0],
        };
        // Delete box points: a loses 1, b loses 1.
        let (undo, removed) = s.crop_visible(&bx, false);
        assert_eq!(removed, 2);
        assert_eq!(s.get(a).unwrap().cloud.len(), 2);
        assert_eq!(s.get(b).unwrap().cloud.len(), 1);
        // Attributes stay in step with positions.
        assert_eq!(s.get(a).unwrap().cloud.intensity.as_ref().unwrap(), &vec![2.0, 3.0]);
        // Undo restores both.
        let restored = s.undo_crop(undo);
        assert_eq!(restored.len(), 2);
        assert_eq!(s.get(a).unwrap().cloud.len(), 3);
        assert_eq!(s.get(b).unwrap().cloud.len(), 2);
        // Keep only box points; hidden file untouched.
        s.entries.iter_mut().find(|e| e.id == b).unwrap().visible = false;
        let (_undo, removed) = s.crop_visible(&bx, true);
        assert_eq!(removed, 2);
        assert_eq!(s.get(a).unwrap().cloud.positions, vec![[0.0, 0.0, 0.0]]);
        assert_eq!(s.get(b).unwrap().cloud.len(), 2);
        // Centroid cache follows the crop.
        assert_eq!(s.get(a).unwrap().centroid, [0.0, 0.0, 0.0]);
    }
}
