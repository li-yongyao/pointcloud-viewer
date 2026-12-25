//! Box selection, click picking and distance measurement.
//! All operate in viewport pixel space via CPU projection; large clouds are
//! processed in parallel chunks with std threads (no extra dependencies).

use crate::camera::project_with_mvp;
use glam::Mat4;

/// Run `f` over slices of positions in parallel, collecting per-chunk
/// results in order. Falls back to a single chunk for small clouds.
fn parallel_map<T, F>(positions: &[[f32; 3]], f: F) -> Vec<T>
where
    T: Send,
    F: Fn(&[[f32; 3]], usize) -> T + Sync,
{
    let n = positions.len();
    let threads = std::thread::available_parallelism()
        .map(|v| v.get())
        .unwrap_or(1);
    if n < 200_000 || threads <= 1 {
        return vec![f(positions, 0)];
    }
    let chunk = n.div_ceil(threads);
    std::thread::scope(|scope| {
        let mut handles = Vec::new();
        for (i, part) in positions.chunks(chunk).enumerate() {
            let f = &f;
            handles.push(scope.spawn(move || f(part, i * chunk)));
        }
        handles
            .into_iter()
            .map(|h| h.join().expect("selection worker panicked"))
            .collect()
    })
}

/// Indices of points whose screen projection falls inside the rectangle
/// (pixel coordinates, any corner order). Points behind the camera or
/// outside the depth range are excluded.
pub fn box_select(
    positions: &[[f32; 3]],
    mvp: &Mat4,
    rect_min: (f32, f32),
    rect_size: (f32, f32),
    sel_a: (f32, f32),
    sel_b: (f32, f32),
) -> Vec<usize> {
    let (x0, x1) = (sel_a.0.min(sel_b.0), sel_a.0.max(sel_b.0));
    let (y0, y1) = (sel_a.1.min(sel_b.1), sel_a.1.max(sel_b.1));
    let parts = parallel_map(positions, |part, base| {
        let mut hits = Vec::new();
        for (i, p) in part.iter().enumerate() {
            if let Some((x, y, z)) = project_with_mvp(mvp, *p, rect_min, rect_size) {
                if (0.0..=1.0).contains(&z) && x >= x0 && x <= x1 && y >= y0 && y <= y1 {
                    hits.push(base + i);
                }
            }
        }
        hits
    });
    parts.into_iter().flatten().collect()
}

/// Axis-aligned 3D selection box (center + full size, meters).
/// Kept axis-aligned for now; an oriented (OBB) variant can reuse the
/// same interface by transforming points into box-local space in
/// [`Box3::contains`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Box3 {
    pub center: [f32; 3],
    pub size: [f32; 3],
}

impl Box3 {
    pub fn min(&self) -> [f32; 3] {
        [
            self.center[0] - self.size[0] * 0.5,
            self.center[1] - self.size[1] * 0.5,
            self.center[2] - self.size[2] * 0.5,
        ]
    }

    pub fn max(&self) -> [f32; 3] {
        [
            self.center[0] + self.size[0] * 0.5,
            self.center[1] + self.size[1] * 0.5,
            self.center[2] + self.size[2] * 0.5,
        ]
    }

    pub fn contains(&self, p: [f32; 3]) -> bool {
        let (min, max) = (self.min(), self.max());
        (0..3).all(|i| p[i] >= min[i] && p[i] <= max[i])
    }

    /// 8 corners; index bits are x=bit0, y=bit1, z=bit2 (0 = min side).
    pub fn corners(&self) -> [[f32; 3]; 8] {
        let (min, max) = (self.min(), self.max());
        let mut out = [[0.0; 3]; 8];
        for (i, c) in out.iter_mut().enumerate() {
            for axis in 0..3 {
                c[axis] = if i & (1 << axis) != 0 {
                    max[axis]
                } else {
                    min[axis]
                };
            }
        }
        out
    }

    /// The 12 box edges as endpoint pairs.
    pub fn edges(&self) -> [([f32; 3], [f32; 3]); 12] {
        let c = self.corners();
        let idx = [
            (0, 1), (2, 3), (4, 5), (6, 7), // x-parallel
            (0, 2), (1, 3), (4, 6), (5, 7), // y-parallel
            (0, 4), (1, 5), (2, 6), (3, 7), // z-parallel
        ];
        idx.map(|(a, b)| (c[a], c[b]))
    }

    /// Default box for a scene bbox: centered, 1/3 of the bbox size
    /// per axis (with a small floor so flat clouds still get a box).
    pub fn default_for_bbox(min: [f32; 3], max: [f32; 3]) -> Self {
        let mut center = [0.0; 3];
        let mut size = [0.0; 3];
        for i in 0..3 {
            center[i] = (min[i] + max[i]) * 0.5;
            size[i] = ((max[i] - min[i]) / 3.0).max(0.01);
        }
        Self { center, size }
    }

    /// Box exactly fitting a bbox (used for "fit box to selected points").
    pub fn from_bbox(min: [f32; 3], max: [f32; 3]) -> Self {
        let mut center = [0.0; 3];
        let mut size = [0.0; 3];
        for i in 0..3 {
            center[i] = (min[i] + max[i]) * 0.5;
            size[i] = (max[i] - min[i]).max(0.001);
        }
        Self { center, size }
    }

    /// Center of one face: `axis` 0/1/2 = X/Y/Z, `sign` +1 = max face,
    /// -1 = min face.
    pub fn face_center(&self, axis: usize, sign: f32) -> [f32; 3] {
        let mut c = self.center;
        c[axis] += sign * self.size[axis] * 0.5;
        c
    }

    /// Drag one face along its outward normal by `delta_outward` meters
    /// (positive = grow, negative = shrink). Only that face moves; the
    /// opposite face stays fixed, so the center shifts by half the
    /// applied delta. Shrinking is clamped so the face never crosses
    /// the opposite face (minimum size 1 mm).
    pub fn drag_face(&mut self, axis: usize, sign: f32, delta_outward: f32) {
        const MIN_SIZE: f32 = 0.001;
        let applied = delta_outward.max(-(self.size[axis] - MIN_SIZE));
        self.size[axis] = (self.size[axis] + applied).max(MIN_SIZE);
        self.center[axis] += sign * applied * 0.5;
    }

    /// Scale all sizes by `factor` around the center (Ctrl+wheel).
    pub fn scale(&mut self, factor: f32) {
        for s in &mut self.size {
            *s = (*s * factor).max(0.001);
        }
    }
}

/// Box scale factor for one frame of Ctrl+wheel input.
///
/// egui converts Ctrl/Cmd+wheel into `zoom_delta` (a multiplicative
/// factor, 1.0 = no zoom) and zeroes `smooth_scroll_delta`, so reading
/// only the scroll delta sees nothing — that was the v2 bug where
/// Ctrl+wheel did nothing. Prefer `zoom_delta` when present; fall back
/// to a raw Ctrl+scroll delta (positive = wheel up = grow) for
/// platforms/paths that still report it as scroll.
pub fn wheel_box_factor(zoom_delta: f32, ctrl_scroll_y: f32) -> f32 {
    if zoom_delta > 0.0 && (zoom_delta - 1.0).abs() > 1e-6 {
        zoom_delta.clamp(0.5, 2.0)
    } else if ctrl_scroll_y != 0.0 {
        (ctrl_scroll_y * 0.0015).exp().clamp(0.5, 2.0)
    } else {
        1.0
    }
}

/// Convert a mouse drag (pixels) into a world-space delta along a box
/// face's outward normal.
///
/// `axis_px_per_unit` is the screen-space vector (pixels) that one
/// world unit along the outward normal projects to; the mouse delta is
/// projected onto it (least squares), so dragging along the on-screen
/// direction of the handle moves the face by the matching world amount
/// even under perspective foreshortening. When the axis points almost
/// straight at the camera its projection collapses and the conversion
/// would explode, so deltas below 5% of the face-on scale
/// (`1 / world_per_px` px per unit) return 0.
pub fn screen_drag_axis_delta(
    mouse_delta_px: (f32, f32),
    axis_px_per_unit: (f32, f32),
    world_per_px: f32,
) -> f32 {
    if world_per_px <= 0.0 {
        return 0.0;
    }
    let len2 = axis_px_per_unit.0.powi(2) + axis_px_per_unit.1.powi(2);
    let min_len = 0.05 / world_per_px;
    if len2 < min_len * min_len {
        return 0.0;
    }
    (mouse_delta_px.0 * axis_px_per_unit.0 + mouse_delta_px.1 * axis_px_per_unit.1) / len2
}

/// Index of the handle ball closest to `pointer` (pixels) within
/// `radius_px`, or None. Non-finite positions (behind camera) are
/// ignored.
pub fn pick_handle(
    handle_screen: &[(f32, f32)],
    pointer: (f32, f32),
    radius_px: f32,
) -> Option<usize> {
    handle_screen
        .iter()
        .enumerate()
        .filter(|(_, p)| p.0.is_finite() && p.1.is_finite())
        .map(|(i, p)| (i, (p.0 - pointer.0).powi(2) + (p.1 - pointer.1).powi(2)))
        .filter(|(_, d2)| *d2 <= radius_px * radius_px)
        .min_by(|a, b| a.1.partial_cmp(&b.1).unwrap())
        .map(|(i, _)| i)
}

/// Indices of points inside the 3D box.
pub fn select_in_box(positions: &[[f32; 3]], b: &Box3) -> Vec<usize> {
    let parts = parallel_map(positions, |part, base| {
        part.iter()
            .enumerate()
            .filter(|(_, p)| b.contains(**p))
            .map(|(i, _)| base + i)
            .collect::<Vec<_>>()
    });
    parts.into_iter().flatten().collect()
}

/// Pick the point closest on screen to `click` (pixels), within
/// `radius_px`. Ties within 2 px are broken toward the nearer point.
pub fn pick_point(
    positions: &[[f32; 3]],
    mvp: &Mat4,
    rect_min: (f32, f32),
    rect_size: (f32, f32),
    click: (f32, f32),
    radius_px: f32,
) -> Option<usize> {
    pick_point_scored(positions, mvp, rect_min, rect_size, click, radius_px)
        .map(|(idx, _, _)| idx)
}

/// Like [`pick_point`] but also returns (screen_dist_sq, ndc_z) so callers
/// can compare candidates across multiple clouds.
pub fn pick_point_scored(
    positions: &[[f32; 3]],
    mvp: &Mat4,
    rect_min: (f32, f32),
    rect_size: (f32, f32),
    click: (f32, f32),
    radius_px: f32,
) -> Option<(usize, f32, f32)> {
    // Per chunk: best (screen_dist_sq, ndc_z, index).
    let parts = parallel_map(positions, |part, base| {
        let mut best: Option<(f32, f32, usize)> = None;
        for (i, p) in part.iter().enumerate() {
            if let Some((x, y, z)) = project_with_mvp(mvp, *p, rect_min, rect_size) {
                if !(0.0..=1.0).contains(&z) {
                    continue;
                }
                let d2 = (x - click.0).powi(2) + (y - click.1).powi(2);
                if d2 > radius_px * radius_px {
                    continue;
                }
                let cand = (d2, z, base + i);
                let better = match best {
                    None => true,
                    Some(b) => {
                        cand.0 < b.0 - 4.0 || ((cand.0 - b.0).abs() <= 4.0 && cand.1 < b.1)
                    }
                };
                if better {
                    best = Some(cand);
                }
            }
        }
        best
    });
    parts
        .into_iter()
        .flatten()
        .min_by(|a, b| {
            if (a.0 - b.0).abs() <= 4.0 {
                a.1.partial_cmp(&b.1).unwrap()
            } else {
                a.0.partial_cmp(&b.0).unwrap()
            }
        })
        .map(|b| (b.2, b.0, b.1))
}

/// Segment lengths and total length of a measurement polyline.
pub fn polyline_lengths(points: &[[f32; 3]]) -> (Vec<f32>, f32) {
    let mut segs = Vec::new();
    let mut total = 0.0f32;
    for w in points.windows(2) {
        let d = dist(w[0], w[1]);
        segs.push(d);
        total += d;
    }
    (segs, total)
}

pub fn dist(a: [f32; 3], b: [f32; 3]) -> f32 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

/// Bounding box of a subset of points; None when the subset is empty.
pub fn subset_bbox(
    positions: &[[f32; 3]],
    indices: &[usize],
) -> Option<([f32; 3], [f32; 3])> {
    let mut min = [f32::INFINITY; 3];
    let mut max = [f32::NEG_INFINITY; 3];
    for &i in indices {
        let p = positions[i];
        for k in 0..3 {
            min[k] = min[k].min(p[k]);
            max[k] = max[k].max(p[k]);
        }
    }
    if indices.is_empty() {
        None
    } else {
        Some((min, max))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::OrbitCamera;

    fn setup() -> (OrbitCamera, (f32, f32), (f32, f32)) {
        let mut cam = OrbitCamera::default();
        cam.frame([0.0, 0.0, 0.0], 10.0);
        (cam, (0.0, 0.0), (800.0, 600.0))
    }

    #[test]
    fn box_select_center_rect() {
        let (cam, min, size) = setup();
        let mvp = cam.view_proj(size.0 / size.1);
        let pts = vec![[0.0, 0.0, 0.0], [100.0, 100.0, 0.0], [0.5, 0.5, 0.0]];
        // Small rect around the viewport center (400, 300).
        let hits = box_select(&pts, &mvp, min, size, (380.0, 280.0), (420.0, 320.0));
        assert!(hits.contains(&0), "hits={hits:?}");
        assert!(!hits.contains(&1), "hits={hits:?}");
        // Reversed corners give the same result.
        let hits2 = box_select(&pts, &mvp, min, size, (420.0, 320.0), (380.0, 280.0));
        assert_eq!(hits, hits2);
    }

    #[test]
    fn pick_nearest_within_radius() {
        let (cam, min, size) = setup();
        let mvp = cam.view_proj(size.0 / size.1);
        let pts = vec![[0.0, 0.0, 0.0], [5.0, 0.0, 0.0]];
        let (cx, cy, _) = cam.project(pts[1], min, size).unwrap();
        assert_eq!(pick_point(&pts, &mvp, min, size, (cx, cy), 10.0), Some(1));
        // Click far away from everything: no pick.
        assert_eq!(pick_point(&pts, &mvp, min, size, (10.0, 10.0), 5.0), None);
    }

    #[test]
    fn measure_polyline() {
        let pts = [[0.0, 0.0, 0.0], [3.0, 4.0, 0.0], [3.0, 4.0, 12.0]];
        let (segs, total) = polyline_lengths(&pts);
        assert_eq!(segs, vec![5.0, 12.0]);
        assert_eq!(total, 17.0);
        assert_eq!(dist(pts[0], pts[2]), 13.0);
    }

    #[test]
    fn box3_contains_and_select() {
        let b = Box3 {
            center: [1.0, 2.0, 3.0],
            size: [2.0, 2.0, 2.0],
        };
        assert_eq!(b.min(), [0.0, 1.0, 2.0]);
        assert_eq!(b.max(), [2.0, 3.0, 4.0]);
        assert!(b.contains([1.0, 2.0, 3.0]));
        assert!(b.contains([2.0, 3.0, 4.0])); // on the face counts
        assert!(!b.contains([2.1, 2.0, 3.0]));
        assert!(!b.contains([1.0, 2.0, 1.9]));
        let pts = vec![[1.0, 2.0, 3.0], [10.0, 0.0, 0.0], [0.0, 1.0, 2.0]];
        assert_eq!(select_in_box(&pts, &b), vec![0, 2]);
    }

    #[test]
    fn box3_corners_edges_and_defaults() {
        let b = Box3::default_for_bbox([0.0, 0.0, 0.0], [30.0, 60.0, 9.0]);
        assert_eq!(b.center, [15.0, 30.0, 4.5]);
        assert_eq!(b.size, [10.0, 20.0, 3.0]);
        let c = b.corners();
        assert_eq!(c[0], b.min());
        assert_eq!(c[7], b.max());
        // Every edge connects corners differing in exactly one axis.
        for (a, e) in b.edges() {
            let diff = (0..3).filter(|&i| a[i] != e[i]).count();
            assert_eq!(diff, 1);
        }
        let fit = Box3::from_bbox([1.0, 2.0, 3.0], [4.0, 6.0, 3.0]);
        assert_eq!(fit.center, [2.5, 4.0, 3.0]);
        assert!(fit.size[2] > 0.0); // flat axis gets a floor
    }

    #[test]
    fn wheel_box_factor_zoom_and_scroll() {
        // egui Ctrl+wheel arrives as zoom_delta: >1 grow, <1 shrink.
        assert!(wheel_box_factor(1.1, 0.0) > 1.0);
        assert!(wheel_box_factor(0.9, 0.0) < 1.0);
        // Raw Ctrl+scroll fallback: wheel up (positive) grows.
        assert!(wheel_box_factor(1.0, 120.0) > 1.0);
        assert!(wheel_box_factor(1.0, -120.0) < 1.0);
        // No input: no scaling.
        assert_eq!(wheel_box_factor(1.0, 0.0), 1.0);
        // zoom_delta wins over scroll when both are present.
        assert_eq!(wheel_box_factor(1.2, -500.0), 1.2);
        // Wild values are clamped per frame.
        assert_eq!(wheel_box_factor(10.0, 0.0), 2.0);
        assert_eq!(wheel_box_factor(0.01, 0.0), 0.5);
    }

    #[test]
    fn drag_face_moves_only_that_face() {
        // +X face outward by 1: size grows, min face fixed.
        let mut b = Box3 {
            center: [0.0, 0.0, 0.0],
            size: [2.0, 4.0, 6.0],
        };
        b.drag_face(0, 1.0, 1.0);
        assert_eq!(b.size, [3.0, 4.0, 6.0]);
        assert_eq!(b.center, [0.5, 0.0, 0.0]);
        assert_eq!(b.min()[0], -1.0);
        assert_eq!(b.max()[0], 2.0);
        assert_eq!(b.face_center(0, 1.0), [2.0, 0.0, 0.0]);

        // -X face outward by 1: max face fixed.
        let mut b = Box3 {
            center: [0.0, 0.0, 0.0],
            size: [2.0, 4.0, 6.0],
        };
        b.drag_face(0, -1.0, 1.0);
        assert_eq!(b.size[0], 3.0);
        assert_eq!(b.center[0], -0.5);
        assert_eq!(b.max()[0], 1.0);
        assert_eq!(b.min()[0], -2.0);

        // +Z face inward: shrinks, min face fixed.
        let mut b = Box3 {
            center: [0.0, 0.0, 0.0],
            size: [2.0, 4.0, 6.0],
        };
        b.drag_face(2, 1.0, -2.0);
        assert_eq!(b.size[2], 4.0);
        assert_eq!(b.min()[2], -3.0);
        assert_eq!(b.max()[2], 1.0);

        // Shrinking past the opposite face clamps at minimum size and
        // still keeps the opposite face fixed.
        let mut b = Box3 {
            center: [0.0, 0.0, 0.0],
            size: [2.0, 4.0, 6.0],
        };
        b.drag_face(1, 1.0, -100.0);
        assert!(b.size[1] >= 0.001 && b.size[1] < 0.01);
        assert_eq!(b.min()[1], -2.0);
    }

    #[test]
    fn screen_drag_axis_delta_recovers_world_delta() {
        let (cam, min, size) = setup();
        let b = Box3 {
            center: [0.0, 0.0, 0.0],
            size: [4.0, 4.0, 4.0],
        };
        // +X face: project face center and one unit further out.
        let fc = b.face_center(0, 1.0);
        let p0 = cam.project(fc, min, size).unwrap();
        let p1 = cam.project([fc[0] + 1.0, fc[1], fc[2]], min, size).unwrap();
        let axis_px = (p1.0 - p0.0, p1.1 - p0.1);
        let wpp = cam.world_per_px(size.1);
        // Mouse drag equal to 2 world units along the axis -> delta 2.
        let mouse = (axis_px.0 * 2.0, axis_px.1 * 2.0);
        let delta = screen_drag_axis_delta(mouse, axis_px, wpp);
        assert!((delta - 2.0).abs() < 1e-4, "delta={delta}");
        // Dragging the opposite way shrinks.
        let delta = screen_drag_axis_delta((-axis_px.0, -axis_px.1), axis_px, wpp);
        assert!((delta + 1.0).abs() < 1e-4, "delta={delta}");
        // Perpendicular mouse motion does not move the face.
        let perp = (-axis_px.1, axis_px.0);
        let delta = screen_drag_axis_delta(perp, axis_px, wpp);
        assert!(delta.abs() < 1e-4, "delta={delta}");
        // Axis pointing at the camera (collapsed projection): no move.
        assert_eq!(screen_drag_axis_delta((50.0, 50.0), (0.01, 0.0), wpp), 0.0);
    }

    #[test]
    fn pick_handle_nearest_within_radius() {
        let pts = [(100.0, 100.0), (130.0, 100.0), (f32::NAN, f32::NAN)];
        assert_eq!(pick_handle(&pts, (128.0, 102.0), 16.0), Some(1));
        assert_eq!(pick_handle(&pts, (100.0, 100.0), 16.0), Some(0));
        assert_eq!(pick_handle(&pts, (300.0, 300.0), 16.0), None);
        assert_eq!(pick_handle(&[], (0.0, 0.0), 16.0), None);
    }

    #[test]
    fn subset_bbox_works() {
        let pts = vec![[0.0, 0.0, 0.0], [2.0, 3.0, 4.0], [9.0, 9.0, 9.0]];
        assert_eq!(
            subset_bbox(&pts, &[0, 1]),
            Some(([0.0, 0.0, 0.0], [2.0, 3.0, 4.0]))
        );
        assert_eq!(subset_bbox(&pts, &[]), None);
    }
}
