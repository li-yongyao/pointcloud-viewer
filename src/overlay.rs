//! Overlay geometry: XYZ axes (positive solid + arrow + label anchor,
//! negative dashed) and the 3D selection box wireframe / translucent faces.
//! Pure geometry builders so they can be unit-tested and reused by the
//! headless offscreen renderer.

use crate::selection::Box3;

/// One vertex for the line/triangle overlay pipeline.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct LineVertex {
    pub pos: [f32; 3],
    pub color: [f32; 4],
}

fn v(pos: [f32; 3], color: [f32; 4]) -> LineVertex {
    LineVertex { pos, color }
}

/// Axis colors, CloudCompare convention: X red, Y green, Z blue.
pub const AXIS_COLORS: [[f32; 3]; 3] = [
    [0.92, 0.22, 0.20],
    [0.25, 0.85, 0.30],
    [0.30, 0.50, 1.00],
];
pub const AXIS_NAMES: [&str; 3] = ["X", "Y", "Z"];
/// Selection box wireframe color (orange).
pub const BOX_COLOR: [f32; 4] = [1.0, 0.55, 0.10, 1.0];
/// Selection box face color (translucent orange).
pub const BOX_FACE_COLOR: [f32; 4] = [1.0, 0.55, 0.10, 0.10];

fn axis_dir(axis: usize, sign: f32) -> [f32; 3] {
    let mut d = [0.0; 3];
    d[axis] = sign;
    d
}

fn add_scaled(origin: [f32; 3], dir: [f32; 3], s: f32) -> [f32; 3] {
    [
        origin[0] + dir[0] * s,
        origin[1] + dir[1] * s,
        origin[2] + dir[2] * s,
    ]
}

/// Line segments for the three axes through `origin`.
///
/// Positive directions: solid line of length `len` with a small arrowhead
/// (two short segments angled back from the tip, in the two planes that
/// contain the axis). Negative directions: dashed line of length
/// `len * 0.4` at reduced alpha, so +/- is unambiguous at a glance.
pub fn axes_lines(origin: [f32; 3], len: f32) -> Vec<LineVertex> {
    let len = len.max(1e-6);
    let mut out = Vec::new();
    for axis in 0..3 {
        let c = AXIS_COLORS[axis];
        let solid = [c[0], c[1], c[2], 1.0];
        let faded = [c[0], c[1], c[2], 0.45];
        let dir = axis_dir(axis, 1.0);
        let tip = add_scaled(origin, dir, len);
        // Positive solid shaft.
        out.push(v(origin, solid));
        out.push(v(tip, solid));
        // Arrowhead: back along the axis, out along each other axis.
        let head = len * 0.08;
        for other in 0..3 {
            if other == axis {
                continue;
            }
            for sign in [1.0f32, -1.0] {
                let base = add_scaled(
                    add_scaled(tip, dir, -head),
                    axis_dir(other, sign),
                    head * 0.45,
                );
                out.push(v(tip, solid));
                out.push(v(base, solid));
            }
        }
        // Negative dashed shaft.
        let neg_len = len * 0.4;
        let dashes = 6;
        let step = neg_len / dashes as f32;
        for i in 0..dashes {
            let a = add_scaled(origin, dir, -(i as f32) * step);
            let b = add_scaled(origin, dir, -((i as f32) + 0.55) * step);
            out.push(v(a, faded));
            out.push(v(b, faded));
        }
    }
    out
}

/// Label anchors at the positive tips: (world position, "X"/"Y"/"Z", color).
/// The UI projects these to screen space and draws the letters.
pub fn axes_labels(origin: [f32; 3], len: f32) -> [([f32; 3], &'static str, [f32; 3]); 3] {
    let len = len.max(1e-6);
    let mut out = [([0.0; 3], "", [0.0; 3]); 3];
    for axis in 0..3 {
        out[axis] = (
            add_scaled(origin, axis_dir(axis, 1.0), len * 1.06),
            AXIS_NAMES[axis],
            AXIS_COLORS[axis],
        );
    }
    out
}

/// The 12 edges of the selection box as line segments.
pub fn box_lines(b: &Box3) -> Vec<LineVertex> {
    let mut out = Vec::with_capacity(24);
    for (a, c) in b.edges() {
        out.push(v(a, BOX_COLOR));
        out.push(v(c, BOX_COLOR));
    }
    out
}

/// The 6 faces of the selection box as translucent triangles (36 vertices).
pub fn box_faces(b: &Box3) -> Vec<LineVertex> {
    let c = b.corners();
    // Corner index bits: x = bit0, y = bit1, z = bit2 (see Box3::corners).
    let quads: [[usize; 4]; 6] = [
        [0, 1, 3, 2], // z min
        [4, 6, 7, 5], // z max
        [0, 4, 5, 1], // y min
        [2, 3, 7, 6], // y max
        [0, 2, 6, 4], // x min
        [1, 5, 7, 3], // x max
    ];
    let mut out = Vec::with_capacity(36);
    for q in quads {
        for i in [0, 1, 2, 0, 2, 3] {
            out.push(v(c[q[i]], BOX_FACE_COLOR));
        }
    }
    out
}

/// One draggable handle on a box face: a short stick along the outward
/// normal with a ball at its tip.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceHandle {
    pub axis: usize,
    pub sign: f32,
    pub face_center: [f32; 3],
    /// Ball center: face center pushed out along the normal.
    pub tip: [f32; 3],
    pub stick_len: f32,
    pub ball_radius: f32,
}

/// The 6 face handles of the selection box, in order
/// [+X, -X, +Y, -Y, +Z, -Z] (index = axis * 2 + (sign < 0)).
/// Stick length is ~20% of the box size along that axis, clamped to
/// [3%, 22%] of the box diagonal so flat/thin boxes still get a visible
/// but not over-long stick.
pub fn box_handles(b: &Box3) -> [FaceHandle; 6] {
    let diag = (b.size[0].powi(2) + b.size[1].powi(2) + b.size[2].powi(2))
        .sqrt()
        .max(1e-6);
    let mut out = [FaceHandle {
        axis: 0,
        sign: 1.0,
        face_center: [0.0; 3],
        tip: [0.0; 3],
        stick_len: 0.0,
        ball_radius: 0.0,
    }; 6];
    for axis in 0..3 {
        for (i, sign) in [1.0f32, -1.0].into_iter().enumerate() {
            let stick_len = (0.2 * b.size[axis]).clamp(0.03 * diag, 0.22 * diag);
            // Ball radius ~2/3 of the v3 size (user feedback: smaller balls);
            // the mouse pick tolerance stays 16 px in the UI, so the
            // smaller ball is still easy to grab.
            let ball_radius = (0.25 * stick_len).clamp(0.012 * diag, 0.04 * diag);
            let face_center = b.face_center(axis, sign);
            let tip = add_scaled(face_center, axis_dir(axis, sign), stick_len);
            out[axis * 2 + i] = FaceHandle {
                axis,
                sign,
                face_center,
                tip,
                stick_len,
                ball_radius,
            };
        }
    }
    out
}

/// Handle geometry for the overlay pipeline: (line segments, triangles).
/// Each handle is a stick line from the face center to a small shaded
/// sphere at the tip, colored by axis (X red / Y green / Z blue).
/// Handles facing away from `eye` are drawn translucent so front/back
/// is readable; `highlight` (hovered/dragged handle index) is brightened
/// toward white with a larger ball.
pub fn box_handle_geometry(
    b: &Box3,
    eye: Option<[f32; 3]>,
    highlight: Option<usize>,
) -> (Vec<LineVertex>, Vec<LineVertex>) {
    let handles = box_handles(b);
    let mut lines = Vec::with_capacity(12);
    let mut tris = Vec::new();
    for (idx, h) in handles.iter().enumerate() {
        let c = AXIS_COLORS[h.axis];
        let facing = match eye {
            Some(e) => {
                let to_eye = [
                    e[0] - h.face_center[0],
                    e[1] - h.face_center[1],
                    e[2] - h.face_center[2],
                ];
                to_eye[h.axis] * h.sign > 0.0
            }
            None => true,
        };
        let highlighted = highlight == Some(idx);
        let alpha = if highlighted || facing { 1.0 } else { 0.35 };
        let mix = if highlighted { 0.55 } else { 0.0 };
        let rgb = [
            c[0] + (1.0 - c[0]) * mix,
            c[1] + (1.0 - c[1]) * mix,
            c[2] + (1.0 - c[2]) * mix,
        ];
        let color = [rgb[0], rgb[1], rgb[2], alpha];
        lines.push(v(h.face_center, color));
        lines.push(v(h.tip, color));
        let radius = if highlighted {
            h.ball_radius * 1.35
        } else {
            h.ball_radius
        };
        // Stick as a thin prism too: wgpu lines are 1 px and get lost
        // against the cloud; the prism reads as a raised rod.
        tris.extend(stick_tris(
            h.face_center,
            h.tip,
            h.axis,
            // Rod thickness roughly unchanged from v3 despite the
            // smaller ball (0.30 of the new radius ≈ 0.22 of the old).
            radius * 0.30,
            rgb,
            alpha,
        ));
        tris.extend(sphere_tris(h.tip, radius, rgb, alpha));
    }
    (lines, tris)
}

/// Thin hexagonal prism from `a` to `b` (axis-aligned direction),
/// flat-shaded. Used for the handle sticks.
fn stick_tris(
    a: [f32; 3],
    b: [f32; 3],
    axis: usize,
    radius: f32,
    rgb: [f32; 3],
    alpha: f32,
) -> Vec<LineVertex> {
    const SIDES: usize = 6;
    let u = axis_dir((axis + 1) % 3, 1.0);
    let w = axis_dir((axis + 2) % 3, 1.0);
    let ring = |center: [f32; 3], i: usize| -> [f32; 3] {
        let phi = std::f32::consts::TAU * i as f32 / SIDES as f32;
        add_scaled(
            add_scaled(center, u, phi.cos() * radius),
            w,
            phi.sin() * radius,
        )
    };
    let mut out = Vec::with_capacity(SIDES * 6);
    for i in 0..SIDES {
        // Alternate slight shading per side so the rod reads as round.
        let shade = if i % 2 == 0 { 0.95 } else { 0.7 };
        let color = [rgb[0] * shade, rgb[1] * shade, rgb[2] * shade, alpha];
        let quad = [ring(a, i), ring(a, i + 1), ring(b, i + 1), ring(b, i)];
        for j in [0, 1, 2, 0, 2, 3] {
            out.push(v(quad[j], color));
        }
    }
    out
}

/// Low-poly UV sphere as triangles with simple fixed-light shading.
fn sphere_tris(center: [f32; 3], radius: f32, rgb: [f32; 3], alpha: f32) -> Vec<LineVertex> {
    const LAT: usize = 8;
    const LON: usize = 12;
    // Fixed light direction (normalized-ish), shading only.
    let light = [0.45f32, 0.35, 0.82];
    let point = |lat: usize, lon: usize| -> ([f32; 3], f32) {
        let theta = std::f32::consts::PI * lat as f32 / LAT as f32; // 0..pi from +Z
        let phi = 2.0 * std::f32::consts::TAU * lon as f32 / LON as f32;
        let n = [
            theta.sin() * phi.cos(),
            theta.sin() * phi.sin(),
            theta.cos(),
        ];
        let shade = 0.75 + 0.35 * (n[0] * light[0] + n[1] * light[1] + n[2] * light[2]).max(0.0);
        (
            [
                center[0] + n[0] * radius,
                center[1] + n[1] * radius,
                center[2] + n[2] * radius,
            ],
            shade,
        )
    };
    let mut out = Vec::with_capacity(LAT * LON * 6);
    for lat in 0..LAT {
        for lon in 0..LON {
            let quad = [
                point(lat, lon),
                point(lat, lon + 1),
                point(lat + 1, lon + 1),
                point(lat + 1, lon),
            ];
            for i in [0, 1, 2, 0, 2, 3] {
                let (pos, shade) = quad[i];
                out.push(v(
                    pos,
                    [rgb[0] * shade, rgb[1] * shade, rgb[2] * shade, alpha],
                ));
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn axes_geometry_counts_and_colors() {
        let lines = axes_lines([1.0, 2.0, 3.0], 10.0);
        // Per axis: shaft 2 + arrowhead 4 segments * 2 + 6 dashes * 2 = 22.
        assert_eq!(lines.len(), 3 * 22);
        // X shaft: origin -> origin + (10,0,0), red.
        assert_eq!(lines[0].pos, [1.0, 2.0, 3.0]);
        assert_eq!(lines[1].pos, [11.0, 2.0, 3.0]);
        assert_eq!(lines[0].color[..3], AXIS_COLORS[0]);
        // Negative dashes are faded and go the other way.
        let dash = &lines[10];
        assert!(dash.color[3] < 1.0);
        assert!(dash.pos[0] <= 1.0);
    }

    #[test]
    fn axes_labels_at_positive_tips() {
        let labels = axes_labels([0.0, 0.0, 0.0], 10.0);
        assert_eq!(labels[0].1, "X");
        assert!(labels[0].0[0] > 10.0 && labels[0].0[1] == 0.0);
        assert_eq!(labels[1].1, "Y");
        assert!(labels[1].0[1] > 10.0);
        assert_eq!(labels[2].1, "Z");
        assert!(labels[2].0[2] > 10.0);
    }

    #[test]
    fn box_handles_six_faces_outward_short_sticks() {
        let b = Box3 {
            center: [1.0, 2.0, 3.0],
            size: [10.0, 4.0, 1.0],
        };
        let hs = box_handles(&b);
        assert_eq!(hs.len(), 6);
        // Order [+X, -X, +Y, -Y, +Z, -Z].
        assert_eq!((hs[0].axis, hs[0].sign), (0, 1.0));
        assert_eq!((hs[1].axis, hs[1].sign), (0, -1.0));
        assert_eq!((hs[4].axis, hs[4].sign), (2, 1.0));
        assert_eq!(hs[0].face_center, [6.0, 2.0, 3.0]);
        assert_eq!(hs[1].face_center, [-4.0, 2.0, 3.0]);
        let diag = (100.0f32 + 16.0 + 1.0).sqrt();
        for h in &hs {
            // Tip is outside the box, displaced only along the normal.
            assert!(!b.contains(h.tip), "tip {:?} inside box", h.tip);
            for axis in 0..3 {
                if axis == h.axis {
                    assert!((h.tip[axis] - h.face_center[axis]).abs() > 0.0);
                    assert_eq!(
                        (h.tip[axis] - h.face_center[axis]).signum(),
                        h.sign
                    );
                } else {
                    assert_eq!(h.tip[axis], h.face_center[axis]);
                }
            }
            // Stick: ~20% of axis size, clamped to [3%, 22%] of diagonal.
            assert!(h.stick_len >= 0.03 * diag - 1e-6);
            assert!(h.stick_len <= 0.22 * diag + 1e-6);
            assert!(h.ball_radius > 0.0 && h.ball_radius < h.stick_len);
            // v4 smaller ball: 25% of stick, clamped to [1.2%, 4%] of diag.
            assert!(h.ball_radius >= 0.012 * diag - 1e-6);
            assert!(h.ball_radius <= 0.04 * diag + 1e-6);
        }
        // X ball: 0.25 * 2 m stick = 0.5, clamped to 4% of diagonal.
        assert!((hs[0].ball_radius - 0.04 * diag).abs() < 1e-6);
        // X stick is 20% of 10 m = 2 m (within clamps).
        assert!((hs[0].stick_len - 2.0).abs() < 1e-6);
        // Thin Z axis: stick clamped up to the 3%-of-diagonal floor.
        assert!((hs[4].stick_len - 0.03 * diag).abs() < 1e-6);
    }

    #[test]
    fn box_handle_geometry_counts_and_facing_alpha() {
        let b = Box3 {
            center: [0.0, 0.0, 0.0],
            size: [4.0, 4.0, 4.0],
        };
        // Eye on +X side: +X handle opaque, -X handle translucent.
        let (lines, tris) = box_handle_geometry(&b, Some([100.0, 0.0, 0.0]), None);
        assert_eq!(lines.len(), 12); // 6 sticks * 2
        // 6 handles * (sphere 8 lat * 12 lon * 6 verts + stick prism 36).
        assert_eq!(tris.len(), 6 * (8 * 12 * 6 + 36));
        assert_eq!(lines[0].color[3], 1.0); // +X stick
        assert!(lines[2].color[3] < 1.0); // -X stick faded
        // Highlight brightens even a back-facing handle.
        let (lines, _) = box_handle_geometry(&b, Some([100.0, 0.0, 0.0]), Some(1));
        assert_eq!(lines[2].color[3], 1.0);
        assert!(lines[2].color[0] > lines[0].color[0] || lines[2].color[1] > 0.2);
    }

    #[test]
    fn box_geometry_counts() {
        let b = Box3 {
            center: [0.0, 0.0, 0.0],
            size: [2.0, 4.0, 6.0],
        };
        assert_eq!(box_lines(&b).len(), 24);
        assert_eq!(box_faces(&b).len(), 36);
        assert!(box_faces(&b).iter().all(|vtx| vtx.color[3] < 1.0));
    }
}
