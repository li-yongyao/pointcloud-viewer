//! Point cloud data container, bounding box, color modes and demo data.

#[derive(Clone, Debug, Default)]
pub struct PointCloud {
    pub positions: Vec<[f32; 3]>,
    /// Per-point RGB (0..=255) when the source file carried colors.
    pub colors: Option<Vec<[u8; 3]>>,
    /// Per-point intensity when the source file carried it.
    pub intensity: Option<Vec<f32>>,
    /// Display name (usually the file name).
    pub name: String,
    /// Source format label ("PCD" / "PLY" / "XYZ" / "LAS" / "LAZ" / "演示").
    pub format: String,
    /// Offset subtracted from the original coordinates at load time
    /// (large-coordinate LAS files are recentered for f32 precision).
    /// Add it back to recover original coordinates; zero normally.
    pub origin_offset: [f64; 3],
}

impl PointCloud {
    pub fn len(&self) -> usize {
        self.positions.len()
    }

    pub fn is_empty(&self) -> bool {
        self.positions.is_empty()
    }

    /// (min, max) corners of the axis-aligned bounding box.
    /// Non-finite points are ignored. Returns zeros for an empty cloud.
    pub fn bbox(&self) -> ([f32; 3], [f32; 3]) {
        let mut min = [f32::INFINITY; 3];
        let mut max = [f32::NEG_INFINITY; 3];
        for p in &self.positions {
            if !p.iter().all(|v| v.is_finite()) {
                continue;
            }
            for i in 0..3 {
                min[i] = min[i].min(p[i]);
                max[i] = max[i].max(p[i]);
            }
        }
        if min[0] == f32::INFINITY {
            return ([0.0; 3], [0.0; 3]);
        }
        (min, max)
    }

    pub fn center(&self) -> [f32; 3] {
        let (min, max) = self.bbox();
        [
            (min[0] + max[0]) * 0.5,
            (min[1] + max[1]) * 0.5,
            (min[2] + max[2]) * 0.5,
        ]
    }

    /// Mean of all finite points (f64 accumulation), zeros when empty.
    pub fn centroid(&self) -> [f64; 3] {
        let mut sum = [0.0f64; 3];
        let mut n = 0u64;
        for p in &self.positions {
            if p.iter().all(|v| v.is_finite()) {
                for i in 0..3 {
                    sum[i] += p[i] as f64;
                }
                n += 1;
            }
        }
        if n == 0 {
            return [0.0; 3];
        }
        [sum[0] / n as f64, sum[1] / n as f64, sum[2] / n as f64]
    }

    /// New cloud keeping only points where `keep(index, position)` is
    /// true; colors/intensity are filtered in step. Name, format and
    /// origin offset carry over.
    pub fn filtered(&self, keep: impl Fn(usize, [f32; 3]) -> bool) -> PointCloud {
        let mut positions = Vec::new();
        let mut colors: Option<Vec<[u8; 3]>> = self.colors.as_ref().map(|_| Vec::new());
        let mut intensity: Option<Vec<f32>> = self.intensity.as_ref().map(|_| Vec::new());
        for (i, p) in self.positions.iter().enumerate() {
            if keep(i, *p) {
                positions.push(*p);
                if let (Some(dst), Some(src)) = (&mut colors, &self.colors) {
                    dst.push(src[i]);
                }
                if let (Some(dst), Some(src)) = (&mut intensity, &self.intensity) {
                    dst.push(src[i]);
                }
            }
        }
        PointCloud {
            positions,
            colors,
            intensity,
            name: self.name.clone(),
            format: self.format.clone(),
            origin_offset: self.origin_offset,
        }
    }

    /// Half of the bounding-box diagonal; used to frame the cloud.
    pub fn radius(&self) -> f32 {
        let (min, max) = self.bbox();
        let d = [
            max[0] - min[0],
            max[1] - min[1],
            max[2] - min[2],
        ];
        (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt() * 0.5
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ColorMode {
    Height,
    Rgb,
    Intensity,
    Solid,
}

/// Blue -> cyan -> green -> yellow -> red gradient, t in [0, 1].
pub fn gradient(t: f32) -> [f32; 3] {
    let t = t.clamp(0.0, 1.0);
    let stops: [[f32; 3]; 5] = [
        [0.15, 0.25, 0.95],
        [0.0, 0.85, 0.95],
        [0.1, 0.9, 0.3],
        [0.98, 0.9, 0.15],
        [0.95, 0.2, 0.1],
    ];
    let x = t * (stops.len() - 1) as f32;
    let i = (x.floor() as usize).min(stops.len() - 2);
    let f = x - i as f32;
    [
        stops[i][0] + (stops[i + 1][0] - stops[i][0]) * f,
        stops[i][1] + (stops[i + 1][1] - stops[i][1]) * f,
        stops[i][2] + (stops[i + 1][2] - stops[i][2]) * f,
    ]
}

pub const SELECTED_COLOR: [f32; 3] = [1.0, 0.45, 0.05];
pub const SOLID_COLOR: [f32; 3] = [0.75, 0.82, 0.9];

/// Compute the GPU color buffer for a color mode. Selected points (when a
/// selection mask is given) are overridden with [`SELECTED_COLOR`].
/// Falls back gracefully when the cloud lacks RGB / intensity data.
pub fn compute_colors(
    cloud: &PointCloud,
    mode: ColorMode,
    selected: Option<&[bool]>,
) -> Vec<[f32; 3]> {
    compute_colors_ranged(cloud, mode, selected, None)
}

/// Like [`compute_colors`], but height coloring uses the given shared
/// (z_min, z_max) range so overlapping files share one gradient.
pub fn compute_colors_ranged(
    cloud: &PointCloud,
    mode: ColorMode,
    selected: Option<&[bool]>,
    height_range: Option<(f32, f32)>,
) -> Vec<[f32; 3]> {
    let n = cloud.len();
    let mut out = vec![SOLID_COLOR; n];
    match mode {
        ColorMode::Solid => {}
        ColorMode::Rgb => {
            if let Some(rgb) = &cloud.colors {
                for (o, c) in out.iter_mut().zip(rgb.iter()) {
                    *o = [c[0] as f32 / 255.0, c[1] as f32 / 255.0, c[2] as f32 / 255.0];
                }
            }
        }
        ColorMode::Height => {
            let (zmin, zmax) = match height_range {
                Some(r) => r,
                None => {
                    let (min, max) = cloud.bbox();
                    (min[2], max[2])
                }
            };
            let span = (zmax - zmin).max(1e-9);
            for (o, p) in out.iter_mut().zip(cloud.positions.iter()) {
                *o = gradient((p[2] - zmin) / span);
            }
        }
        ColorMode::Intensity => {
            if let Some(inten) = &cloud.intensity {
                let mut lo = f32::INFINITY;
                let mut hi = f32::NEG_INFINITY;
                for v in inten.iter().filter(|v| v.is_finite()) {
                    lo = lo.min(*v);
                    hi = hi.max(*v);
                }
                if lo.is_finite() {
                    let span = (hi - lo).max(1e-9);
                    for (o, v) in out.iter_mut().zip(inten.iter()) {
                        *o = gradient((v - lo) / span);
                    }
                }
            }
        }
    }
    if let Some(mask) = selected {
        for (o, s) in out.iter_mut().zip(mask.iter()) {
            if *s {
                *o = SELECTED_COLOR;
            }
        }
    }
    out
}

/// Synthetic demo cloud: rolling terrain + a box + a sphere + a spiral,
/// with RGB colors and intensity so every color mode can be tried.
pub fn demo_cloud() -> PointCloud {
    let mut positions = Vec::new();
    let mut colors = Vec::new();
    let mut intensity = Vec::new();

    // Deterministic pseudo-random generator (xorshift) so the demo is stable.
    let mut seed: u64 = 0x9E37_79B9_7F4A_7C15;
    let mut rand = move || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 11) as f64 / (1u64 << 53) as f64
    };

    // Terrain: 60 x 40 m gentle hills.
    for _ in 0..120_000 {
        let x = (rand() as f32 - 0.5) * 60.0;
        let y = (rand() as f32 - 0.5) * 40.0;
        let z = (x * 0.12).sin() * 1.2 + (y * 0.18).cos() * 0.9 + rand() as f32 * 0.05;
        positions.push([x, y, z]);
        colors.push([90, 140, 80]);
        intensity.push(0.3 + rand() as f32 * 0.3);
    }
    // Box (building) 8 x 6 x 7 m, surfaces only.
    for _ in 0..30_000 {
        let face = (rand() * 5.0) as i32;
        let (u, v) = (rand() as f32, rand() as f32);
        let p = match face {
            0 => [10.0 + u * 8.0, -3.0, v * 7.0],
            1 => [10.0 + u * 8.0, 3.0, v * 7.0],
            2 => [10.0, -3.0 + u * 6.0, v * 7.0],
            3 => [18.0, -3.0 + u * 6.0, v * 7.0],
            _ => [10.0 + u * 8.0, -3.0 + v * 6.0, 7.0],
        };
        positions.push(p);
        colors.push([180, 160, 140]);
        intensity.push(0.7 + rand() as f32 * 0.3);
    }
    // Sphere r=3 at (-14, 6, 3).
    for _ in 0..20_000 {
        let theta = rand() as f32 * std::f32::consts::TAU;
        let phi = (2.0 * rand() as f32 - 1.0).acos();
        let r = 3.0;
        positions.push([
            -14.0 + r * phi.sin() * theta.cos(),
            6.0 + r * phi.sin() * theta.sin(),
            3.0 + r * phi.cos(),
        ]);
        colors.push([70, 130, 220]);
        intensity.push(0.5 + rand() as f32 * 0.4);
    }
    // Spiral tower.
    for i in 0..15_000 {
        let t = i as f32 / 15_000.0;
        let a = t * std::f32::consts::TAU * 6.0;
        positions.push([a.cos() * 2.5, -12.0 + a.sin() * 2.5, t * 12.0]);
        colors.push([230, 120, 60]);
        intensity.push(t);
    }

    PointCloud {
        positions,
        colors: Some(colors),
        intensity: Some(intensity),
        name: "演示点云 (demo)".to_owned(),
        format: "演示".to_owned(),
        origin_offset: [0.0; 3],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bbox_and_radius() {
        let c = PointCloud {
            positions: vec![[0.0, 0.0, 0.0], [2.0, 4.0, 6.0], [f32::NAN, 0.0, 0.0]],
            ..Default::default()
        };
        assert_eq!(c.bbox(), ([0.0, 0.0, 0.0], [2.0, 4.0, 6.0]));
        assert_eq!(c.center(), [1.0, 2.0, 3.0]);
        assert!((c.radius() - (56.0f32).sqrt() / 2.0).abs() < 1e-6);
    }

    #[test]
    fn gradient_endpoints() {
        for (got, want) in gradient(0.0).iter().zip([0.15, 0.25, 0.95]) {
            assert!((got - want).abs() < 1e-6);
        }
        for (got, want) in gradient(1.0).iter().zip([0.95, 0.2, 0.1]) {
            assert!((got - want).abs() < 1e-6);
        }
        assert_eq!(gradient(-1.0), gradient(0.0));
    }

    #[test]
    fn colors_height_and_selection_override() {
        let c = PointCloud {
            positions: vec![[0.0, 0.0, 0.0], [0.0, 0.0, 10.0]],
            ..Default::default()
        };
        let cols = compute_colors(&c, ColorMode::Height, Some(&[false, true]));
        assert_eq!(cols[0], gradient(0.0));
        assert_eq!(cols[1], SELECTED_COLOR);
    }

    #[test]
    fn demo_cloud_nonempty_with_attributes() {
        let c = demo_cloud();
        assert!(c.len() > 100_000);
        assert_eq!(c.colors.as_ref().unwrap().len(), c.len());
        assert_eq!(c.intensity.as_ref().unwrap().len(), c.len());
    }
}
