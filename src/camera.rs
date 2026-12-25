//! Orbit camera (CloudCompare-style): left-drag rotate, right/middle-drag
//! pan, wheel zoom. Z-up world, matching LiDAR convention.

use glam::{Mat4, Vec3};

/// Standard view directions (Z-up world). Switching keeps the current
/// target and distance, only the direction changes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ViewPreset {
    /// Looking down -Z at the XY plane (+X right, +Y up on screen).
    Top,
    /// Looking along +Y from the front (-Y side), Z up.
    Front,
    /// Looking along -X from the +X side, Z up.
    Side,
}

#[derive(Clone, Copy, Debug)]
pub struct OrbitCamera {
    pub target: Vec3,
    /// Rotation around Z axis, radians.
    pub yaw: f32,
    /// Elevation angle, radians, clamped away from the poles.
    pub pitch: f32,
    pub distance: f32,
    /// Scene radius, used for near/far planes and pan speed.
    pub scene_radius: f32,
}

impl Default for OrbitCamera {
    fn default() -> Self {
        Self {
            target: Vec3::ZERO,
            yaw: -0.7,
            pitch: 0.55,
            distance: 50.0,
            scene_radius: 25.0,
        }
    }
}

impl OrbitCamera {
    /// Frame a cloud given its center and bounding radius.
    pub fn frame(&mut self, center: [f32; 3], radius: f32) {
        self.target = Vec3::from_array(center);
        self.scene_radius = radius.max(0.01);
        // Fit sphere in a 60-degree vertical FOV with a little margin.
        self.distance = self.scene_radius / (30f32.to_radians().tan()) * 1.05;
    }

    /// Jump to a standard view direction, keeping target/distance.
    /// Top view stops just short of the pole (pitch clamp) so the
    /// Z-up look-at stays well-defined and the image does not flip.
    pub fn set_view(&mut self, preset: ViewPreset) {
        match preset {
            ViewPreset::Top => {
                self.yaw = -std::f32::consts::FRAC_PI_2;
                self.pitch = 1.53;
            }
            ViewPreset::Front => {
                self.yaw = -std::f32::consts::FRAC_PI_2;
                self.pitch = 0.0;
            }
            ViewPreset::Side => {
                self.yaw = 0.0;
                self.pitch = 0.0;
            }
        }
    }

    pub fn eye(&self) -> Vec3 {
        let (sy, cy) = self.yaw.sin_cos();
        let (sp, cp) = self.pitch.sin_cos();
        self.target
            + Vec3::new(cp * cy, cp * sy, sp) * self.distance
    }

    pub fn view_matrix(&self) -> Mat4 {
        glam::camera::rh::view::look_at_mat4(self.eye(), self.target, Vec3::Z)
    }

    pub fn proj_matrix(&self, aspect: f32) -> Mat4 {
        let near = (self.distance - self.scene_radius * 1.5).max(self.distance * 0.001).max(0.001);
        let far = self.distance + self.scene_radius * 4.0;
        glam::camera::rh::proj::directx::perspective(60f32.to_radians(), aspect.max(0.01), near, far)
    }

    pub fn view_proj(&self, aspect: f32) -> Mat4 {
        self.proj_matrix(aspect) * self.view_matrix()
    }

    pub fn rotate(&mut self, dx_px: f32, dy_px: f32) {
        self.yaw -= dx_px * 0.005;
        self.pitch = (self.pitch + dy_px * 0.005).clamp(-1.53, 1.53);
    }

    /// Pan in the camera plane. dx/dy in pixels, viewport height in pixels.
    pub fn pan(&mut self, dx_px: f32, dy_px: f32, viewport_h_px: f32) {
        let world_per_px =
            2.0 * self.distance * (30f32.to_radians().tan()) / viewport_h_px.max(1.0);
        let view = self.view_matrix();
        // Camera right/up in world space are rows of the view rotation.
        let right = Vec3::new(view.x_axis.x, view.y_axis.x, view.z_axis.x);
        let up = Vec3::new(view.x_axis.y, view.y_axis.y, view.z_axis.y);
        self.target += (-right * dx_px + up * dy_px) * world_per_px;
    }

    /// Camera right/up axes in world space (for dragging objects in the
    /// screen plane).
    pub fn right_up(&self) -> (Vec3, Vec3) {
        let view = self.view_matrix();
        (
            Vec3::new(view.x_axis.x, view.y_axis.x, view.z_axis.x),
            Vec3::new(view.x_axis.y, view.y_axis.y, view.z_axis.y),
        )
    }

    /// World units per screen pixel at the target depth.
    pub fn world_per_px(&self, viewport_h_px: f32) -> f32 {
        2.0 * self.distance * (30f32.to_radians().tan()) / viewport_h_px.max(1.0)
    }

    pub fn zoom(&mut self, scroll_delta: f32) {
        let factor = (-scroll_delta * 0.0015).exp();
        self.distance = (self.distance * factor)
            .clamp(self.scene_radius * 0.001, self.scene_radius * 50.0);
    }

    /// Zoom by a multiplicative factor (egui `zoom_delta` from
    /// Ctrl+wheel / pinch): factor > 1 moves closer.
    pub fn zoom_factor(&mut self, factor: f32) {
        if factor > 0.0 {
            self.distance = (self.distance / factor)
                .clamp(self.scene_radius * 0.001, self.scene_radius * 50.0);
        }
    }

    /// Project a world point to viewport pixel coordinates.
    /// `rect_min`/`rect_size` describe the viewport in the same pixel space
    /// the caller wants back (egui points). Returns (x, y, ndc_z) or None
    /// when the point is behind the camera.
    pub fn project(
        &self,
        p: [f32; 3],
        rect_min: (f32, f32),
        rect_size: (f32, f32),
    ) -> Option<(f32, f32, f32)> {
        let aspect = rect_size.0 / rect_size.1.max(1.0);
        project_with_mvp(&self.view_proj(aspect), p, rect_min, rect_size)
    }
}

pub fn project_with_mvp(
    mvp: &Mat4,
    p: [f32; 3],
    rect_min: (f32, f32),
    rect_size: (f32, f32),
) -> Option<(f32, f32, f32)> {
    let clip = *mvp * glam::Vec4::new(p[0], p[1], p[2], 1.0);
    if clip.w <= 0.0 {
        return None;
    }
    let ndc = clip.truncate() / clip.w;
    let x = rect_min.0 + (ndc.x * 0.5 + 0.5) * rect_size.0;
    let y = rect_min.1 + (0.5 - ndc.y * 0.5) * rect_size.1;
    Some((x, y, ndc.z))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn target_projects_to_viewport_center() {
        let mut cam = OrbitCamera::default();
        cam.frame([10.0, 20.0, 5.0], 30.0);
        let (x, y, z) = cam
            .project([10.0, 20.0, 5.0], (100.0, 50.0), (800.0, 600.0))
            .unwrap();
        assert!((x - 500.0).abs() < 0.5, "x={x}");
        assert!((y - 350.0).abs() < 0.5, "y={y}");
        assert!(z > 0.0 && z < 1.0, "z={z}");
    }

    #[test]
    fn point_behind_camera_is_none() {
        let cam = OrbitCamera::default();
        let eye = cam.eye();
        let behind = eye + (eye - cam.target).normalize() * 10.0;
        assert!(cam
            .project(behind.to_array(), (0.0, 0.0), (800.0, 600.0))
            .is_none());
    }

    #[test]
    fn rotate_and_zoom_change_view() {
        let mut cam = OrbitCamera::default();
        let eye0 = cam.eye();
        cam.rotate(100.0, 0.0);
        assert!(cam.eye().distance(eye0) > 1.0);
        let d0 = cam.distance;
        cam.zoom(240.0);
        assert!(cam.distance < d0);
        cam.pitch = 10.0;
        cam.rotate(0.0, 0.0);
        assert!(cam.pitch <= 1.53);
    }

    #[test]
    fn view_presets_keep_target_and_distance() {
        let mut cam = OrbitCamera::default();
        cam.frame([10.0, 20.0, 5.0], 30.0);
        let (target, distance) = (cam.target, cam.distance);
        // Top: eye almost directly above the target.
        cam.set_view(ViewPreset::Top);
        let e = cam.eye();
        assert!(e.z > target.z + distance * 0.99, "eye={e}");
        assert!((e.x - target.x).abs() < distance * 0.05);
        // +Y point projects above center, +X right of center.
        let (cx, cy, _) = cam.project(target.to_array(), (0.0, 0.0), (800.0, 600.0)).unwrap();
        let (yx, yy, _) = cam
            .project((target + Vec3::Y * 5.0).to_array(), (0.0, 0.0), (800.0, 600.0))
            .unwrap();
        let (xx, _, _) = cam
            .project((target + Vec3::X * 5.0).to_array(), (0.0, 0.0), (800.0, 600.0))
            .unwrap();
        assert!(yy < cy && (yx - cx).abs() < 1.0, "y proj=({yx},{yy}) center=({cx},{cy})");
        assert!(xx > cx);
        // Front: eye on -Y at target height.
        cam.set_view(ViewPreset::Front);
        let e = cam.eye();
        assert!(e.y < target.y - distance * 0.99 && (e.z - target.z).abs() < 0.01);
        // Side: eye on +X at target height.
        cam.set_view(ViewPreset::Side);
        let e = cam.eye();
        assert!(e.x > target.x + distance * 0.99 && (e.z - target.z).abs() < 0.01);
        assert_eq!(cam.target, target);
        assert_eq!(cam.distance, distance);
    }

    #[test]
    fn pan_moves_target() {
        let mut cam = OrbitCamera::default();
        let t0 = cam.target;
        cam.pan(50.0, 0.0, 600.0);
        assert!(cam.target.distance(t0) > 0.01);
    }
}
