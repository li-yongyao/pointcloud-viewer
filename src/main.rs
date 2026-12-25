#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

//! Point cloud preview tool: egui UI + wgpu rendering.
//! Usage: pointcloud-viewer [--demo] [cloud1.ply cloud2.pcd ...]
//! Multiple files can be given on the command line or dropped onto the
//! window; each can be shown/hidden from the file list (several checked
//! = overlapping display). Without arguments an empty scene is shown
//! (drag files in to start); `--demo` loads the built-in demo cloud.
//! Runs on Windows and Linux.

use pointcloud_viewer::camera::{OrbitCamera, ViewPreset};
use pointcloud_viewer::cloud::{compute_colors_ranged, demo_cloud, ColorMode, PointCloud};
use pointcloud_viewer::loader::{load_file, pcd_binary_bytes};
use pointcloud_viewer::overlay::{
    axes_labels, axes_lines, box_faces, box_handle_geometry, box_handles, box_lines, LineVertex,
};
use pointcloud_viewer::render::{
    CloudDraw, LineCallback, LineRenderer, PointCallback, PointRenderer, Uniforms,
};
use pointcloud_viewer::scene::{CloudSet, CropUndo};
use pointcloud_viewer::selection::{
    box_select, dist, pick_handle, polyline_lengths, screen_drag_axis_delta, wheel_box_factor,
    Box3,
};
use pointcloud_viewer::settings::{self, Settings};
use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant};

#[derive(Clone, Copy, PartialEq, Eq)]
enum Mode {
    Browse,
    BoxSelect,
    Measure,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum SelectKind {
    Box3d,
    Rect,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum AxesOrigin {
    WorldOrigin,
    BboxCenter,
}

/// Per-file GPU upload state (versions gate re-uploads).
struct GpuEntry {
    positions: Arc<Vec<[f32; 3]>>,
    colors: Arc<Vec<[f32; 3]>>,
    pos_version: u64,
    col_version: u64,
    sent_pos: u64,
    sent_col: u64,
}

struct App {
    scene: CloudSet,
    gpu: HashMap<u64, GpuEntry>,
    version_counter: u64,
    demo_id: Option<u64>,
    camera: OrbitCamera,
    mode: Mode,
    select_kind: SelectKind,
    color_mode: ColorMode,
    point_size: f32,
    /// Selected points as (file id, point index), across visible files.
    selection: Vec<(u64, usize)>,
    select_drag: Option<(egui::Pos2, egui::Pos2)>,
    box3: Option<Box3>,
    /// Index (into box_handles order) of the face handle being dragged.
    drag_handle: Option<usize>,
    show_axes: bool,
    axes_origin: AxesOrigin,
    /// Left info panel visible (toggle: edge arrow button or H key).
    show_side_panel: bool,
    measure_points: Vec<[f32; 3]>,
    /// File shown in the info panel (click a file name); falls back to
    /// the first entry.
    info_id: Option<u64>,
    /// Snapshot to undo the last crop (Ctrl+Z); one level only.
    undo_crop: Option<CropUndo>,
    export_path: String,
    status: String,
    /// Persistent settings; UI controls write through to this and the
    /// change is saved (debounced) so the next launch starts the same.
    settings: Settings,
    settings_dirty_at: Option<Instant>,
    settings_status: String,
}

impl App {
    fn new(cc: &eframe::CreationContext<'_>, initial: Vec<PathBuf>, demo: bool) -> Self {
        install_cjk_font(&cc.egui_ctx);
        if let Some(render_state) = &cc.wgpu_render_state {
            let mut renderer = render_state.renderer.write();
            renderer.callback_resources.insert(PointRenderer::new(
                &render_state.device,
                render_state.target_format,
            ));
            renderer.callback_resources.insert(LineRenderer::new(
                &render_state.device,
                render_state.target_format,
            ));
        }
        let saved = settings::load();
        let mut app = Self {
            scene: CloudSet::new(),
            gpu: HashMap::new(),
            version_counter: 0,
            demo_id: None,
            camera: OrbitCamera::default(),
            mode: Mode::Browse,
            select_kind: SelectKind::Box3d,
            color_mode: saved.color_mode,
            point_size: saved.point_size,
            selection: Vec::new(),
            select_drag: None,
            box3: None,
            drag_handle: None,
            show_axes: saved.show_axes,
            axes_origin: if saved.axes_at_center {
                AxesOrigin::BboxCenter
            } else {
                AxesOrigin::WorldOrigin
            },
            show_side_panel: !saved.hide_side_panel_default,
            measure_points: Vec::new(),
            info_id: None,
            undo_crop: None,
            export_path: "selected.xyz".to_owned(),
            status: String::new(),
            settings: saved,
            settings_dirty_at: None,
            settings_status: String::new(),
        };
        if demo {
            app.add_demo();
            app.frame_visible();
        }
        if !initial.is_empty() {
            app.open_paths(&initial);
        }
        if app.scene.is_empty() {
            // Empty scene by default (v3): axes only, prompt to drop files.
            app.frame_visible();
            app.status = "拖入 pcd/ply/xyz/las/laz 文件开始".to_owned();
        }
        app
    }

    fn next_version(&mut self) -> u64 {
        self.version_counter += 1;
        self.version_counter
    }

    fn add_demo(&mut self) {
        if self.demo_id.is_some() {
            return;
        }
        let id = self.add_cloud(demo_cloud());
        self.demo_id = Some(id);
    }

    fn add_cloud(&mut self, cloud: PointCloud) -> u64 {
        let positions = Arc::new(cloud.positions.clone());
        let id = self.scene.add(cloud);
        let pos_version = self.next_version();
        self.gpu.insert(
            id,
            GpuEntry {
                positions,
                colors: Arc::new(Vec::new()),
                pos_version,
                col_version: 0,
                sent_pos: 0,
                sent_col: 0,
            },
        );
        self.refresh_entry_colors(id);
        id
    }

    fn remove_entry(&mut self, id: u64) {
        self.scene.remove(id);
        self.gpu.remove(&id);
        if self.demo_id == Some(id) {
            self.demo_id = None;
        }
        self.selection.retain(|(fid, _)| *fid != id);
        if let Some(undo) = &mut self.undo_crop {
            undo.retain(|(fid, _)| *fid != id);
        }
        if self.info_id == Some(id) {
            self.info_id = None;
        }
        self.refresh_all_colors();
        if self.mode == Mode::BoxSelect && self.select_kind == SelectKind::Box3d {
            self.recompute_box_selection();
        }
    }

    /// Load files and append them to the scene (the demo cloud, when
    /// present via --demo or the side-panel button, is just another
    /// entry in the file list and can be unchecked/removed there).
    fn open_paths(&mut self, paths: &[PathBuf]) {
        if paths.is_empty() {
            return;
        }
        let mut loaded = 0usize;
        let mut total_pts = 0usize;
        for path in paths {
            match load_file(path) {
                Ok(cloud) => {
                    total_pts += cloud.len();
                    self.add_cloud(cloud);
                    loaded += 1;
                }
                Err(e) => {
                    self.status = format!("加载失败 {}: {e}", path.display());
                }
            }
        }
        if loaded > 0 {
            // Color mode stays whatever the user set (persisted default);
            // framing after open is a setting too.
            self.refresh_all_colors();
            if self.settings.auto_frame_on_open {
                self.frame_visible();
            }
            self.status = format!("已加载 {loaded} 个文件，共 {total_pts} 点");
        }
    }

    fn frame_visible(&mut self) {
        let (center, radius) = self.scene.visible_frame();
        self.camera.frame(center, radius);
    }

    fn height_range(&self) -> Option<(f32, f32)> {
        self.scene.visible_bbox().map(|(min, max)| (min[2], max[2]))
    }

    fn refresh_entry_colors(&mut self, id: u64) {
        let Some(entry) = self.scene.get(id) else {
            return;
        };
        let mask: Option<Vec<bool>> = if self.selection.iter().any(|(f, _)| *f == id) {
            let mut m = vec![false; entry.cloud.len()];
            for (fid, idx) in &self.selection {
                if *fid == id && *idx < m.len() {
                    m[*idx] = true;
                }
            }
            Some(m)
        } else {
            None
        };
        let colors = compute_colors_ranged(
            &entry.cloud,
            self.color_mode,
            mask.as_deref(),
            self.height_range(),
        );
        let version = self.next_version();
        if let Some(g) = self.gpu.get_mut(&id) {
            g.colors = Arc::new(colors);
            g.col_version = version;
        }
    }

    fn refresh_all_colors(&mut self) {
        let ids: Vec<u64> = self.scene.entries.iter().map(|e| e.id).collect();
        for id in ids {
            self.refresh_entry_colors(id);
        }
    }

    /// Create the default 3D box (scene center, 1/3 size) if none exists.
    fn ensure_box(&mut self) {
        if self.box3.is_none() {
            let (min, max) = self
                .scene
                .visible_bbox()
                .unwrap_or(([-5.0; 3], [5.0; 3]));
            self.box3 = Some(Box3::default_for_bbox(min, max));
            self.recompute_box_selection();
        }
    }

    fn recompute_box_selection(&mut self) {
        if let Some(b) = self.box3 {
            self.selection = self.scene.select_in_box(&b);
            self.refresh_all_colors();
        }
    }

    /// Re-upload an entry's positions to the GPU after a crop/undo
    /// changed them (colors are refreshed separately).
    fn refresh_entry_positions(&mut self, id: u64) {
        let Some(entry) = self.scene.get(id) else {
            return;
        };
        let positions = Arc::new(entry.cloud.positions.clone());
        let version = self.next_version();
        if let Some(g) = self.gpu.get_mut(&id) {
            g.positions = positions;
            g.pos_version = version;
        }
    }

    /// Delete box points from / keep only box points in every visible
    /// file. In-memory only; Ctrl+Z undoes the last crop.
    fn crop(&mut self, keep_inside: bool) {
        let Some(b) = self.box3 else {
            self.status = "先进入三维框选生成盒子".to_owned();
            return;
        };
        let (undo, removed) = self.scene.crop_visible(&b, keep_inside);
        if removed == 0 {
            self.status = if keep_inside {
                "盒外没有点，无需裁剪".to_owned()
            } else {
                "盒内没有点，无需删除".to_owned()
            };
            return;
        }
        let ids: Vec<u64> = undo.iter().map(|(id, _)| *id).collect();
        self.undo_crop = Some(undo);
        for id in ids {
            self.refresh_entry_positions(id);
        }
        self.recompute_box_selection();
        self.refresh_all_colors();
        self.status = format!(
            "{} {removed} 点（仅内存，未改原文件；Ctrl+Z 撤销）",
            if keep_inside { "已裁剪掉盒外" } else { "已删除盒内" }
        );
    }

    fn undo_last_crop(&mut self) {
        let Some(undo) = self.undo_crop.take() else {
            return;
        };
        let restored = self.scene.undo_crop(undo);
        for id in &restored {
            self.refresh_entry_positions(*id);
        }
        if self.mode == Mode::BoxSelect && self.select_kind == SelectKind::Box3d {
            self.recompute_box_selection();
        } else {
            self.selection.clear();
        }
        self.refresh_all_colors();
        self.status = "已撤销上一次裁剪".to_owned();
    }

    fn export_selection(&mut self) {
        if self.selection.is_empty() {
            self.status = "没有选中点可导出".to_owned();
            return;
        }
        let mut text = String::new();
        let mut count = 0usize;
        for (fid, idx) in &self.selection {
            if let Some(entry) = self.scene.get(*fid) {
                if let Some(p) = entry.cloud.positions.get(*idx) {
                    // Restore original coordinates for recentered
                    // (georeferenced LAS) clouds.
                    let o = entry.cloud.origin_offset;
                    text.push_str(&format!(
                        "{} {} {}\n",
                        p[0] as f64 + o[0],
                        p[1] as f64 + o[1],
                        p[2] as f64 + o[2]
                    ));
                    count += 1;
                }
            }
        }
        match std::fs::write(&self.export_path, text) {
            Ok(()) => {
                self.status = format!("已导出 {count} 个选中点到 {}", self.export_path);
            }
            Err(e) => {
                self.status = format!("导出失败: {e}");
            }
        }
    }

    /// Export the current selection merged into one binary PCD
    /// (XYZ + intensity/RGB when any selected file carries them;
    /// files lacking a field contribute zeros). Path is the export
    /// path with its extension replaced by .pcd.
    fn export_selection_pcd(&mut self) {
        if self.selection.is_empty() {
            self.status = "没有选中点可导出".to_owned();
            return;
        }
        let any_intensity = self.selection.iter().any(|(fid, _)| {
            self.scene
                .get(*fid)
                .map(|e| e.cloud.intensity.is_some())
                .unwrap_or(false)
        });
        let any_color = self.selection.iter().any(|(fid, _)| {
            self.scene
                .get(*fid)
                .map(|e| e.cloud.colors.is_some())
                .unwrap_or(false)
        });
        let mut positions: Vec<[f64; 3]> = Vec::with_capacity(self.selection.len());
        let mut intensity: Vec<f32> = Vec::new();
        let mut colors: Vec<[u8; 3]> = Vec::new();
        for (fid, idx) in &self.selection {
            if let Some(entry) = self.scene.get(*fid) {
                if let Some(p) = entry.cloud.positions.get(*idx) {
                    let o = entry.cloud.origin_offset;
                    positions.push([
                        p[0] as f64 + o[0],
                        p[1] as f64 + o[1],
                        p[2] as f64 + o[2],
                    ]);
                    if any_intensity {
                        intensity.push(
                            entry
                                .cloud
                                .intensity
                                .as_ref()
                                .and_then(|v| v.get(*idx))
                                .copied()
                                .unwrap_or(0.0),
                        );
                    }
                    if any_color {
                        colors.push(
                            entry
                                .cloud
                                .colors
                                .as_ref()
                                .and_then(|v| v.get(*idx))
                                .copied()
                                .unwrap_or([0, 0, 0]),
                        );
                    }
                }
            }
        }
        let path = PathBuf::from(&self.export_path).with_extension("pcd");
        let bytes = pcd_binary_bytes(
            &positions,
            any_intensity.then_some(intensity.as_slice()),
            any_color.then_some(colors.as_slice()),
        );
        match std::fs::write(&path, bytes) {
            Ok(()) => {
                self.status = format!(
                    "已导出 {} 个选中点到 {}",
                    positions.len(),
                    path.display()
                );
            }
            Err(e) => {
                self.status = format!("导出失败: {e}");
            }
        }
    }

    fn axes_origin_pos(&self) -> [f32; 3] {
        match self.axes_origin {
            AxesOrigin::WorldOrigin => [0.0; 3],
            AxesOrigin::BboxCenter => self.scene.visible_frame().0,
        }
    }

    fn axes_len(&self) -> f32 {
        (self.scene.visible_frame().1 * 0.9).max(0.1)
    }

    /// Sync the live UI state into settings and schedule a debounced
    /// save (sliders fire every frame; the file is written once the
    /// user stops fiddling for ~0.7 s).
    fn mark_settings_dirty(&mut self) {
        self.settings.point_size = self.point_size;
        self.settings.color_mode = self.color_mode;
        self.settings.show_axes = self.show_axes;
        self.settings.axes_at_center = self.axes_origin == AxesOrigin::BboxCenter;
        self.settings_dirty_at = Some(Instant::now());
    }

    fn flush_settings(&mut self, ctx: &egui::Context) {
        if let Some(at) = self.settings_dirty_at {
            if at.elapsed() >= Duration::from_millis(700) {
                self.settings_dirty_at = None;
                match settings::save(&self.settings) {
                    Ok(_) => self.settings_status.clear(),
                    Err(e) => self.settings_status = e,
                }
            } else {
                ctx.request_repaint_after(Duration::from_millis(750));
            }
        }
    }

    fn set_mode(&mut self, mode: Mode) {
        if mode == Mode::BoxSelect && self.mode != Mode::BoxSelect {
            self.ensure_box();
        }
        self.mode = mode;
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = &ui.ctx().clone();
        // Drag & drop: append every dropped file.
        let dropped: Vec<PathBuf> = ctx.input(|i| {
            i.raw
                .dropped_files
                .iter()
                .map(|f| f.path().to_owned())
                .collect()
        });
        if !dropped.is_empty() {
            self.open_paths(&dropped);
        }

        // H toggles the side panel (ignored while a text field has
        // focus, so typing the export path cannot trigger it).
        if ctx.memory(|m| m.focused().is_none()) {
            if ctx.input(|i| i.key_pressed(egui::Key::H)) {
                self.show_side_panel = !self.show_side_panel;
            }
            // 1/2/3 switch mode, same as the floating bar.
            if ctx.input(|i| i.key_pressed(egui::Key::Num1)) {
                self.set_mode(Mode::Browse);
            }
            if ctx.input(|i| i.key_pressed(egui::Key::Num2)) {
                self.set_mode(Mode::BoxSelect);
            }
            if ctx.input(|i| i.key_pressed(egui::Key::Num3)) {
                self.set_mode(Mode::Measure);
            }
            // 4/5/6: top / front / side view presets.
            if ctx.input(|i| i.key_pressed(egui::Key::Num4)) {
                self.camera.set_view(ViewPreset::Top);
            }
            if ctx.input(|i| i.key_pressed(egui::Key::Num5)) {
                self.camera.set_view(ViewPreset::Front);
            }
            if ctx.input(|i| i.key_pressed(egui::Key::Num6)) {
                self.camera.set_view(ViewPreset::Side);
            }
            // Ctrl+Z undoes the last crop.
            if ctx.input(|i| i.modifiers.ctrl && i.key_pressed(egui::Key::Z)) {
                self.undo_last_crop();
            }
        }
        self.flush_settings(ctx);

        let mut panel_right = 0.0;
        if self.show_side_panel {
            let panel = egui::Panel::left("side")
                .resizable(true)
                .default_size(300.0)
                .show(ui, |ui| {
                    egui::ScrollArea::vertical().show(ui, |ui| {
                        self.side_panel(ui);
                    });
                });
            panel_right = panel.response.rect.right();
        }

        egui::CentralPanel::default().show(ui, |ui| {
            self.viewport(ui, ctx);
        });

        // Floating overlays, anchored to the viewport area (right of
        // the side panel when it is shown, window edge when hidden):
        // mode bar top-left, view buttons bottom-left, HUD bottom
        // center. Drawn after the central panel so they stay clickable.
        let screen = ctx.content_rect();
        self.mode_bar(ctx, panel_right);
        self.view_buttons(ctx, panel_right, screen);
        self.hud(ctx, panel_right);

        // Arrow tab on the panel's right edge (vertically centered) to
        // hide it; when hidden, the same tab sits on the window's left
        // edge to bring it back. Drawn last, in the foreground layer,
        // so it stays clickable above the viewport.
        let tab_center = egui::pos2(panel_right, screen.center().y);
        if side_panel_tab(ctx, tab_center, self.show_side_panel) {
            self.show_side_panel = !self.show_side_panel;
        }
    }
}

/// Semi-transparent dark frame shared by the floating overlays.
fn float_frame() -> egui::Frame {
    egui::Frame::default()
        .fill(egui::Color32::from_rgba_unmultiplied(26, 30, 38, 185))
        .stroke(egui::Stroke::new(
            1.0,
            egui::Color32::from_rgba_unmultiplied(150, 160, 175, 90),
        ))
        .corner_radius(8.0)
        .inner_margin(egui::Margin::symmetric(6, 5))
}

/// One toggle button in a floating bar: accent fill when selected,
/// transparent with muted text otherwise. Returns true when clicked.
fn float_toggle(ui: &mut egui::Ui, selected: bool, label: &str) -> bool {
    let text_color = if selected {
        egui::Color32::WHITE
    } else {
        egui::Color32::from_rgb(190, 198, 210)
    };
    let fill = if selected {
        egui::Color32::from_rgba_unmultiplied(46, 110, 190, 220)
    } else {
        egui::Color32::TRANSPARENT
    };
    ui.add(
        egui::Button::new(egui::RichText::new(label).color(text_color).size(14.0))
            .fill(fill)
            .stroke(egui::Stroke::NONE)
            .corner_radius(6.0),
    )
    .clicked()
}

impl App {
    /// Top-left floating mode bar (browse / box select / measure),
    /// with the box-select kind row expanding underneath.
    fn mode_bar(&mut self, ctx: &egui::Context, viewport_left: f32) {
        let mut clicked: Option<Mode> = None;
        let mut kind_clicked: Option<SelectKind> = None;
        egui::Area::new(egui::Id::unique("mode_bar"))
            .fixed_pos(egui::pos2(viewport_left + 10.0, 10.0))
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                float_frame().show(ui, |ui| {
                    ui.horizontal(|ui| {
                        for (mode, label) in [
                            (Mode::Browse, "浏览"),
                            (Mode::BoxSelect, "框选"),
                            (Mode::Measure, "测距"),
                        ] {
                            if float_toggle(ui, self.mode == mode, label) {
                                clicked = Some(mode);
                            }
                        }
                    });
                    if self.mode == Mode::BoxSelect {
                        ui.horizontal(|ui| {
                            for (kind, label) in [
                                (SelectKind::Box3d, "三维框选"),
                                (SelectKind::Rect, "矩形框选"),
                            ] {
                                if float_toggle(ui, self.select_kind == kind, label) {
                                    kind_clicked = Some(kind);
                                }
                            }
                        });
                    }
                });
            });
        if let Some(mode) = clicked {
            self.set_mode(mode);
        }
        if let Some(kind) = kind_clicked {
            self.select_kind = kind;
            if kind == SelectKind::Box3d {
                self.ensure_box();
                self.recompute_box_selection();
            }
        }
    }

    /// Bottom-left floating buttons: reset view, top/front/side view
    /// presets (keys 4/5/6), axes toggle.
    fn view_buttons(&mut self, ctx: &egui::Context, viewport_left: f32, screen: egui::Rect) {
        let mut reset = false;
        let mut axes_clicked = false;
        let mut preset: Option<ViewPreset> = None;
        egui::Area::new(egui::Id::unique("view_buttons"))
            .fixed_pos(egui::pos2(viewport_left + 10.0, screen.bottom() - 48.0))
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                float_frame().show(ui, |ui| {
                    ui.horizontal(|ui| {
                        if float_toggle(ui, false, "重置视角") {
                            reset = true;
                        }
                        for (p, label) in [
                            (ViewPreset::Top, "顶视"),
                            (ViewPreset::Front, "前视"),
                            (ViewPreset::Side, "侧视"),
                        ] {
                            if float_toggle(ui, false, label) {
                                preset = Some(p);
                            }
                        }
                        if float_toggle(ui, self.show_axes, "坐标轴") {
                            axes_clicked = true;
                        }
                    });
                });
            });
        if reset {
            self.frame_visible();
        }
        if let Some(p) = preset {
            self.camera.set_view(p);
        }
        if axes_clicked {
            self.show_axes = !self.show_axes;
            self.mark_settings_dirty();
        }
    }

    /// Bottom-center HUD: live measure totals, or box-select count.
    fn hud(&mut self, ctx: &egui::Context, viewport_left: f32) {
        let text = match self.mode {
            Mode::Measure if !self.measure_points.is_empty() => {
                if self.measure_points.len() == 1 {
                    "测距: 已选 1 点，再点选下一个".to_owned()
                } else {
                    let (segs, total) = polyline_lengths(&self.measure_points);
                    format!(
                        "测距总长 {:.3} m · 最近一段 {:.3} m · {} 点",
                        total,
                        segs.last().copied().unwrap_or(0.0),
                        self.measure_points.len()
                    )
                }
            }
            Mode::BoxSelect => format!("框选选中 {} 点", self.selection.len()),
            _ => return,
        };
        // Center on the viewport, not the window: shift right by half
        // the side-panel width.
        egui::Area::new(egui::Id::unique("hud"))
            .anchor(
                egui::Align2::CENTER_BOTTOM,
                egui::vec2(viewport_left / 2.0, -12.0),
            )
            .order(egui::Order::Foreground)
            .interactable(false)
            .show(ctx, |ui| {
                float_frame().show(ui, |ui| {
                    ui.label(
                        egui::RichText::new(text)
                            .color(egui::Color32::from_rgb(235, 240, 248))
                            .size(14.0),
                    );
                });
            });
    }

    fn side_panel(&mut self, ui: &mut egui::Ui) {
        ui.heading("点云预览");
        // --- file list ---
        ui.horizontal(|ui| {
            ui.label(format!("文件列表（{}）", self.scene.entries.len()));
            if ui.button("清空全部").clicked() {
                let ids: Vec<u64> = self.scene.entries.iter().map(|e| e.id).collect();
                for id in ids {
                    self.scene.remove(id);
                    self.gpu.remove(&id);
                }
                self.demo_id = None;
                self.info_id = None;
                self.undo_crop = None;
                self.selection.clear();
                self.measure_points.clear();
                self.box3 = None;
                self.drag_handle = None;
                self.status = "已清空，拖文件到窗口重新打开".to_owned();
            }
            if self.demo_id.is_none() && ui.button("添加演示点云").clicked() {
                self.add_demo();
                self.refresh_all_colors();
            }
        });
        let mut toggle: Option<(u64, bool)> = None;
        let mut remove: Option<u64> = None;
        let mut pick_info: Option<u64> = None;
        for entry in &self.scene.entries {
            ui.horizontal(|ui| {
                let mut vis = entry.visible;
                if ui.checkbox(&mut vis, "").changed() {
                    toggle = Some((entry.id, vis));
                }
                // Clicking the name shows this file in the info panel.
                let label = format!("{}（{} 点）", entry.cloud.name, entry.cloud.len());
                if ui
                    .selectable_label(self.info_id == Some(entry.id), label)
                    .clicked()
                {
                    pick_info = Some(entry.id);
                }
                if ui.small_button("✕").clicked() {
                    remove = Some(entry.id);
                }
            });
        }
        if let Some(id) = pick_info {
            self.info_id = Some(id);
        }
        if self.scene.is_empty() {
            ui.label("（无文件，拖入 pcd/ply/xyz/las/laz 文件开始）");
        }
        if let Some((id, vis)) = toggle {
            if let Some(e) = self.scene.entries.iter_mut().find(|e| e.id == id) {
                e.visible = vis;
            }
            self.refresh_all_colors();
            if self.mode == Mode::BoxSelect && self.select_kind == SelectKind::Box3d {
                self.recompute_box_selection();
            }
        }
        if let Some(id) = remove {
            self.remove_entry(id);
        }
        // --- info panel: clicked file, else the first entry ---
        if let Some(entry) = self
            .info_id
            .and_then(|id| self.scene.get(id))
            .or_else(|| self.scene.entries.first())
        {
            let cloud = &entry.cloud;
            let (min, max) = cloud.bbox();
            ui.label(format!("信息: {}", cloud.name));
            ui.label(format!(
                "格式 {} · {} 点 · 字段: XYZ{}{}",
                if cloud.format.is_empty() { "?" } else { &cloud.format },
                cloud.len(),
                if cloud.colors.is_some() { " + RGB" } else { "" },
                if cloud.intensity.is_some() {
                    " + intensity"
                } else {
                    ""
                }
            ));
            ui.label(format!(
                "尺寸: {:.2} x {:.2} x {:.2} m",
                max[0] - min[0],
                max[1] - min[1],
                max[2] - min[2]
            ));
            ui.label(format!(
                "质心: ({:.2}, {:.2}, {:.2})",
                entry.centroid[0], entry.centroid[1], entry.centroid[2]
            ));
            if cloud.origin_offset != [0.0; 3] {
                ui.label(format!(
                    "坐标已平移显示，原始偏移: ({:.1}, {:.1}, {:.1})，导出时自动还原",
                    cloud.origin_offset[0], cloud.origin_offset[1], cloud.origin_offset[2]
                ));
            }
        }
        ui.label(format!(
            "可见点数: {}",
            self.scene.visible_point_count()
        ));
        if let Some((min, max)) = self.scene.visible_bbox() {
            ui.label(format!(
                "包围盒: X[{:.2}, {:.2}] Y[{:.2}, {:.2}] Z[{:.2}, {:.2}]",
                min[0], max[0], min[1], max[1], min[2], max[2]
            ));
            ui.label(format!(
                "尺寸: {:.2} x {:.2} x {:.2} m",
                max[0] - min[0],
                max[1] - min[1],
                max[2] - min[2]
            ));
        }
        ui.separator();

        // Mode switching lives in the top-left floating bar (v5).

        // --- color / point size (persisted as defaults) ---
        ui.label("颜色");
        let mut mode_changed = false;
        ui.horizontal_wrapped(|ui| {
            for (m, label) in [
                (ColorMode::Height, "高度"),
                (ColorMode::Rgb, "原始RGB"),
                (ColorMode::Intensity, "强度"),
                (ColorMode::Solid, "纯色"),
            ] {
                if ui.selectable_value(&mut self.color_mode, m, label).changed() {
                    mode_changed = true;
                }
            }
        });
        if mode_changed {
            self.refresh_all_colors();
            self.mark_settings_dirty();
        }
        if ui
            .add(egui::Slider::new(&mut self.point_size, 1.0..=10.0).text("点大小(px)"))
            .changed()
        {
            self.mark_settings_dirty();
        }
        ui.separator();

        // --- 3D box controls ---
        if self.mode == Mode::BoxSelect && self.select_kind == SelectKind::Box3d {
            self.box_controls(ui);
            ui.separator();
        }

        // --- selection ---
        ui.label(format!("选中点数: {}", self.selection.len()));
        ui.horizontal(|ui| {
            ui.label("导出到:");
            ui.text_edit_singleline(&mut self.export_path);
        });
        ui.horizontal(|ui| {
            if ui.button("导出选中点 XYZ").clicked() {
                self.export_selection();
            }
            if ui.button("导出选中点 PCD").clicked() {
                self.export_selection_pcd();
            }
            if ui.button("清除选择").clicked() {
                self.selection.clear();
                self.refresh_all_colors();
            }
        });
        ui.separator();

        // --- measure ---
        ui.label(format!("测距点数: {}", self.measure_points.len()));
        if self.measure_points.len() >= 2 {
            let (segs, total) = polyline_lengths(&self.measure_points);
            for (i, s) in segs.iter().enumerate() {
                let a = self.measure_points[i];
                let b = self.measure_points[i + 1];
                ui.label(format!(
                    "段{}: {:.3} m  (dx {:.3}, dy {:.3}, dz {:.3})",
                    i + 1,
                    s,
                    b[0] - a[0],
                    b[1] - a[1],
                    b[2] - a[2]
                ));
            }
            if segs.len() > 1 {
                ui.label(format!("总长: {total:.3} m"));
            }
            if self.measure_points.len() == 2 {
                ui.label(format!(
                    "两点距离: {:.3} m",
                    dist(self.measure_points[0], self.measure_points[1])
                ));
            }
        }
        if ui.button("清除测距").clicked() {
            self.measure_points.clear();
        }
        ui.separator();

        // --- settings (persisted; see settings.rs) ---
        egui::CollapsingHeader::new("设置")
            .default_open(false)
            .show(ui, |ui| {
                let mut changed = false;
                changed |= ui
                    .checkbox(
                        &mut self.settings.hide_side_panel_default,
                        "启动时默认隐藏信息栏",
                    )
                    .changed();
                changed |= ui
                    .checkbox(
                        &mut self.settings.auto_frame_on_open,
                        "打开文件后自动适配视角",
                    )
                    .changed();
                ui.horizontal(|ui| {
                    ui.label("坐标轴位置:");
                    if ui
                        .selectable_value(
                            &mut self.axes_origin,
                            AxesOrigin::WorldOrigin,
                            "原点",
                        )
                        .changed()
                    {
                        changed = true;
                    }
                    if ui
                        .selectable_value(
                            &mut self.axes_origin,
                            AxesOrigin::BboxCenter,
                            "包围盒中心",
                        )
                        .changed()
                    {
                        changed = true;
                    }
                });
                ui.label("X 红 / Y 绿 / Z 蓝，实线箭头为正方向，虚线为负方向");
                ui.label("点大小、颜色、坐标轴开关改动后自动保存为默认");
                if let Some(path) = settings::settings_path() {
                    ui.small(format!("配置文件: {}", path.display()));
                }
                if !self.settings_status.is_empty() {
                    ui.small(&self.settings_status);
                }
                if changed {
                    self.mark_settings_dirty();
                }
            });
        ui.separator();
        ui.label(
            "操作:\n· 左上角悬浮条切模式（或按 1/2/3）: 浏览 / 框选 / 测距\n· 左下角: 重置视角、顶视/前视/侧视（或按 4/5/6）、坐标轴开关\n· 左键拖: 旋转\n· 右键/中键拖: 平移\n· 滚轮: 缩放视角\n· 三维框选: 拖盒子六个面上的小球直接调整长/宽/高（只动该面）; Shift+左键拖移动盒子; Ctrl+滚轮缩放盒子; 方向键/PgUp/PgDn 微调; 侧栏可删除盒内点/只保留盒内点（Ctrl+Z 撤销）、导出选中点 XYZ/PCD\n· 矩形框选: 左键拖矩形\n· 测距: 左键点选, 右键单击清除，底部中间显示总长\n· 拖多个文件到窗口追加打开（pcd/ply/xyz/las/laz），勾选控制显示/重叠，点文件名看信息\n· 信息栏右边缘中间的箭头（或按 H）: 隐藏/恢复左侧信息栏",
        );
        if !self.status.is_empty() {
            ui.separator();
            ui.label(&self.status);
        }
    }

    fn box_controls(&mut self, ui: &mut egui::Ui) {
        ui.label("三维框选盒子（橙色线框）");
        let (bmin, bmax) = self
            .scene
            .visible_bbox()
            .unwrap_or(([-5.0; 3], [5.0; 3]));
        let Some(mut b) = self.box3 else {
            if ui.button("生成盒子").clicked() {
                self.ensure_box();
            }
            return;
        };
        let mut changed = false;
        let names = ["X", "Y", "Z"];
        for axis in 0..3 {
            let span = (bmax[axis] - bmin[axis]).max(0.1);
            ui.horizontal(|ui| {
                ui.label(format!("中心{}", names[axis]));
                changed |= ui
                    .add(
                        egui::DragValue::new(&mut b.center[axis])
                            .speed(span / 200.0)
                            .range((bmin[axis] - span)..=(bmax[axis] + span))
                            .suffix(" m")
                            .max_decimals(3),
                    )
                    .changed();
                changed |= ui
                    .add(
                        egui::Slider::new(
                            &mut b.center[axis],
                            (bmin[axis] - span * 0.5)..=(bmax[axis] + span * 0.5),
                        )
                        .show_value(false),
                    )
                    .changed();
            });
        }
        for axis in 0..3 {
            let span = (bmax[axis] - bmin[axis]).max(0.1);
            ui.horizontal(|ui| {
                ui.label(format!("尺寸{}", names[axis]));
                changed |= ui
                    .add(
                        egui::DragValue::new(&mut b.size[axis])
                            .speed(span / 200.0)
                            .range(0.001..=(span * 2.0))
                            .suffix(" m")
                            .max_decimals(3),
                    )
                    .changed();
                changed |= ui
                    .add(
                        egui::Slider::new(&mut b.size[axis], 0.001..=span).show_value(false),
                    )
                    .changed();
            });
        }
        let (min, max) = (b.min(), b.max());
        ui.label(format!(
            "盒子范围: X[{:.2}, {:.2}] Y[{:.2}, {:.2}] Z[{:.2}, {:.2}]",
            min[0], max[0], min[1], max[1], min[2], max[2]
        ));
        ui.horizontal_wrapped(|ui| {
            if ui.button("盒子重置到中心").clicked() {
                b = Box3::default_for_bbox(bmin, bmax);
                changed = true;
            }
            if ui.button("盒子适配选中点").clicked() {
                if let Some((smin, smax)) = self.selection_bbox() {
                    b = Box3::from_bbox(smin, smax);
                    changed = true;
                } else {
                    self.status = "没有选中点，无法适配".to_owned();
                }
            }
            if ui.button("盒子=整个包围盒").clicked() {
                b = Box3::from_bbox(bmin, bmax);
                changed = true;
            }
        });
        // Crop operations act on every visible file (in memory only).
        ui.horizontal_wrapped(|ui| {
            if ui.button("删除盒内点").clicked() {
                self.crop(false);
            }
            if ui.button("只保留盒内点").clicked() {
                self.crop(true);
            }
            if ui
                .add_enabled(self.undo_crop.is_some(), egui::Button::new("撤销裁剪"))
                .clicked()
            {
                self.undo_last_crop();
            }
        });
        if changed {
            self.box3 = Some(b);
            self.recompute_box_selection();
        }
    }

    fn selection_bbox(&self) -> Option<([f32; 3], [f32; 3])> {
        let mut min = [f32::INFINITY; 3];
        let mut max = [f32::NEG_INFINITY; 3];
        let mut any = false;
        for (fid, idx) in &self.selection {
            if let Some(p) = self
                .scene
                .get(*fid)
                .and_then(|e| e.cloud.positions.get(*idx))
            {
                for i in 0..3 {
                    min[i] = min[i].min(p[i]);
                    max[i] = max[i].max(p[i]);
                }
                any = true;
            }
        }
        any.then_some((min, max))
    }

    fn viewport(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        let (rect, response) =
            ui.allocate_exact_size(ui.available_size(), egui::Sense::click_and_drag());
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 0.0, egui::Color32::from_rgb(18, 20, 24));

        let rect_min = (rect.min.x, rect.min.y);
        let rect_size = (rect.width(), rect.height());
        let aspect = rect_size.0 / rect_size.1.max(1.0);
        let mvp = self.camera.view_proj(aspect);
        let modifiers = ctx.input(|i| i.modifiers);
        let show_box =
            self.mode == Mode::BoxSelect && self.select_kind == SelectKind::Box3d;

        // --- face-handle hover (3D box mode only) ---
        let mut hover_handle: Option<usize> = None;
        if show_box {
            if let (Some(b), Some(pointer)) = (self.box3, response.hover_pos()) {
                let screen: Vec<(f32, f32)> = box_handles(&b)
                    .iter()
                    .map(|h| {
                        self.camera
                            .project(h.tip, rect_min, rect_size)
                            .map(|(x, y, _)| (x, y))
                            .unwrap_or((f32::NAN, f32::NAN))
                    })
                    .collect();
                hover_handle = pick_handle(&screen, (pointer.x, pointer.y), 16.0);
            }
        }
        if self.drag_handle.is_some() {
            ctx.set_cursor_icon(egui::CursorIcon::Grabbing);
        } else if hover_handle.is_some() {
            ctx.set_cursor_icon(egui::CursorIcon::Grab);
        }
        // Grab a handle on press (before egui's drag threshold moves the
        // pointer off the ball); release ends the drag.
        if show_box
            && !modifiers.shift
            && ctx.input(|i| i.pointer.primary_pressed())
        {
            if let Some(h) = hover_handle {
                self.drag_handle = Some(h);
            }
        }
        if ctx.input(|i| i.pointer.primary_released()) {
            self.drag_handle = None;
        }

        // --- interaction ---
        if response.hovered() {
            // egui turns Ctrl/Cmd+wheel into zoom_delta and zeroes
            // smooth_scroll_delta, so both must be read (v2 read only
            // the scroll delta and Ctrl+wheel did nothing).
            let (scroll, zoom) =
                ctx.input(|i| (i.smooth_scroll_delta.y, i.zoom_delta()));
            let ctrl = modifiers.ctrl || modifiers.command;
            if show_box && self.box3.is_some() && (zoom != 1.0 || (ctrl && scroll != 0.0)) {
                let factor = wheel_box_factor(zoom, if ctrl { scroll } else { 0.0 });
                if factor != 1.0 {
                    if let Some(b) = &mut self.box3 {
                        b.scale(factor);
                    }
                    self.recompute_box_selection();
                }
            } else if scroll != 0.0 {
                self.camera.zoom(scroll);
            } else if zoom != 1.0 {
                // Ctrl+wheel / pinch outside box mode: zoom the camera.
                self.camera.zoom_factor(zoom);
            }
        }
        if response.dragged_by(egui::PointerButton::Secondary)
            || response.dragged_by(egui::PointerButton::Middle)
        {
            let d = response.drag_delta();
            self.camera.pan(d.x, d.y, rect.height());
        }
        match self.mode {
            Mode::Browse => {
                if response.dragged_by(egui::PointerButton::Primary) {
                    let d = response.drag_delta();
                    self.camera.rotate(d.x, d.y);
                }
            }
            Mode::BoxSelect => match self.select_kind {
                SelectKind::Box3d => {
                    if response.dragged_by(egui::PointerButton::Primary) {
                        let d = response.drag_delta();
                        if let Some(h) = self.drag_handle {
                            // Drag a face handle: mouse motion projected
                            // onto the face normal's screen direction,
                            // only that face moves.
                            if let Some(b) = self.box3 {
                                let handle = box_handles(&b)[h];
                                let mut unit = [0.0f32; 3];
                                unit[handle.axis] = handle.sign;
                                let p0 = self
                                    .camera
                                    .project(handle.face_center, rect_min, rect_size);
                                let p1 = self.camera.project(
                                    [
                                        handle.face_center[0] + unit[0],
                                        handle.face_center[1] + unit[1],
                                        handle.face_center[2] + unit[2],
                                    ],
                                    rect_min,
                                    rect_size,
                                );
                                if let (Some(p0), Some(p1)) = (p0, p1) {
                                    let delta = screen_drag_axis_delta(
                                        (d.x, d.y),
                                        (p1.0 - p0.0, p1.1 - p0.1),
                                        self.camera.world_per_px(rect.height()),
                                    );
                                    if delta != 0.0 {
                                        if let Some(b) = &mut self.box3 {
                                            b.drag_face(handle.axis, handle.sign, delta);
                                        }
                                        self.recompute_box_selection();
                                    }
                                }
                            }
                        } else if modifiers.shift {
                            // Move the box in the screen plane.
                            if let Some(b) = &mut self.box3 {
                                let (right, up) = self.camera.right_up();
                                let wpp = self.camera.world_per_px(rect.height());
                                let delta = (right * d.x - up * d.y) * wpp;
                                for i in 0..3 {
                                    b.center[i] += delta[i];
                                }
                                self.recompute_box_selection();
                            }
                        } else {
                            self.camera.rotate(d.x, d.y);
                        }
                    }
                    // Arrow keys / PgUp / PgDn nudge the box.
                    let step = self.scene.visible_frame().1.max(0.1) / 50.0;
                    let mut delta = [0.0f32; 3];
                    ctx.input(|i| {
                        if i.key_pressed(egui::Key::ArrowLeft) {
                            delta[0] -= step;
                        }
                        if i.key_pressed(egui::Key::ArrowRight) {
                            delta[0] += step;
                        }
                        if i.key_pressed(egui::Key::ArrowDown) {
                            delta[1] -= step;
                        }
                        if i.key_pressed(egui::Key::ArrowUp) {
                            delta[1] += step;
                        }
                        if i.key_pressed(egui::Key::PageDown) {
                            delta[2] -= step;
                        }
                        if i.key_pressed(egui::Key::PageUp) {
                            delta[2] += step;
                        }
                    });
                    if delta != [0.0; 3] {
                        if let Some(b) = &mut self.box3 {
                            for i in 0..3 {
                                b.center[i] += delta[i];
                            }
                            self.recompute_box_selection();
                        }
                    }
                }
                SelectKind::Rect => {
                    if response.drag_started_by(egui::PointerButton::Primary) {
                        if let Some(p) = response.interact_pointer_pos() {
                            self.select_drag = Some((p, p));
                        }
                    }
                    if response.dragged_by(egui::PointerButton::Primary) {
                        if let (Some((start, _)), Some(p)) =
                            (self.select_drag, response.interact_pointer_pos())
                        {
                            self.select_drag = Some((start, p));
                        }
                    }
                    if response.drag_stopped_by(egui::PointerButton::Primary) {
                        if let Some((a, b)) = self.select_drag.take() {
                            let mut sel = Vec::new();
                            for entry in self.scene.visible_entries() {
                                for idx in box_select(
                                    &entry.cloud.positions,
                                    &mvp,
                                    rect_min,
                                    rect_size,
                                    (a.x, a.y),
                                    (b.x, b.y),
                                ) {
                                    sel.push((entry.id, idx));
                                }
                            }
                            self.selection = sel;
                            self.status =
                                format!("矩形框选选中 {} 个点", self.selection.len());
                            self.refresh_all_colors();
                        }
                    }
                }
            },
            Mode::Measure => {
                if response.clicked_by(egui::PointerButton::Primary) {
                    if let Some(p) = response.interact_pointer_pos() {
                        match self.scene.pick(&mvp, rect_min, rect_size, (p.x, p.y), 12.0) {
                            Some((_, _, pos)) => self.measure_points.push(pos),
                            None => self.status = "附近没有点可吸附".to_owned(),
                        }
                    }
                }
                if response.clicked_by(egui::PointerButton::Secondary) {
                    self.measure_points.clear();
                }
                if response.dragged_by(egui::PointerButton::Primary) {
                    let d = response.drag_delta();
                    self.camera.rotate(d.x, d.y);
                }
            }
        }

        // --- wgpu point clouds (all files, visibility per file) ---
        let ppp = ctx.pixels_per_point();
        let uniforms = Uniforms {
            mvp: mvp.to_cols_array_2d(),
            point_size_px: self.point_size * ppp,
            _pad0: 0.0,
            viewport_px: [rect.width() * ppp, rect.height() * ppp],
            _pad1: [0.0; 4],
        };
        let mut clouds = Vec::new();
        for entry in &self.scene.entries {
            if let Some(g) = self.gpu.get_mut(&entry.id) {
                let positions = if g.pos_version != g.sent_pos {
                    g.sent_pos = g.pos_version;
                    Some((g.pos_version, g.positions.clone()))
                } else {
                    None
                };
                let colors = if g.col_version != g.sent_col {
                    g.sent_col = g.col_version;
                    Some((g.col_version, g.colors.clone()))
                } else {
                    None
                };
                clouds.push(CloudDraw {
                    id: entry.id,
                    visible: entry.visible,
                    positions,
                    colors,
                });
            }
        }
        painter.add(egui_wgpu::Callback::new_paint_callback(
            rect,
            PointCallback { clouds, uniforms },
        ));

        // --- overlay lines: axes + selection box + face handles ---
        let mut lines: Vec<LineVertex> = Vec::new();
        let mut tris: Vec<LineVertex> = Vec::new();
        if self.show_axes {
            lines.extend(axes_lines(self.axes_origin_pos(), self.axes_len()));
        }
        if show_box {
            if let Some(b) = self.box3 {
                lines.extend(box_lines(&b));
                tris.extend(box_faces(&b));
                let highlight = self.drag_handle.or(hover_handle);
                let (handle_lines, handle_tris) = box_handle_geometry(
                    &b,
                    Some(self.camera.eye().to_array()),
                    highlight,
                );
                lines.extend(handle_lines);
                tris.extend(handle_tris);
            }
        }
        if !lines.is_empty() || !tris.is_empty() {
            painter.add(egui_wgpu::Callback::new_paint_callback(
                rect,
                LineCallback {
                    mvp: mvp.to_cols_array_2d(),
                    lines: Arc::new(lines),
                    tris: Arc::new(tris),
                },
            ));
        }

        // --- screen-space overlays: labels, rect drag, measure marks ---
        if self.show_axes {
            for (pos, name, color) in axes_labels(self.axes_origin_pos(), self.axes_len()) {
                if let Some((x, y, _)) = self.camera.project(pos, rect_min, rect_size) {
                    let p = egui::pos2(x, y);
                    let col = egui::Color32::from_rgb(
                        (color[0] * 255.0) as u8,
                        (color[1] * 255.0) as u8,
                        (color[2] * 255.0) as u8,
                    );
                    painter.text(
                        p + egui::vec2(1.0, 1.0),
                        egui::Align2::CENTER_CENTER,
                        name,
                        egui::FontId::proportional(18.0),
                        egui::Color32::BLACK,
                    );
                    painter.text(
                        p,
                        egui::Align2::CENTER_CENTER,
                        name,
                        egui::FontId::proportional(18.0),
                        col,
                    );
                }
            }
        }
        if show_box {
            if let Some(b) = self.box3 {
                if let Some((x, y, _)) = self.camera.project(b.center, rect_min, rect_size) {
                    let p = egui::pos2(x, y);
                    let col = egui::Color32::from_rgb(255, 150, 40);
                    painter.line_segment(
                        [p + egui::vec2(-8.0, 0.0), p + egui::vec2(8.0, 0.0)],
                        egui::Stroke::new(1.5, col),
                    );
                    painter.line_segment(
                        [p + egui::vec2(0.0, -8.0), p + egui::vec2(0.0, 8.0)],
                        egui::Stroke::new(1.5, col),
                    );
                    painter.text(
                        p + egui::vec2(10.0, 10.0),
                        egui::Align2::LEFT_TOP,
                        format!(
                            "中心 ({:.2}, {:.2}, {:.2})  尺寸 {:.2}x{:.2}x{:.2} m  选中 {} 点",
                            b.center[0],
                            b.center[1],
                            b.center[2],
                            b.size[0],
                            b.size[1],
                            b.size[2],
                            self.selection.len()
                        ),
                        egui::FontId::proportional(14.0),
                        col,
                    );
                }
            }
        }
        if let Some((a, b)) = self.select_drag {
            let sel_rect = egui::Rect::from_two_pos(a, b);
            painter.rect_stroke(
                sel_rect,
                0.0,
                egui::Stroke::new(1.5, egui::Color32::from_rgb(255, 180, 60)),
                egui::StrokeKind::Inside,
            );
            painter.rect_filled(
                sel_rect,
                0.0,
                egui::Color32::from_rgba_unmultiplied(255, 180, 60, 28),
            );
        }
        let mut screen_pts: Vec<egui::Pos2> = Vec::new();
        for p in &self.measure_points {
            if let Some((x, y, _)) = self.camera.project(*p, rect_min, rect_size) {
                screen_pts.push(egui::pos2(x, y));
            }
        }
        for w in screen_pts.windows(2) {
            painter.line_segment(
                [w[0], w[1]],
                egui::Stroke::new(2.0, egui::Color32::from_rgb(255, 220, 80)),
            );
        }
        for (i, sp) in screen_pts.iter().enumerate() {
            painter.circle_filled(*sp, 5.0, egui::Color32::from_rgb(255, 220, 80));
            painter.circle_stroke(*sp, 5.0, egui::Stroke::new(1.5, egui::Color32::BLACK));
            painter.text(
                *sp + egui::vec2(8.0, -8.0),
                egui::Align2::LEFT_BOTTOM,
                format!("{}", i + 1),
                egui::FontId::proportional(14.0),
                egui::Color32::from_rgb(255, 220, 80),
            );
        }
        if screen_pts.len() >= 2 {
            let (_, total) = polyline_lengths(&self.measure_points);
            let mid = screen_pts[screen_pts.len() / 2];
            painter.text(
                mid + egui::vec2(10.0, 10.0),
                egui::Align2::LEFT_TOP,
                format!("{total:.3} m"),
                egui::FontId::proportional(16.0),
                egui::Color32::from_rgb(255, 220, 80),
            );
        }
        if self.scene.is_empty() {
            painter.text(
                rect.center(),
                egui::Align2::CENTER_CENTER,
                "拖入 pcd/ply/xyz/las/laz 文件开始",
                egui::FontId::proportional(22.0),
                egui::Color32::from_rgb(170, 178, 190),
            );
        }
    }
}

/// Small arrow tab centered at `center` that hides/shows the left info
/// panel. Points left (◀, click to hide) when the panel is shown and
/// right (▶, click to show) when hidden. Semi-transparent dark tab with
/// a light triangle, drawn manually so it does not depend on glyph
/// coverage. Returns true when clicked.
fn side_panel_tab(ctx: &egui::Context, center: egui::Pos2, panel_shown: bool) -> bool {
    let size = egui::vec2(16.0, 56.0);
    let mut clicked = false;
    egui::Area::new(egui::Id::unique("side_panel_tab"))
        .fixed_pos(center - size / 2.0)
        .order(egui::Order::Foreground)
        .interactable(true)
        .show(ctx, |ui| {
            let (rect, response) =
                ui.allocate_exact_size(size, egui::Sense::click());
            let hovered = response.hovered();
            let painter = ui.painter();
            let bg = if hovered {
                egui::Color32::from_rgba_unmultiplied(70, 78, 92, 235)
            } else {
                egui::Color32::from_rgba_unmultiplied(42, 47, 58, 200)
            };
            painter.rect_filled(rect, 4.0, bg);
            painter.rect_stroke(
                rect,
                4.0,
                egui::Stroke::new(1.0, egui::Color32::from_rgba_unmultiplied(150, 160, 175, 160)),
                egui::StrokeKind::Inside,
            );
            // Triangle pointing left when shown (hide), right when hidden.
            let c = rect.center();
            let (tip_x, base_x) = if panel_shown {
                (c.x - 3.5, c.x + 3.5)
            } else {
                (c.x + 3.5, c.x - 3.5)
            };
            let tri = vec![
                egui::pos2(tip_x, c.y),
                egui::pos2(base_x, c.y - 6.0),
                egui::pos2(base_x, c.y + 6.0),
            ];
            painter.add(egui::Shape::convex_polygon(
                tri,
                egui::Color32::from_rgb(225, 230, 238),
                egui::Stroke::NONE,
            ));
            if hovered {
                ctx.set_cursor_icon(egui::CursorIcon::PointingHand);
            }
            let response = response.on_hover_text(if panel_shown {
                "隐藏信息栏 (H)"
            } else {
                "显示信息栏 (H)"
            });
            clicked = response.clicked();
        });
    clicked
}

/// Load a system CJK font at runtime so the Chinese UI renders on both
/// Linux (Noto Sans/Serif CJK, WenQuanYi) and Windows (Microsoft YaHei,
/// SimHei). Falls back to egui's default font when none is found.
/// Override with the PCV_FONT environment variable.
fn install_cjk_font(ctx: &egui::Context) {
    let mut candidates: Vec<PathBuf> = Vec::new();
    if let Ok(p) = std::env::var("PCV_FONT") {
        candidates.push(PathBuf::from(p));
    }
    candidates.extend(
        [
            // Linux
            "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
            "/usr/share/fonts/opentype/noto/NotoSerifCJK-Regular.ttc",
            "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc",
            "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
            "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",
            // Windows
            r"C:\Windows\Fonts\msyh.ttc",
            r"C:\Windows\Fonts\msyh.ttf",
            r"C:\Windows\Fonts\simhei.ttf",
            r"C:\Windows\Fonts\simsun.ttc",
            // macOS
            "/System/Library/Fonts/PingFang.ttc",
        ]
        .iter()
        .map(PathBuf::from),
    );
    for path in candidates {
        if let Ok(bytes) = std::fs::read(&path) {
            let mut fonts = egui::FontDefinitions::default();
            fonts.font_data.insert(
                "cjk".to_owned(),
                egui::FontData::from_owned(bytes).into(),
            );
            for family in [egui::FontFamily::Proportional, egui::FontFamily::Monospace] {
                fonts
                    .families
                    .entry(family)
                    .or_default()
                    .insert(0, "cjk".to_owned());
            }
            ctx.set_fonts(fonts);
            return;
        }
    }
}

fn main() -> eframe::Result<()> {
    // `--demo` loads the built-in demo cloud; every other argument is a
    // file path. No arguments = empty scene.
    let mut demo = false;
    let mut initial: Vec<PathBuf> = Vec::new();
    for arg in std::env::args_os().skip(1) {
        if arg == "--demo" {
            demo = true;
        } else {
            initial.push(PathBuf::from(arg));
        }
    }
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1280.0, 800.0])
            .with_title("点云预览 Point Cloud Viewer")
            .with_icon(egui::IconData {
                rgba: include_bytes!("../assets/icon-64.rgba").to_vec(),
                width: 64,
                height: 64,
            }),
        renderer: eframe::Renderer::Wgpu,
        depth_buffer: 24,
        ..Default::default()
    };
    eframe::run_native(
        "pointcloud-viewer",
        options,
        Box::new(move |cc| Ok(Box::new(App::new(cc, initial, demo)))),
    )
}
