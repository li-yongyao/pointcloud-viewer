//! Persistent user settings (v5).
//!
//! Stored as a small TOML-style `key = value` file so no extra
//! dependency is needed and users can read/edit it by hand:
//! - Windows: `%APPDATA%\pointcloud-viewer\settings.toml`
//! - Linux:   `$XDG_CONFIG_HOME/pointcloud-viewer/settings.toml`
//!            (default `~/.config/pointcloud-viewer/settings.toml`)
//! - macOS:   `~/Library/Application Support/pointcloud-viewer/settings.toml`
//!
//! Parsing is tolerant: missing keys fall back to defaults, unknown
//! keys and malformed lines are ignored, a missing or unreadable file
//! yields the defaults. Nothing here can crash the app.

use crate::cloud::ColorMode;
use std::path::PathBuf;

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Settings {
    /// Start with the left info panel hidden.
    pub hide_side_panel_default: bool,
    /// Default point size in px (1..=10).
    pub point_size: f32,
    /// Default color mode.
    pub color_mode: ColorMode,
    /// Show the XYZ axes by default.
    pub show_axes: bool,
    /// Axes at the visible bbox center (true) or world origin (false).
    pub axes_at_center: bool,
    /// Frame the view automatically after opening files.
    pub auto_frame_on_open: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            hide_side_panel_default: false,
            point_size: 2.0,
            color_mode: ColorMode::Height,
            show_axes: true,
            axes_at_center: false,
            auto_frame_on_open: true,
        }
    }
}

impl Settings {
    /// Serialize to the on-disk text format (valid TOML subset).
    pub fn to_text(&self) -> String {
        format!(
            "# pointcloud-viewer settings\n\
             # Saved automatically; edit by hand if you like.\n\
             hide_side_panel_default = {}\n\
             point_size = {:.2}\n\
             color_mode = \"{}\"\n\
             show_axes = {}\n\
             axes_at_center = {}\n\
             auto_frame_on_open = {}\n",
            self.hide_side_panel_default,
            self.point_size,
            color_mode_name(self.color_mode),
            self.show_axes,
            self.axes_at_center,
            self.auto_frame_on_open,
        )
    }

    /// Parse the on-disk format. Tolerant by design: anything missing,
    /// unknown or malformed falls back to the default for that key.
    pub fn from_text(text: &str) -> Self {
        let mut s = Settings::default();
        for line in text.lines() {
            let line = line.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let Some((key, value)) = line.split_once('=') else {
                continue;
            };
            let key = key.trim();
            let value = value.trim().trim_matches('"').trim_matches('\'');
            match key {
                "hide_side_panel_default" => {
                    if let Some(v) = parse_bool(value) {
                        s.hide_side_panel_default = v;
                    }
                }
                "point_size" => {
                    if let Ok(v) = value.parse::<f32>() {
                        if v.is_finite() {
                            s.point_size = v.clamp(1.0, 10.0);
                        }
                    }
                }
                "color_mode" => {
                    if let Some(m) = parse_color_mode(value) {
                        s.color_mode = m;
                    }
                }
                "show_axes" => {
                    if let Some(v) = parse_bool(value) {
                        s.show_axes = v;
                    }
                }
                "axes_at_center" => {
                    if let Some(v) = parse_bool(value) {
                        s.axes_at_center = v;
                    }
                }
                "auto_frame_on_open" => {
                    if let Some(v) = parse_bool(value) {
                        s.auto_frame_on_open = v;
                    }
                }
                _ => {}
            }
        }
        s
    }
}

fn parse_bool(v: &str) -> Option<bool> {
    match v.to_ascii_lowercase().as_str() {
        "true" | "1" | "yes" | "on" => Some(true),
        "false" | "0" | "no" | "off" => Some(false),
        _ => None,
    }
}

pub fn color_mode_name(m: ColorMode) -> &'static str {
    match m {
        ColorMode::Height => "height",
        ColorMode::Rgb => "rgb",
        ColorMode::Intensity => "intensity",
        ColorMode::Solid => "solid",
    }
}

fn parse_color_mode(v: &str) -> Option<ColorMode> {
    match v.to_ascii_lowercase().as_str() {
        "height" => Some(ColorMode::Height),
        "rgb" => Some(ColorMode::Rgb),
        "intensity" => Some(ColorMode::Intensity),
        "solid" => Some(ColorMode::Solid),
        _ => None,
    }
}

/// Pure path logic (testable): given the OS name and the relevant
/// environment values, where does settings.toml live?
pub fn settings_path_for(
    os: &str,
    appdata: Option<&str>,
    xdg_config_home: Option<&str>,
    home: Option<&str>,
) -> Option<PathBuf> {
    let dir = match os {
        "windows" => PathBuf::from(appdata?).join("pointcloud-viewer"),
        "macos" => PathBuf::from(home?)
            .join("Library")
            .join("Application Support")
            .join("pointcloud-viewer"),
        _ => match xdg_config_home {
            Some(x) if !x.is_empty() => PathBuf::from(x).join("pointcloud-viewer"),
            _ => PathBuf::from(home?).join(".config").join("pointcloud-viewer"),
        },
    };
    Some(dir.join("settings.toml"))
}

/// The settings file path for this machine, if it can be determined.
pub fn settings_path() -> Option<PathBuf> {
    settings_path_for(
        std::env::consts::OS,
        std::env::var("APPDATA").ok().as_deref(),
        std::env::var("XDG_CONFIG_HOME").ok().as_deref(),
        std::env::var("HOME")
            .ok()
            .or_else(|| std::env::var("USERPROFILE").ok())
            .as_deref(),
    )
}

/// Load settings from disk; defaults on any problem.
pub fn load() -> Settings {
    match settings_path().and_then(|p| std::fs::read_to_string(p).ok()) {
        Some(text) => Settings::from_text(&text),
        None => Settings::default(),
    }
}

/// Save settings to disk, creating the config directory if needed.
/// Returns an error string for display; never panics.
pub fn save(settings: &Settings) -> Result<PathBuf, String> {
    let path = settings_path().ok_or_else(|| "无法确定配置目录".to_owned())?;
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir).map_err(|e| format!("创建配置目录失败: {e}"))?;
    }
    std::fs::write(&path, settings.to_text()).map_err(|e| format!("保存设置失败: {e}"))?;
    Ok(path)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip() {
        let s = Settings {
            hide_side_panel_default: true,
            point_size: 4.5,
            color_mode: ColorMode::Rgb,
            show_axes: false,
            axes_at_center: true,
            auto_frame_on_open: false,
        };
        assert_eq!(Settings::from_text(&s.to_text()), s);
        assert_eq!(
            Settings::from_text(&Settings::default().to_text()),
            Settings::default()
        );
    }

    #[test]
    fn missing_fields_use_defaults() {
        let s = Settings::from_text("point_size = 6\n");
        assert_eq!(s.point_size, 6.0);
        assert_eq!(s.color_mode, ColorMode::Height);
        assert!(s.show_axes);
        assert!(!s.hide_side_panel_default);
        assert_eq!(Settings::from_text(""), Settings::default());
    }

    #[test]
    fn corrupt_content_falls_back() {
        let s = Settings::from_text(
            "this is not toml\npoint_size = banana\ncolor_mode = \"plaid\"\n\
             show_axes = maybe\nunknown_key = 42\n= orphan\nshow_axes = false\n",
        );
        assert_eq!(s.point_size, Settings::default().point_size);
        assert_eq!(s.color_mode, ColorMode::Height);
        assert!(!s.show_axes); // the later valid line still applies
        assert_eq!(Settings::from_text("\u{0}\u{fffd}garbage"), Settings::default());
    }

    #[test]
    fn point_size_clamped() {
        assert_eq!(Settings::from_text("point_size = 99").point_size, 10.0);
        assert_eq!(Settings::from_text("point_size = 0").point_size, 1.0);
        assert_eq!(
            Settings::from_text("point_size = inf").point_size,
            Settings::default().point_size
        );
    }

    #[test]
    fn paths_per_os() {
        assert_eq!(
            settings_path_for("windows", Some(r"C:\Users\user\AppData\Roaming"), None, None),
            Some(
                PathBuf::from(r"C:\Users\user\AppData\Roaming")
                    .join("pointcloud-viewer")
                    .join("settings.toml")
            )
        );
        assert_eq!(
            settings_path_for("linux", None, None, Some("/home/user")),
            Some(PathBuf::from("/home/user/.config/pointcloud-viewer/settings.toml"))
        );
        assert_eq!(
            settings_path_for("linux", None, Some("/xdg"), Some("/home/user")),
            Some(PathBuf::from("/xdg/pointcloud-viewer/settings.toml"))
        );
        assert_eq!(settings_path_for("windows", None, None, None), None);
        assert_eq!(settings_path_for("linux", None, None, None), None);
    }
}
