//! Point cloud file loading: PLY (ascii / binary), PCD (ascii / binary /
//! binary_compressed with LZF), XYZ/TXT, LAS/LAZ (via the pure-Rust
//! `las` crate). Also writes binary PCD for box-selection export.

use crate::cloud::PointCloud;
use std::path::Path;

pub fn load_file(path: &Path) -> Result<PointCloud, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("读取文件失败: {e}"))?;
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    let name = path
        .file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_else(|| "cloud".to_owned());
    let mut cloud = match ext.as_str() {
        "ply" => parse_ply(&bytes)?,
        "pcd" => parse_pcd(&bytes)?,
        "xyz" | "txt" | "csv" => parse_xyz(&bytes)?,
        "las" | "laz" => parse_las(&bytes)?,
        _ => {
            // Sniff by magic when the extension is unknown.
            if bytes.starts_with(b"ply") {
                parse_ply(&bytes)?
            } else if bytes.starts_with(b"# .PCD") || bytes.starts_with(b"VERSION") {
                parse_pcd(&bytes)?
            } else if bytes.starts_with(b"LASF") {
                parse_las(&bytes)?
            } else {
                return Err(format!(
                    "不支持的文件格式: .{ext}（支持 PLY / PCD / XYZ / TXT / LAS / LAZ）"
                ));
            }
        }
    };
    if cloud.format.is_empty() {
        cloud.format = ext.to_ascii_uppercase();
    }
    cloud.name = name;
    if cloud.is_empty() {
        return Err("文件中没有解析到点".to_owned());
    }
    Ok(cloud)
}

// ---------------------------------------------------------------------------
// XYZ / TXT: whitespace or comma separated columns.
// x y z [intensity]  or  x y z r g b  (r/g/b in 0..255 or 0..1)
// ---------------------------------------------------------------------------
pub fn parse_xyz(bytes: &[u8]) -> Result<PointCloud, String> {
    let text = String::from_utf8_lossy(bytes);
    let mut positions = Vec::new();
    let mut colors: Vec<[u8; 3]> = Vec::new();
    let mut intensity: Vec<f32> = Vec::new();
    let mut has_color = false;
    let mut has_intensity = false;
    for line in text.lines() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') || line.starts_with("//") {
            continue;
        }
        let vals: Vec<f32> = line
            .split(|c: char| c.is_whitespace() || c == ',' || c == ';')
            .filter(|s| !s.is_empty())
            .filter_map(|s| s.parse::<f32>().ok())
            .collect();
        if vals.len() < 3 {
            continue;
        }
        positions.push([vals[0], vals[1], vals[2]]);
        if vals.len() >= 6 {
            has_color = true;
            let conv = |v: f32| {
                if v <= 1.0 {
                    (v * 255.0).round().clamp(0.0, 255.0) as u8
                } else {
                    v.round().clamp(0.0, 255.0) as u8
                }
            };
            colors.push([conv(vals[3]), conv(vals[4]), conv(vals[5])]);
            intensity.push(0.0);
        } else if vals.len() == 4 {
            has_intensity = true;
            intensity.push(vals[3]);
            colors.push([0, 0, 0]);
        } else {
            colors.push([0, 0, 0]);
            intensity.push(0.0);
        }
    }
    Ok(PointCloud {
        positions,
        colors: if has_color { Some(colors) } else { None },
        intensity: if has_intensity { Some(intensity) } else { None },
        name: String::new(),
        format: String::new(),
        origin_offset: [0.0; 3],
    })
}

// ---------------------------------------------------------------------------
// PLY
// ---------------------------------------------------------------------------
#[derive(Clone, Copy, PartialEq)]
enum PlyType {
    I8,
    U8,
    I16,
    U16,
    I32,
    U32,
    F32,
    F64,
}

impl PlyType {
    fn parse(s: &str) -> Option<Self> {
        Some(match s {
            "char" | "int8" => Self::I8,
            "uchar" | "uint8" => Self::U8,
            "short" | "int16" => Self::I16,
            "ushort" | "uint16" => Self::U16,
            "int" | "int32" => Self::I32,
            "uint" | "uint32" => Self::U32,
            "float" | "float32" => Self::F32,
            "double" | "float64" => Self::F64,
            _ => return None,
        })
    }
    fn size(self) -> usize {
        match self {
            Self::I8 | Self::U8 => 1,
            Self::I16 | Self::U16 => 2,
            Self::I32 | Self::U32 | Self::F32 => 4,
            Self::F64 => 8,
        }
    }
    fn read(self, b: &[u8], big_endian: bool) -> f64 {
        macro_rules! rd {
            ($t:ty) => {{
                let mut a = [0u8; std::mem::size_of::<$t>()];
                let n = a.len();
                a.copy_from_slice(&b[..n]);
                if big_endian {
                    <$t>::from_be_bytes(a) as f64
                } else {
                    <$t>::from_le_bytes(a) as f64
                }
            }};
        }
        match self {
            Self::I8 => b[0] as i8 as f64,
            Self::U8 => b[0] as f64,
            Self::I16 => rd!(i16),
            Self::U16 => rd!(u16),
            Self::I32 => rd!(i32),
            Self::U32 => rd!(u32),
            Self::F32 => rd!(f32),
            Self::F64 => rd!(f64),
        }
    }
}

#[allow(dead_code)]
enum PlyProp {
    Scalar(PlyType, String),
    List(PlyType, PlyType, String),
}

struct PlyElement {
    name: String,
    count: usize,
    props: Vec<PlyProp>,
}

pub fn parse_ply(bytes: &[u8]) -> Result<PointCloud, String> {
    // Header is ascii, terminated by "end_header".
    let header_end = find_subslice(bytes, b"end_header")
        .ok_or("PLY: 找不到 end_header")?;
    let after = header_end + b"end_header".len();
    let body_start = bytes[after..]
        .iter()
        .position(|&c| c == b'\n')
        .map(|i| after + i + 1)
        .unwrap_or(bytes.len());
    let header = String::from_utf8_lossy(&bytes[..header_end]);
    let mut format = "";
    let mut elements: Vec<PlyElement> = Vec::new();
    for line in header.lines() {
        let parts: Vec<&str> = line.split_whitespace().collect();
        match parts.as_slice() {
            ["format", fmt, ..] => format = fmt,
            ["element", name, count] => elements.push(PlyElement {
                name: name.to_string(),
                count: count.parse().map_err(|_| "PLY: element count 解析失败")?,
                props: Vec::new(),
            }),
            ["property", "list", ct, it, name] => {
                if let Some(el) = elements.last_mut() {
                    el.props.push(PlyProp::List(
                        PlyType::parse(ct).ok_or("PLY: 未知 list count 类型")?,
                        PlyType::parse(it).ok_or("PLY: 未知 list item 类型")?,
                        name.to_string(),
                    ));
                }
            }
            ["property", ty, name] => {
                if let Some(el) = elements.last_mut() {
                    el.props.push(PlyProp::Scalar(
                        PlyType::parse(ty).ok_or("PLY: 未知 property 类型")?,
                        name.to_string(),
                    ));
                }
            }
            _ => {}
        }
    }
    let vertex = elements
        .iter()
        .find(|e| e.name == "vertex")
        .ok_or("PLY: 没有 vertex element")?;
    // Column indices of the fields we care about (scalar props only).
    let scalar_names: Vec<&str> = vertex
        .props
        .iter()
        .filter_map(|p| match p {
            PlyProp::Scalar(_, n) => Some(n.as_str()),
            _ => None,
        })
        .collect();
    let idx = |names: &[&str]| scalar_names.iter().position(|n| names.contains(n));
    let (ix, iy, iz) = (
        idx(&["x"]).ok_or("PLY: 缺少 x")?,
        idx(&["y"]).ok_or("PLY: 缺少 y")?,
        idx(&["z"]).ok_or("PLY: 缺少 z")?,
    );
    let ir = idx(&["red", "r"]);
    let ig = idx(&["green", "g"]);
    let ib = idx(&["blue", "b"]);
    let ii = idx(&["intensity", "scalar_intensity"]);
    let has_color = ir.is_some() && ig.is_some() && ib.is_some();

    let mut positions = Vec::with_capacity(vertex.count);
    let mut colors: Vec<[u8; 3]> = Vec::new();
    let mut intensity: Vec<f32> = Vec::new();
    let mut push = |row: &[f64]| {
        positions.push([row[ix] as f32, row[iy] as f32, row[iz] as f32]);
        if has_color {
            let conv = |v: f64| {
                if v <= 1.0 {
                    (v * 255.0).round().clamp(0.0, 255.0) as u8
                } else {
                    v.round().clamp(0.0, 255.0) as u8
                }
            };
            colors.push([conv(row[ir.unwrap()]), conv(row[ig.unwrap()]), conv(row[ib.unwrap()])]);
        }
        if let Some(i) = ii {
            intensity.push(row[i] as f32);
        }
    };

    match format {
        "ascii" => {
            let text = String::from_utf8_lossy(&bytes[body_start..]);
            let mut lines = text.lines();
            for el in &elements {
                for _ in 0..el.count {
                    let line = lines.next().unwrap_or("");
                    if el.name == "vertex" {
                        let vals: Vec<f64> = line
                            .split_whitespace()
                            .filter_map(|s| s.parse::<f64>().ok())
                            .collect();
                        if vals.len() >= scalar_names.len() {
                            push(&vals);
                        }
                    }
                }
            }
        }
        "binary_little_endian" | "binary_big_endian" => {
            let be = format == "binary_big_endian";
            let mut off = body_start;
            for el in &elements {
                for _ in 0..el.count {
                    let mut row: Vec<f64> = Vec::new();
                    for prop in &el.props {
                        match prop {
                            PlyProp::Scalar(ty, _) => {
                                let sz = ty.size();
                                if off + sz > bytes.len() {
                                    return Err("PLY: 二进制数据截断".into());
                                }
                                row.push(ty.read(&bytes[off..], be));
                                off += sz;
                            }
                            PlyProp::List(ct, it, _) => {
                                let csz = ct.size();
                                if off + csz > bytes.len() {
                                    return Err("PLY: 二进制数据截断".into());
                                }
                                let cnt = ct.read(&bytes[off..], be) as usize;
                                off += csz + cnt * it.size();
                                if off > bytes.len() {
                                    return Err("PLY: 二进制数据截断".into());
                                }
                            }
                        }
                    }
                    if el.name == "vertex" && row.len() >= scalar_names.len() {
                        push(&row);
                    }
                }
            }
        }
        other => return Err(format!("PLY: 不支持的 format {other}")),
    }

    Ok(PointCloud {
        positions,
        colors: if has_color { Some(colors) } else { None },
        intensity: if ii.is_some() { Some(intensity) } else { None },
        name: String::new(),
        format: String::new(),
        origin_offset: [0.0; 3],
    })
}

// ---------------------------------------------------------------------------
// PCD v0.7: ascii / binary / binary_compressed (LZF, column-major layout)
// ---------------------------------------------------------------------------
pub fn parse_pcd(bytes: &[u8]) -> Result<PointCloud, String> {
    // Header lines until the DATA line.
    let mut fields: Vec<String> = Vec::new();
    let mut sizes: Vec<usize> = Vec::new();
    let mut types: Vec<char> = Vec::new();
    let mut counts: Vec<usize> = Vec::new();
    let mut points = 0usize;
    let mut data_kind = String::new();
    let mut body_start = 0usize;
    let mut pos = 0usize;
    while pos < bytes.len() {
        let nl = bytes[pos..]
            .iter()
            .position(|&c| c == b'\n')
            .map(|i| pos + i)
            .unwrap_or(bytes.len());
        let line = String::from_utf8_lossy(&bytes[pos..nl]).trim().to_owned();
        pos = nl + 1;
        let parts: Vec<&str> = line.split_whitespace().collect();
        match parts.as_slice() {
            ["FIELDS", rest @ ..] => fields = rest.iter().map(|s| s.to_string()).collect(),
            ["SIZE", rest @ ..] => {
                sizes = rest.iter().filter_map(|s| s.parse().ok()).collect()
            }
            ["TYPE", rest @ ..] => {
                types = rest.iter().filter_map(|s| s.chars().next()).collect()
            }
            ["COUNT", rest @ ..] => {
                counts = rest.iter().filter_map(|s| s.parse().ok()).collect()
            }
            ["POINTS", n] => points = n.parse().unwrap_or(0),
            ["WIDTH", n] if points == 0 => points = n.parse().unwrap_or(0),
            ["DATA", kind] => {
                data_kind = kind.to_string();
                body_start = pos;
                break;
            }
            _ => {}
        }
    }
    if fields.is_empty() || data_kind.is_empty() {
        return Err("PCD: 头部不完整".into());
    }
    if counts.len() != fields.len() {
        counts = vec![1; fields.len()];
    }
    // Byte offset of each field within one point record (binary layout).
    let mut offsets = Vec::with_capacity(fields.len());
    let mut stride = 0usize;
    for i in 0..fields.len() {
        offsets.push(stride);
        stride += sizes.get(i).copied().unwrap_or(4) * counts[i];
    }
    let find = |name: &str| fields.iter().position(|f| f == name);
    let (fx, fy, fz) = (
        find("x").ok_or("PCD: 缺少 x")?,
        find("y").ok_or("PCD: 缺少 y")?,
        find("z").ok_or("PCD: 缺少 z")?,
    );
    let frgb = find("rgb").or_else(|| find("rgba"));
    let fint = find("intensity");

    let read_val = |buf: &[u8], field: usize| -> f64 {
        let size = sizes.get(field).copied().unwrap_or(4);
        let ty = types.get(field).copied().unwrap_or('F');
        match (ty, size) {
            ('F', 4) => f32::from_le_bytes(buf[..4].try_into().unwrap()) as f64,
            ('F', 8) => f64::from_le_bytes(buf[..8].try_into().unwrap()),
            ('I', 1) => buf[0] as i8 as f64,
            ('I', 2) => i16::from_le_bytes(buf[..2].try_into().unwrap()) as f64,
            ('I', 4) => i32::from_le_bytes(buf[..4].try_into().unwrap()) as f64,
            ('I', 8) => i64::from_le_bytes(buf[..8].try_into().unwrap()) as f64,
            ('U', 1) => buf[0] as f64,
            ('U', 2) => u16::from_le_bytes(buf[..2].try_into().unwrap()) as f64,
            ('U', 4) => u32::from_le_bytes(buf[..4].try_into().unwrap()) as f64,
            ('U', 8) => u64::from_le_bytes(buf[..8].try_into().unwrap()) as f64,
            _ => 0.0,
        }
    };
    let unpack_rgb = |bits: u32| -> [u8; 3] {
        [
            ((bits >> 16) & 0xff) as u8,
            ((bits >> 8) & 0xff) as u8,
            (bits & 0xff) as u8,
        ]
    };

    let mut positions = Vec::with_capacity(points);
    let mut colors: Vec<[u8; 3]> = Vec::new();
    let mut intensity: Vec<f32> = Vec::new();

    match data_kind.as_str() {
        "ascii" => {
            let text = String::from_utf8_lossy(&bytes[body_start..]);
            // Column index accounting for COUNT > 1.
            let col = |field: usize| -> usize { counts[..field].iter().sum() };
            for line in text.lines() {
                let vals: Vec<f64> = line
                    .split_whitespace()
                    .filter_map(|s| s.parse::<f64>().ok())
                    .collect();
                if vals.len() <= col(fz) {
                    continue;
                }
                positions.push([
                    vals[col(fx)] as f32,
                    vals[col(fy)] as f32,
                    vals[col(fz)] as f32,
                ]);
                if let Some(f) = frgb {
                    colors.push(unpack_rgb(vals[col(f)] as f32 as u32));
                }
                if let Some(f) = fint {
                    intensity.push(vals[col(f)] as f32);
                }
            }
        }
        "binary" => {
            let body = &bytes[body_start..];
            let n = (body.len() / stride.max(1)).min(if points == 0 { usize::MAX } else { points });
            for i in 0..n {
                let rec = &body[i * stride..];
                positions.push([
                    read_val(&rec[offsets[fx]..], fx) as f32,
                    read_val(&rec[offsets[fy]..], fy) as f32,
                    read_val(&rec[offsets[fz]..], fz) as f32,
                ]);
                if let Some(f) = frgb {
                    let bits = u32::from_le_bytes(
                        rec[offsets[f]..offsets[f] + 4].try_into().unwrap(),
                    );
                    colors.push(unpack_rgb(bits));
                }
                if let Some(f) = fint {
                    intensity.push(read_val(&rec[offsets[f]..], f) as f32);
                }
            }
        }
        "binary_compressed" => {
            let body = &bytes[body_start..];
            if body.len() < 8 {
                return Err("PCD: binary_compressed 数据太短".into());
            }
            let compressed_size =
                u32::from_le_bytes(body[0..4].try_into().unwrap()) as usize;
            let uncompressed_size =
                u32::from_le_bytes(body[4..8].try_into().unwrap()) as usize;
            let comp = body
                .get(8..8 + compressed_size)
                .ok_or("PCD: binary_compressed 数据截断")?;
            let raw = lzf_decompress(comp, uncompressed_size)
                .ok_or("PCD: LZF 解压失败")?;
            // Column-major: all values of field 0, then field 1, ...
            let field_base = |field: usize| -> usize {
                (0..field)
                    .map(|i| sizes.get(i).copied().unwrap_or(4) * counts[i] * points)
                    .sum()
            };
            for i in 0..points {
                let get = |field: usize| -> f64 {
                    let size = sizes.get(field).copied().unwrap_or(4);
                    let at = field_base(field) + i * size * counts[field];
                    read_val(&raw[at..], field)
                };
                positions.push([get(fx) as f32, get(fy) as f32, get(fz) as f32]);
                if let Some(f) = frgb {
                    let size = sizes.get(f).copied().unwrap_or(4);
                    let at = field_base(f) + i * size * counts[f];
                    let bits = u32::from_le_bytes(raw[at..at + 4].try_into().unwrap());
                    colors.push(unpack_rgb(bits));
                }
                if let Some(f) = fint {
                    intensity.push(get(f) as f32);
                }
            }
        }
        other => return Err(format!("PCD: 不支持的 DATA 类型 {other}")),
    }

    Ok(PointCloud {
        positions,
        colors: if frgb.is_some() { Some(colors) } else { None },
        intensity: if fint.is_some() { Some(intensity) } else { None },
        name: String::new(),
        format: String::new(),
        origin_offset: [0.0; 3],
    })
}

/// LZF decompression (the format PCL uses for binary_compressed PCD).
/// Returns None on malformed input.
pub fn lzf_decompress(input: &[u8], expected_len: usize) -> Option<Vec<u8>> {
    let mut out: Vec<u8> = Vec::with_capacity(expected_len);
    let mut i = 0usize;
    while i < input.len() {
        let ctrl = input[i];
        i += 1;
        if ctrl < 32 {
            // Literal run of ctrl+1 bytes.
            let len = ctrl as usize + 1;
            if i + len > input.len() {
                return None;
            }
            out.extend_from_slice(&input[i..i + len]);
            i += len;
        } else {
            // Back-reference.
            let mut length = (ctrl >> 5) as usize;
            let mut offset = ((ctrl & 0x1f) as usize) << 8;
            if length == 7 {
                if i >= input.len() {
                    return None;
                }
                length += input[i] as usize;
                i += 1;
            }
            if i >= input.len() {
                return None;
            }
            offset += input[i] as usize;
            i += 1;
            length += 2;
            let start = out.len().checked_sub(offset + 1)?;
            for k in 0..length {
                let b = out[start + k];
                out.push(b);
            }
        }
    }
    if out.len() != expected_len {
        return None;
    }
    Some(out)
}

// ---------------------------------------------------------------------------
// LAS / LAZ via the `las` crate (LAZ decompression is the `laz` feature).
// Point x/y/z from the crate already include header scale + offset.
// Georeferenced files (UTM etc.) have coordinates around 1e5..1e6 m,
// where f32 spacing reaches centimeters-to-decimeters; those clouds are
// recentered on their bbox center and the subtracted offset is kept in
// `origin_offset` so exports can restore original coordinates.
// ---------------------------------------------------------------------------
pub fn parse_las(bytes: &[u8]) -> Result<PointCloud, String> {
    let mut reader = las::Reader::new(std::io::Cursor::new(bytes.to_vec()))
        .map_err(|e| format!("LAS: {e}"))?;
    let has_color = reader.header().point_format().has_color;
    let data = reader.read_all().map_err(|e| format!("LAS: {e}"))?;
    let mut raw: Vec<[f64; 3]> = Vec::new();
    let mut colors: Vec<[u8; 3]> = Vec::new();
    let mut intensity: Vec<f32> = Vec::new();
    for point in data.points() {
        let p = point.map_err(|e| format!("LAS: {e}"))?;
        raw.push([p.x, p.y, p.z]);
        intensity.push(p.intensity as f32);
        if has_color {
            let c = p.color.unwrap_or_default();
            // LAS color channels are 16-bit; keep the high byte.
            colors.push([(c.red >> 8) as u8, (c.green >> 8) as u8, (c.blue >> 8) as u8]);
        }
    }
    if raw.is_empty() {
        return Err("LAS: 文件中没有点".into());
    }
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for p in &raw {
        for i in 0..3 {
            min[i] = min[i].min(p[i]);
            max[i] = max[i].max(p[i]);
        }
    }
    let center = [
        (min[0] + max[0]) * 0.5,
        (min[1] + max[1]) * 0.5,
        (min[2] + max[2]) * 0.5,
    ];
    // Recenter only when coordinates are far from the origin (>10 km),
    // so ordinary local LAS files keep their exact coordinates.
    let offset = if center.iter().any(|v| v.abs() > 10_000.0) {
        center
    } else {
        [0.0; 3]
    };
    let positions = raw
        .iter()
        .map(|p| {
            [
                (p[0] - offset[0]) as f32,
                (p[1] - offset[1]) as f32,
                (p[2] - offset[2]) as f32,
            ]
        })
        .collect();
    Ok(PointCloud {
        positions,
        colors: if has_color { Some(colors) } else { None },
        intensity: Some(intensity),
        name: String::new(),
        format: String::new(), // filled from the extension by load_file
        origin_offset: offset,
    })
}

// ---------------------------------------------------------------------------
// Binary PCD writer (box-selection export). Positions are f64 so a
// recentered LAS cloud can be exported in original coordinates.
// ---------------------------------------------------------------------------
pub fn pcd_binary_bytes(
    positions: &[[f64; 3]],
    intensity: Option<&[f32]>,
    colors: Option<&[[u8; 3]]>,
) -> Vec<u8> {
    let n = positions.len();
    let mut fields = vec!["x", "y", "z"];
    if intensity.is_some() {
        fields.push("intensity");
    }
    if colors.is_some() {
        fields.push("rgb");
    }
    let nf = fields.len();
    let header = format!(
        "# .PCD v0.7 - Point Cloud Data file format\n\
         VERSION 0.7\n\
         FIELDS {}\n\
         SIZE {}\n\
         TYPE {}\n\
         COUNT {}\n\
         WIDTH {n}\n\
         HEIGHT 1\n\
         VIEWPOINT 0 0 0 1 0 0 0\n\
         POINTS {n}\n\
         DATA binary\n",
        fields.join(" "),
        vec!["4"; nf].join(" "),
        vec!["F"; nf].join(" "),
        vec!["1"; nf].join(" "),
    );
    let mut out = header.into_bytes();
    out.reserve(n * nf * 4);
    for i in 0..n {
        for v in positions[i] {
            out.extend_from_slice(&(v as f32).to_le_bytes());
        }
        if let Some(inten) = intensity {
            out.extend_from_slice(&inten[i].to_le_bytes());
        }
        if let Some(cols) = colors {
            let c = cols[i];
            let bits: u32 = ((c[0] as u32) << 16) | ((c[1] as u32) << 8) | c[2] as u32;
            out.extend_from_slice(&bits.to_le_bytes());
        }
    }
    out
}

fn find_subslice(haystack: &[u8], needle: &[u8]) -> Option<usize> {
    haystack
        .windows(needle.len())
        .position(|w| w == needle)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn xyz_basic_and_intensity_and_rgb() {
        let c = parse_xyz(b"1 2 3\n4 5 6 0.5\n# comment\n\n7,8,9\n").unwrap();
        assert_eq!(c.len(), 3);
        assert_eq!(c.positions[1], [4.0, 5.0, 6.0]);
        // Mixed column counts: intensity present on one row.
        assert!(c.intensity.is_some());

        let c = parse_xyz(b"0 0 0 255 0 128\n1 1 1 0 255 0\n").unwrap();
        assert_eq!(c.colors.unwrap()[0], [255, 0, 128]);
    }

    #[test]
    fn ply_ascii() {
        let data = b"ply\nformat ascii 1.0\nelement vertex 2\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n1 2 3 255 0 0\n4 5 6 0 255 0\n";
        let c = parse_ply(data).unwrap();
        assert_eq!(c.len(), 2);
        assert_eq!(c.positions[1], [4.0, 5.0, 6.0]);
        assert_eq!(c.colors.unwrap()[0], [255, 0, 0]);
    }

    #[test]
    fn ply_binary_le_with_face_element() {
        let mut data = Vec::new();
        data.extend_from_slice(b"ply\nformat binary_little_endian 1.0\nelement vertex 2\nproperty float x\nproperty float y\nproperty float z\nproperty float intensity\nelement face 1\nproperty list uchar int vertex_indices\nend_header\n");
        for (x, y, z, i) in [(1.0f32, 2.0, 3.0, 0.5f32), (-1.0, -2.0, -3.0, 0.9)] {
            for v in [x, y, z, i] {
                data.extend_from_slice(&v.to_le_bytes());
            }
        }
        data.push(3u8);
        for v in [0i32, 1, 0] {
            data.extend_from_slice(&v.to_le_bytes());
        }
        let c = parse_ply(&data).unwrap();
        assert_eq!(c.len(), 2);
        assert_eq!(c.positions[0], [1.0, 2.0, 3.0]);
        assert_eq!(c.intensity.unwrap()[1], 0.9);
    }

    #[test]
    fn pcd_ascii() {
        let data = b"# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA ascii\n1 2 3 0.5\n4 5 6 0.6\n";
        let c = parse_pcd(data).unwrap();
        assert_eq!(c.len(), 2);
        assert_eq!(c.positions[1], [4.0, 5.0, 6.0]);
        assert_eq!(c.intensity.unwrap()[0], 0.5);
    }

    #[test]
    fn pcd_binary_with_rgb() {
        let mut data = Vec::new();
        data.extend_from_slice(b"# .PCD v0.7\nVERSION 0.7\nFIELDS x y z rgb\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary\n");
        for v in [1.0f32, 2.0, 3.0] {
            data.extend_from_slice(&v.to_le_bytes());
        }
        let rgb_bits: u32 = (255 << 16) | (128 << 8) | 7;
        data.extend_from_slice(&rgb_bits.to_le_bytes());
        let c = parse_pcd(&data).unwrap();
        assert_eq!(c.positions[0], [1.0, 2.0, 3.0]);
        assert_eq!(c.colors.unwrap()[0], [255, 128, 7]);
    }

    #[test]
    fn lzf_roundtrip_literal_and_backref() {
        // Literal run "abcd", then back-reference: ctrl=0x20 (length code 1
        // -> copy 3), offset byte 3 -> start = 4 - (3+1) = 0 -> "abc".
        let comp = [3u8, b'a', b'b', b'c', b'd', 0x20, 3];
        let out = lzf_decompress(&comp, 7).unwrap();
        assert_eq!(out, b"abcdabc");
        assert!(lzf_decompress(&comp, 6).is_none());
        assert!(lzf_decompress(&[31, b'x'], 32).is_none());
    }

    #[test]
    fn pcd_binary_compressed_column_major() {
        // 2 points, fields x y z. Column-major raw: x0 x1 y0 y1 z0 z1.
        let mut raw = Vec::new();
        for v in [1.0f32, 4.0, 2.0, 5.0, 3.0, 6.0] {
            raw.extend_from_slice(&v.to_le_bytes());
        }
        // Encode as literal runs of <=32 bytes: 24 bytes fits one run.
        let mut comp = vec![(raw.len() - 1) as u8];
        comp.extend_from_slice(&raw);
        let mut data = Vec::new();
        data.extend_from_slice(b"# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA binary_compressed\n");
        data.extend_from_slice(&(comp.len() as u32).to_le_bytes());
        data.extend_from_slice(&(raw.len() as u32).to_le_bytes());
        data.extend_from_slice(&comp);
        let c = parse_pcd(&data).unwrap();
        assert_eq!(c.positions, vec![[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]);
    }

    fn write_test_las(points: &[(f64, f64, f64, u16)], with_color: bool) -> Vec<u8> {
        let mut builder = las::Builder::from(las::Version::new(1, 2));
        builder.point_format.has_color = with_color;
        // Millimeter scale so test coordinates round-trip exactly;
        // header offset near the first point, as real georeferenced
        // LAS files carry (raw i32 cannot hold 3e6 m at mm scale).
        let offsets = [points[0].0, points[0].1, points[0].2];
        for (t, off) in [
            (&mut builder.transforms.x, offsets[0]),
            (&mut builder.transforms.y, offsets[1]),
            (&mut builder.transforms.z, offsets[2]),
        ] {
            t.scale = 0.001;
            t.offset = off;
        }
        let header = builder.into_header().unwrap();
        let mut writer =
            las::Writer::new(std::io::Cursor::new(Vec::new()), header).unwrap();
        for &(x, y, z, inten) in points {
            let mut p = las::Point {
                x,
                y,
                z,
                intensity: inten,
                ..Default::default()
            };
            if with_color {
                p.color = Some(las::Color {
                    red: 0xFF00,
                    green: 0x8000,
                    blue: 0x0000,
                });
            }
            writer.write_point(p).unwrap();
        }
        writer.into_inner().unwrap().into_inner()
    }

    #[test]
    fn las_roundtrip_local_coords() {
        let bytes = write_test_las(
            &[(1.0, 2.0, 3.0, 100), (4.5, -2.0, 0.25, 200)],
            true,
        );
        let c = parse_las(&bytes).unwrap();
        assert_eq!(c.len(), 2);
        assert_eq!(c.positions[0], [1.0, 2.0, 3.0]);
        assert_eq!(c.positions[1], [4.5, -2.0, 0.25]);
        assert_eq!(c.intensity.unwrap(), vec![100.0, 200.0]);
        assert_eq!(c.colors.unwrap()[0], [255, 128, 0]);
        assert_eq!(c.origin_offset, [0.0; 3]);
    }

    #[test]
    fn las_georeferenced_is_recentered() {
        // UTM-like coordinates: must be recentered, offset remembered.
        let bytes = write_test_las(
            &[(500_000.0, 3_000_000.0, 10.0, 1), (500_010.0, 3_000_020.0, 12.0, 2)],
            false,
        );
        let c = parse_las(&bytes).unwrap();
        assert_eq!(c.origin_offset, [500_005.0, 3_000_010.0, 11.0]);
        assert_eq!(c.positions[0], [-5.0, -10.0, -1.0]);
        assert_eq!(c.positions[1], [5.0, 10.0, 1.0]);
        assert!(c.colors.is_none());
    }

    #[test]
    fn pcd_binary_write_read_roundtrip() {
        let pos = vec![[1.0, 2.0, 3.0], [-4.5, 5.25, 6.0]];
        let inten = vec![0.5f32, 0.9];
        let cols = vec![[255u8, 0, 128], [0, 255, 0]];
        let bytes = pcd_binary_bytes(&pos, Some(&inten), Some(&cols));
        let c = parse_pcd(&bytes).unwrap();
        assert_eq!(c.positions, vec![[1.0, 2.0, 3.0], [-4.5, 5.25, 6.0]]);
        assert_eq!(c.intensity.unwrap(), inten);
        assert_eq!(c.colors.unwrap(), cols);
        // XYZ-only variant.
        let bytes = pcd_binary_bytes(&pos, None, None);
        let c = parse_pcd(&bytes).unwrap();
        assert_eq!(c.len(), 2);
        assert!(c.intensity.is_none() && c.colors.is_none());
    }
}
