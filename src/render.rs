//! wgpu rendering.
//!
//! Points: one instanced draw of screen-space quads per cloud file
//! (portable point size, unlike gl_PointSize which WebGPU lacks).
//! Positions and colors live in separate instance buffers so color-mode
//! changes and selection highlights only re-upload colors. Each file
//! keeps its own buffers, so toggling visibility is free.
//!
//! Overlay lines/triangles (axes, selection box): a simple pos+color
//! pipeline drawn after the points, depth-test off so axes and the box
//! stay readable through the cloud.

use crate::overlay::LineVertex;
use std::collections::HashMap;
use std::sync::Arc;

pub const DEPTH_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth24Plus;

const SHADER: &str = r#"
struct Uniforms {
    mvp: mat4x4<f32>,
    point_size_px: f32,
    viewport_px: vec2<f32>,
    _pad: f32,
};
@group(0) @binding(0) var<uniform> u: Uniforms;

struct VsOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) color: vec3<f32>,
};

@vertex
fn vs_main(
    @builtin(vertex_index) vi: u32,
    @location(0) pos: vec3<f32>,
    @location(1) color: vec3<f32>,
) -> VsOut {
    var corners = array<vec2<f32>, 6>(
        vec2<f32>(-0.5, -0.5), vec2<f32>(0.5, -0.5), vec2<f32>(0.5, 0.5),
        vec2<f32>(-0.5, -0.5), vec2<f32>(0.5, 0.5), vec2<f32>(-0.5, 0.5),
    );
    var out: VsOut;
    var clip = u.mvp * vec4<f32>(pos, 1.0);
    if (clip.w <= 0.0) {
        // Behind the camera: park the quad outside clip space.
        out.clip = vec4<f32>(2.0, 2.0, 2.0, 1.0);
        out.color = color;
        return out;
    }
    let offset = corners[vi % 6u] * u.point_size_px / u.viewport_px * 2.0;
    clip = vec4<f32>(clip.xy + offset * clip.w, clip.z, clip.w);
    out.clip = clip;
    out.color = color;
    return out;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    return vec4<f32>(in.color, 1.0);
}
"#;

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
pub struct Uniforms {
    pub mvp: [[f32; 4]; 4],
    pub point_size_px: f32,
    pub _pad0: f32,
    pub viewport_px: [f32; 2],
    pub _pad1: [f32; 4],
}

/// One cloud's upload state for a frame. Data is only attached on frames
/// where it changed (version differs from what the renderer last saw).
pub struct CloudUpload<'a> {
    pub id: u64,
    pub visible: bool,
    pub positions: Option<(u64, &'a [[f32; 3]])>,
    pub colors: Option<(u64, &'a [[f32; 3]])>,
}

struct EntryBuffers {
    position_buffer: Option<wgpu::Buffer>,
    color_buffer: Option<wgpu::Buffer>,
    capacity: usize,
    point_count: u32,
    positions_version: u64,
    colors_version: u64,
    visible: bool,
}

impl EntryBuffers {
    fn new() -> Self {
        Self {
            position_buffer: None,
            color_buffer: None,
            capacity: 0,
            point_count: 0,
            positions_version: 0,
            colors_version: 0,
            visible: true,
        }
    }

    fn ensure_capacity(&mut self, device: &wgpu::Device, count: usize) {
        if count <= self.capacity && self.position_buffer.is_some() {
            return;
        }
        let cap = count.max(1024).next_power_of_two();
        let make = |label: &str| {
            device.create_buffer(&wgpu::BufferDescriptor {
                label: Some(label),
                size: (cap * 12) as u64,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            })
        };
        self.position_buffer = Some(make("point positions"));
        self.color_buffer = Some(make("point colors"));
        self.capacity = cap;
        // Force re-upload into the fresh buffers.
        self.positions_version = 0;
        self.colors_version = 0;
    }
}

pub struct PointRenderer {
    pipeline: wgpu::RenderPipeline,
    uniform_buffer: wgpu::Buffer,
    bind_group: wgpu::BindGroup,
    entries: HashMap<u64, EntryBuffers>,
}

impl PointRenderer {
    pub fn new(device: &wgpu::Device, target_format: wgpu::TextureFormat) -> Self {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("pointcloud shader"),
            source: wgpu::ShaderSource::Wgsl(SHADER.into()),
        });
        let uniform_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("pointcloud uniforms"),
            size: std::mem::size_of::<Uniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let bind_group_layout =
            device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
                label: Some("pointcloud bind group layout"),
                entries: &[wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                }],
            });
        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("pointcloud bind group"),
            layout: &bind_group_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: uniform_buffer.as_entire_binding(),
            }],
        });
        let pipeline_layout =
            device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                label: Some("pointcloud pipeline layout"),
                bind_group_layouts: &[Some(&bind_group_layout)],
                immediate_size: 0,
            });
        let pos_attrs = [wgpu::VertexAttribute {
            format: wgpu::VertexFormat::Float32x3,
            offset: 0,
            shader_location: 0,
        }];
        let col_attrs = [wgpu::VertexAttribute {
            format: wgpu::VertexFormat::Float32x3,
            offset: 0,
            shader_location: 1,
        }];
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("pointcloud pipeline"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_main"),
                compilation_options: Default::default(),
                buffers: &[
                    Some(wgpu::VertexBufferLayout {
                        array_stride: 12,
                        step_mode: wgpu::VertexStepMode::Instance,
                        attributes: &pos_attrs,
                    }),
                    Some(wgpu::VertexBufferLayout {
                        array_stride: 12,
                        step_mode: wgpu::VertexStepMode::Instance,
                        attributes: &col_attrs,
                    }),
                ],
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_main"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: target_format,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH_FORMAT,
                depth_write_enabled: Some(true),
                depth_compare: Some(wgpu::CompareFunction::Less),
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: wgpu::MultisampleState::default(),
            multiview_mask: None,
            cache: None,
        });
        Self {
            pipeline,
            uniform_buffer,
            bind_group,
            entries: HashMap::new(),
        }
    }

    /// Sync per-cloud buffers with the scene; upload changed data only.
    /// Entries absent from `clouds` are dropped (file removed).
    pub fn prepare(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        clouds: &[CloudUpload<'_>],
        uniforms: &Uniforms,
    ) {
        self.entries.retain(|id, _| clouds.iter().any(|c| c.id == *id));
        for cloud in clouds {
            let entry = self.entries.entry(cloud.id).or_insert_with(EntryBuffers::new);
            entry.visible = cloud.visible;
            if let Some((version, data)) = cloud.positions {
                if version != entry.positions_version {
                    entry.ensure_capacity(device, data.len());
                    if let Some(buf) = &entry.position_buffer {
                        queue.write_buffer(buf, 0, bytemuck::cast_slice(data));
                    }
                    entry.point_count = data.len() as u32;
                    entry.positions_version = version;
                }
            }
            if let Some((version, data)) = cloud.colors {
                if version != entry.colors_version {
                    entry.ensure_capacity(device, data.len());
                    if let Some(buf) = &entry.color_buffer {
                        queue.write_buffer(buf, 0, bytemuck::cast_slice(data));
                    }
                    entry.colors_version = version;
                }
            }
        }
        queue.write_buffer(&self.uniform_buffer, 0, bytemuck::bytes_of(uniforms));
    }

    pub fn draw(&self, pass: &mut wgpu::RenderPass<'_>) {
        // Deterministic order (by id) so overlapping display is stable.
        let mut ids: Vec<u64> = self.entries.keys().copied().collect();
        ids.sort_unstable();
        let mut bound = false;
        for id in ids {
            let entry = &self.entries[&id];
            if !entry.visible || entry.point_count == 0 {
                continue;
            }
            if let (Some(pos), Some(col)) = (&entry.position_buffer, &entry.color_buffer) {
                if !bound {
                    pass.set_pipeline(&self.pipeline);
                    pass.set_bind_group(0, &self.bind_group, &[]);
                    bound = true;
                }
                pass.set_vertex_buffer(0, pos.slice(..));
                pass.set_vertex_buffer(1, col.slice(..));
                pass.draw(0..6, 0..entry.point_count);
            }
        }
    }
}

/// egui paint callback carrying one frame's worth of point-cloud inputs.
pub struct PointCallback {
    pub clouds: Vec<CloudDraw>,
    pub uniforms: Uniforms,
}

pub struct CloudDraw {
    pub id: u64,
    pub visible: bool,
    pub positions: Option<(u64, Arc<Vec<[f32; 3]>>)>,
    pub colors: Option<(u64, Arc<Vec<[f32; 3]>>)>,
}

impl egui_wgpu::CallbackTrait for PointCallback {
    fn prepare(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        _screen_descriptor: &egui_wgpu::ScreenDescriptor,
        _egui_encoder: &mut wgpu::CommandEncoder,
        callback_resources: &mut egui_wgpu::CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        if let Some(renderer) = callback_resources.get_mut::<PointRenderer>() {
            let uploads: Vec<CloudUpload<'_>> = self
                .clouds
                .iter()
                .map(|c| CloudUpload {
                    id: c.id,
                    visible: c.visible,
                    positions: c.positions.as_ref().map(|(v, d)| (*v, d.as_slice())),
                    colors: c.colors.as_ref().map(|(v, d)| (*v, d.as_slice())),
                })
                .collect();
            renderer.prepare(device, queue, &uploads, &self.uniforms);
        }
        Vec::new()
    }

    fn paint(
        &self,
        _info: egui::PaintCallbackInfo,
        render_pass: &mut wgpu::RenderPass<'static>,
        callback_resources: &egui_wgpu::CallbackResources,
    ) {
        if let Some(renderer) = callback_resources.get::<PointRenderer>() {
            renderer.draw(render_pass);
        }
    }
}

// ---------------------------------------------------------------------------
// Overlay lines / translucent triangles (axes, selection box)
// ---------------------------------------------------------------------------

const LINE_SHADER: &str = r#"
struct Uniforms {
    mvp: mat4x4<f32>,
};
@group(0) @binding(0) var<uniform> u: Uniforms;

struct VsOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) color: vec4<f32>,
};

@vertex
fn vs_main(@location(0) pos: vec3<f32>, @location(1) color: vec4<f32>) -> VsOut {
    var out: VsOut;
    out.clip = u.mvp * vec4<f32>(pos, 1.0);
    out.color = color;
    return out;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    return in.color;
}
"#;

pub struct LineRenderer {
    line_pipeline: wgpu::RenderPipeline,
    tri_pipeline: wgpu::RenderPipeline,
    uniform_buffer: wgpu::Buffer,
    bind_group: wgpu::BindGroup,
    line_buffer: Option<wgpu::Buffer>,
    line_capacity: usize,
    pub line_count: u32,
    tri_buffer: Option<wgpu::Buffer>,
    tri_capacity: usize,
    pub tri_count: u32,
}

impl LineRenderer {
    pub fn new(device: &wgpu::Device, target_format: wgpu::TextureFormat) -> Self {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("overlay shader"),
            source: wgpu::ShaderSource::Wgsl(LINE_SHADER.into()),
        });
        let uniform_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("overlay uniforms"),
            size: 64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let bind_group_layout =
            device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
                label: Some("overlay bind group layout"),
                entries: &[wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                }],
            });
        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("overlay bind group"),
            layout: &bind_group_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: uniform_buffer.as_entire_binding(),
            }],
        });
        let pipeline_layout =
            device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                label: Some("overlay pipeline layout"),
                bind_group_layouts: &[Some(&bind_group_layout)],
                immediate_size: 0,
            });
        let attrs = [
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x3,
                offset: 0,
                shader_location: 0,
            },
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x4,
                offset: 12,
                shader_location: 1,
            },
        ];
        let make_pipeline = |label: &str, topology: wgpu::PrimitiveTopology| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&pipeline_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_main"),
                    compilation_options: Default::default(),
                    buffers: &[Some(wgpu::VertexBufferLayout {
                        array_stride: std::mem::size_of::<LineVertex>() as u64,
                        step_mode: wgpu::VertexStepMode::Vertex,
                        attributes: &attrs,
                    })],
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some("fs_main"),
                    compilation_options: Default::default(),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: target_format,
                        blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                }),
                primitive: wgpu::PrimitiveState {
                    topology,
                    ..Default::default()
                },
                // Overlay: always visible through the cloud, no depth write.
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: DEPTH_FORMAT,
                    depth_write_enabled: Some(false),
                    depth_compare: Some(wgpu::CompareFunction::Always),
                    stencil: Default::default(),
                    bias: Default::default(),
                }),
                multisample: wgpu::MultisampleState::default(),
                multiview_mask: None,
                cache: None,
            })
        };
        Self {
            line_pipeline: make_pipeline("overlay lines", wgpu::PrimitiveTopology::LineList),
            tri_pipeline: make_pipeline("overlay tris", wgpu::PrimitiveTopology::TriangleList),
            uniform_buffer,
            bind_group,
            line_buffer: None,
            line_capacity: 0,
            line_count: 0,
            tri_buffer: None,
            tri_capacity: 0,
            tri_count: 0,
        }
    }

    fn upload(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        buffer: &mut Option<wgpu::Buffer>,
        capacity: &mut usize,
        data: &[LineVertex],
        label: &str,
    ) -> u32 {
        if data.is_empty() {
            return 0;
        }
        if data.len() > *capacity || buffer.is_none() {
            let cap = data.len().max(256).next_power_of_two();
            *buffer = Some(device.create_buffer(&wgpu::BufferDescriptor {
                label: Some(label),
                size: (cap * std::mem::size_of::<LineVertex>()) as u64,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            }));
            *capacity = cap;
        }
        queue.write_buffer(buffer.as_ref().unwrap(), 0, bytemuck::cast_slice(data));
        data.len() as u32
    }

    /// Upload this frame's overlay geometry (small; re-uploaded each frame).
    pub fn prepare(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        mvp: &[[f32; 4]; 4],
        lines: &[LineVertex],
        tris: &[LineVertex],
    ) {
        queue.write_buffer(&self.uniform_buffer, 0, bytemuck::bytes_of(mvp));
        self.line_count = Self::upload(
            device,
            queue,
            &mut self.line_buffer,
            &mut self.line_capacity,
            lines,
            "overlay line vertices",
        );
        self.tri_count = Self::upload(
            device,
            queue,
            &mut self.tri_buffer,
            &mut self.tri_capacity,
            tris,
            "overlay tri vertices",
        );
    }

    pub fn draw(&self, pass: &mut wgpu::RenderPass<'_>) {
        if self.tri_count > 0 {
            if let Some(buf) = &self.tri_buffer {
                pass.set_pipeline(&self.tri_pipeline);
                pass.set_bind_group(0, &self.bind_group, &[]);
                pass.set_vertex_buffer(0, buf.slice(..));
                pass.draw(0..self.tri_count, 0..1);
            }
        }
        if self.line_count > 0 {
            if let Some(buf) = &self.line_buffer {
                pass.set_pipeline(&self.line_pipeline);
                pass.set_bind_group(0, &self.bind_group, &[]);
                pass.set_vertex_buffer(0, buf.slice(..));
                pass.draw(0..self.line_count, 0..1);
            }
        }
    }
}

/// egui paint callback for overlay geometry; add after the point callback.
pub struct LineCallback {
    pub mvp: [[f32; 4]; 4],
    pub lines: Arc<Vec<LineVertex>>,
    pub tris: Arc<Vec<LineVertex>>,
}

impl egui_wgpu::CallbackTrait for LineCallback {
    fn prepare(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        _screen_descriptor: &egui_wgpu::ScreenDescriptor,
        _egui_encoder: &mut wgpu::CommandEncoder,
        callback_resources: &mut egui_wgpu::CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        if let Some(renderer) = callback_resources.get_mut::<LineRenderer>() {
            renderer.prepare(device, queue, &self.mvp, &self.lines, &self.tris);
        }
        Vec::new()
    }

    fn paint(
        &self,
        _info: egui::PaintCallbackInfo,
        render_pass: &mut wgpu::RenderPass<'static>,
        callback_resources: &egui_wgpu::CallbackResources,
    ) {
        if let Some(renderer) = callback_resources.get::<LineRenderer>() {
            renderer.draw(render_pass);
        }
    }
}
