//! Headless render to PNG (software adapter fallback), used to verify the
//! wgpu pipeline without a display. Renders multiple clouds overlapping,
//! XYZ axes, and the 3D selection box with its six face handles (stick +
//! ball) and highlighted points. (Axis letter labels and the empty-scene
//! prompt text are drawn by the egui painter in the real UI and are not
//! part of this wgpu-only render.)
//! Usage: cargo run --release --example offscreen -- [cloud-file ...] [out.png]
//! With no cloud files: demo cloud + a shifted copy as a second file
//! (explicitly constructed here; the app itself starts empty).
//! With `--empty`: empty scene, axes only (the v3 default startup).

use pointcloud_viewer::camera::OrbitCamera;
use pointcloud_viewer::cloud::{compute_colors_ranged, demo_cloud, ColorMode, PointCloud};
use pointcloud_viewer::loader::load_file;
use pointcloud_viewer::overlay::{axes_lines, box_faces, box_handle_geometry, box_lines};
use pointcloud_viewer::render::{CloudUpload, LineRenderer, PointRenderer, Uniforms, DEPTH_FORMAT};
use pointcloud_viewer::scene::CloudSet;
use pointcloud_viewer::selection::Box3;
use std::path::PathBuf;

const W: u32 = 1280;
const H: u32 = 800;

fn main() {
    let args: Vec<PathBuf> = std::env::args_os().skip(1).map(PathBuf::from).collect();
    let (files, out_path) = match args.split_last() {
        Some((last, rest)) if last.extension().map(|e| e == "png").unwrap_or(false) => {
            (rest.to_vec(), last.clone())
        }
        _ => (args, PathBuf::from("offscreen.png")),
    };

    let empty = files.iter().any(|f| f.as_os_str() == "--empty");
    let files: Vec<PathBuf> = files
        .into_iter()
        .filter(|f| f.as_os_str() != "--empty")
        .collect();

    let mut scene = CloudSet::new();
    if empty {
        // v3 default startup: no clouds, axes only.
    } else if files.is_empty() {
        let demo = demo_cloud();
        // Second "file": every 3rd demo point shifted +8 m in X, so the
        // overlap of two files is visible.
        let shifted = PointCloud {
            positions: demo
                .positions
                .iter()
                .step_by(3)
                .map(|p| [p[0] + 8.0, p[1], p[2] + 1.5])
                .collect(),
            colors: demo
                .colors
                .as_ref()
                .map(|c| c.iter().step_by(3).copied().collect()),
            intensity: None,
            name: "demo-shifted".to_owned(),
            format: "演示".to_owned(),
            origin_offset: [0.0; 3],
        };
        scene.add(demo);
        scene.add(shifted);
    } else {
        for f in &files {
            let cloud = load_file(f).expect("load cloud");
            println!("loaded {} points from {}", cloud.len(), cloud.name);
            scene.add(cloud);
        }
    }
    println!(
        "scene: {} files, {} visible points",
        scene.entries.len(),
        scene.visible_point_count()
    );

    // 3D selection box over the scene center; highlight inside points.
    // Empty scene: no box, just axes (fallback frame radius 10).
    let bbox = scene.visible_bbox();
    let bx = bbox.map(|(bmin, bmax)| Box3::default_for_bbox(bmin, bmax));
    let selection = bx.map(|b| scene.select_in_box(&b)).unwrap_or_default();
    if let Some(b) = bx {
        println!(
            "box center {:?} size {:?}: {} points selected",
            b.center,
            b.size,
            selection.len()
        );
    }

    let height_range = bbox.map(|(bmin, bmax)| (bmin[2], bmax[2]));
    let colors_per_entry: Vec<Vec<[f32; 3]>> = scene
        .entries
        .iter()
        .map(|e| {
            let mut mask = vec![false; e.cloud.len()];
            for (fid, idx) in &selection {
                if *fid == e.id {
                    mask[*idx] = true;
                }
            }
            compute_colors_ranged(&e.cloud, ColorMode::Height, Some(&mask), height_range)
        })
        .collect();

    pollster::block_on(async {
        let instance =
            wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle());
        let adapter = instance
            .request_adapter(&wgpu::RequestAdapterOptions {
                power_preference: wgpu::PowerPreference::LowPower,
                compatible_surface: None,
                force_fallback_adapter: true,
                apply_limit_buckets: false,
            })
            .await
            .expect("no wgpu adapter (even software fallback)");
        let info = adapter.get_info();
        println!("adapter: {} ({:?})", info.name, info.device_type);
        let (device, queue) = adapter
            .request_device(&wgpu::DeviceDescriptor {
                label: Some("offscreen device"),
                ..Default::default()
            })
            .await
            .expect("request_device failed");

        let format = wgpu::TextureFormat::Rgba8Unorm;
        let color_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("offscreen color"),
            size: wgpu::Extent3d {
                width: W,
                height: H,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        });
        let depth_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("offscreen depth"),
            size: wgpu::Extent3d {
                width: W,
                height: H,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: DEPTH_FORMAT,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        });

        let (center, radius) = scene.visible_frame();
        let mut camera = OrbitCamera::default();
        camera.frame(center, radius);
        let mvp = camera.view_proj(W as f32 / H as f32);

        let mut renderer = PointRenderer::new(&device, format);
        let uploads: Vec<CloudUpload<'_>> = scene
            .entries
            .iter()
            .zip(colors_per_entry.iter())
            .map(|(e, colors)| CloudUpload {
                id: e.id,
                visible: e.visible,
                positions: Some((1, &e.cloud.positions)),
                colors: Some((1, colors)),
            })
            .collect();
        renderer.prepare(
            &device,
            &queue,
            &uploads,
            &Uniforms {
                mvp: mvp.to_cols_array_2d(),
                point_size_px: 2.5,
                _pad0: 0.0,
                viewport_px: [W as f32, H as f32],
                _pad1: [0.0; 4],
            },
        );

        let mut lines = axes_lines([0.0; 3], radius * 0.9);
        let mut tris = Vec::new();
        if let Some(b) = bx {
            lines.extend(box_lines(&b));
            tris.extend(box_faces(&b));
            // Six face handles (stick + ball), +X highlighted as if hovered.
            let (handle_lines, handle_tris) =
                box_handle_geometry(&b, Some(camera.eye().to_array()), Some(0));
            lines.extend(handle_lines);
            tris.extend(handle_tris);
        }
        let mut line_renderer = LineRenderer::new(&device, format);
        line_renderer.prepare(&device, &queue, &mvp.to_cols_array_2d(), &lines, &tris);
        println!(
            "overlay: {} line vertices, {} tri vertices",
            line_renderer.line_count, line_renderer.tri_count
        );

        let mut encoder =
            device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: None });
        {
            let color_view = color_tex.create_view(&Default::default());
            let depth_view = depth_tex.create_view(&Default::default());
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("offscreen pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &color_view,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color {
                            r: 0.07,
                            g: 0.08,
                            b: 0.09,
                            a: 1.0,
                        }),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            renderer.draw(&mut pass);
            line_renderer.draw(&mut pass);
        }

        // Read back with 256-byte row alignment.
        let bytes_per_row = (W * 4).div_ceil(256) * 256;
        let readback = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("readback"),
            size: (bytes_per_row * H) as u64,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        encoder.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture: &color_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::TexelCopyBufferInfo {
                buffer: &readback,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(bytes_per_row),
                    rows_per_image: Some(H),
                },
            },
            wgpu::Extent3d {
                width: W,
                height: H,
                depth_or_array_layers: 1,
            },
        );
        queue.submit([encoder.finish()]);

        let slice = readback.slice(..);
        let (tx, rx) = std::sync::mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |r| {
            let _ = tx.send(r);
        });
        device.poll(wgpu::PollType::wait_indefinitely()).unwrap();
        rx.recv().unwrap().expect("map_async failed");
        let mapped = slice.get_mapped_range().expect("get_mapped_range failed");
        let mut pixels = Vec::with_capacity((W * H * 4) as usize);
        let mut non_bg = 0usize;
        let mut orange = 0usize; // selected points + box wireframe
        for row in 0..H {
            let start = (row * bytes_per_row) as usize;
            let line = &mapped[start..start + (W * 4) as usize];
            for px in line.chunks_exact(4) {
                if px[0] > 40 || px[1] > 40 || px[2] > 40 {
                    non_bg += 1;
                }
                if px[0] > 200 && (80..=170).contains(&px[1]) && px[2] < 80 {
                    orange += 1;
                }
            }
            pixels.extend_from_slice(line);
        }
        drop(mapped);
        readback.unmap();
        println!(
            "non-background pixels: {non_bg} / {} ({:.1}%), orange (selection+box): {orange}",
            W * H,
            non_bg as f64 / (W * H) as f64 * 100.0
        );

        let file = std::fs::File::create(&out_path).expect("create png");
        let mut enc = png::Encoder::new(std::io::BufWriter::new(file), W, H);
        enc.set_color(png::ColorType::Rgba);
        enc.set_depth(png::BitDepth::Eight);
        let mut writer = enc.write_header().expect("png header");
        writer.write_image_data(&pixels).expect("png data");
        writer.finish().expect("png finish");
        println!("wrote {}", out_path.display());
    });
}
