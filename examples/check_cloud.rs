//! Load a point cloud file and print statistics.
//! Usage: cargo run --release --example check_cloud -- <file>

use pointcloud_viewer::loader::load_file;
use std::path::PathBuf;

fn main() {
    let path = std::env::args_os()
        .nth(1)
        .map(PathBuf::from)
        .expect("usage: check_cloud <file.ply|file.pcd|file.xyz>");
    let t = std::time::Instant::now();
    match load_file(&path) {
        Ok(cloud) => {
            let (min, max) = cloud.bbox();
            println!("file: {}", cloud.name);
            println!("points: {}", cloud.len());
            println!(
                "bbox min: [{:.3}, {:.3}, {:.3}]  max: [{:.3}, {:.3}, {:.3}]",
                min[0], min[1], min[2], max[0], max[1], max[2]
            );
            println!(
                "size: {:.2} x {:.2} x {:.2} m",
                max[0] - min[0],
                max[1] - min[1],
                max[2] - min[2]
            );
            println!("has rgb: {}", cloud.colors.is_some());
            println!("has intensity: {}", cloud.intensity.is_some());
            if let Some(inten) = &cloud.intensity {
                let lo = inten.iter().cloned().fold(f32::INFINITY, f32::min);
                let hi = inten.iter().cloned().fold(f32::NEG_INFINITY, f32::max);
                println!("intensity range: [{lo:.3}, {hi:.3}]");
            }
            println!("load time: {:?}", t.elapsed());
        }
        Err(e) => {
            eprintln!("load failed: {e}");
            std::process::exit(1);
        }
    }
}
