// Embed the application icon into the Windows exe (.rsrc ICON resource)
// so Explorer shows it for the exe and for files associated with it.
// Only active for Windows targets; Linux builds are unaffected.
//
// Toolchain handling:
// - MSVC target (e.g. GitHub windows-latest runner): use rc.exe from the
//   Windows SDK, producing icon.res which link.exe accepts directly.
// - GNU target (e.g. llvm-mingw cross-compile): use windres, producing a
//   COFF object.
// If no resource compiler is found (or it fails), the build continues
// without the embedded icon and prints a cargo warning instead of failing.
use std::path::PathBuf;
use std::process::Command;

fn works(cmd: &PathBuf, arg: &str) -> bool {
    Command::new(cmd)
        .arg(arg)
        .output()
        .map(|o| o.status.success())
        .unwrap_or(false)
}

/// Locate rc.exe: $RC, PATH, then the Windows Kits install dirs.
fn find_rc() -> Option<PathBuf> {
    let mut candidates: Vec<PathBuf> = Vec::new();
    if let Ok(rc) = std::env::var("RC") {
        candidates.push(PathBuf::from(rc));
    }
    candidates.push(PathBuf::from("rc.exe"));
    for base in [
        r"C:\Program Files (x86)\Windows Kits\10\bin",
        r"C:\Program Files\Windows Kits\10\bin",
    ] {
        if let Ok(entries) = std::fs::read_dir(base) {
            let mut versions: Vec<PathBuf> = entries
                .flatten()
                .map(|e| e.path().join("x64").join("rc.exe"))
                .filter(|p| p.exists())
                .collect();
            versions.sort();
            candidates.extend(versions.into_iter().rev());
        }
    }
    candidates.into_iter().find(|c| works(c, "/?"))
}

/// Locate windres: $WINDRES, a local llvm-mingw toolchain under
/// ~/workspace/tools (cross-compile setup), then PATH names.
/// llvm-mingw's windres is preferred: GNU windres needs a working C
/// preprocessor for the target and fails in some cross setups.
fn find_windres() -> Option<PathBuf> {
    let mut candidates: Vec<PathBuf> = Vec::new();
    if let Ok(w) = std::env::var("WINDRES") {
        candidates.push(PathBuf::from(w));
    }
    if let Ok(home) = std::env::var("HOME") {
        let tools = PathBuf::from(home).join("workspace/tools");
        if let Ok(entries) = std::fs::read_dir(&tools) {
            for e in entries.flatten() {
                candidates.push(e.path().join("bin/x86_64-w64-mingw32-windres"));
            }
        }
    }
    candidates.push(PathBuf::from("x86_64-w64-mingw32-windres"));
    candidates.push(PathBuf::from("windres"));
    candidates.into_iter().find(|c| works(c, "--version"))
}

fn main() {
    println!("cargo:rerun-if-changed=assets/icon.ico");
    println!("cargo:rerun-if-changed=assets/icon.rc");
    let target = std::env::var("TARGET").unwrap_or_default();
    if !target.contains("windows") {
        return;
    }
    let manifest = PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").unwrap());
    let out = PathBuf::from(std::env::var("OUT_DIR").unwrap());
    let rc_file = manifest.join("assets/icon.rc");
    let assets = manifest.join("assets");

    if target.contains("msvc") {
        match find_rc() {
            Some(rc) => {
                let res = out.join("icon.res");
                let status = Command::new(&rc)
                    .arg("/nologo")
                    .arg(format!("/fo{}", res.display()))
                    .arg(format!("/i{}", assets.display()))
                    .arg(&rc_file)
                    .status();
                match status {
                    Ok(s) if s.success() => {
                        println!("cargo:rustc-link-arg={}", res.display());
                    }
                    _ => println!(
                        "cargo:warning=rc.exe failed; building without embedded icon"
                    ),
                }
            }
            None => println!(
                "cargo:warning=rc.exe not found; building without embedded icon"
            ),
        }
        return;
    }

    // GNU / MinGW target: windres -> COFF object.
    match find_windres() {
        Some(windres) => {
            let obj = out.join("icon.o");
            let status = Command::new(&windres)
                .arg("-I")
                .arg(&assets)
                .arg(&rc_file)
                .arg("-O")
                .arg("coff")
                .arg("-o")
                .arg(&obj)
                .status();
            match status {
                Ok(s) if s.success() => {
                    println!("cargo:rustc-link-arg={}", obj.display());
                }
                _ => println!(
                    "cargo:warning=windres failed; building without embedded icon"
                ),
            }
        }
        None => println!(
            "cargo:warning=windres not found (set WINDRES); building without embedded icon"
        ),
    }
}
