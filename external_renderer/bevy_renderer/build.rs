use std::env;
use std::path::PathBuf;

fn main() {
    if env::var("CARGO_CFG_TARGET_ARCH").as_deref() == Ok("wasm32") {
        return;
    }

    println!("cargo:rerun-if-changed=csrc/zenoh_shim.c");
    println!("cargo:rerun-if-changed=csrc/macos_surface_ipc.m");
    println!("cargo:rerun-if-changed=../common/linux_surface_ipc_server.c");
    println!("cargo:rerun-if-changed=../common/linux_surface_ipc_server.h");
    println!("cargo:rerun-if-changed=../common/linux_ipc_protocol.h");
    println!("cargo:rerun-if-env-changed=ZENOHC_PREFIX");

    // Locate Zenoh C headers & library cleanly across Linux & macOS.
    let manifest = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap());
    let mut prefix_candidates: Vec<PathBuf> = Vec::new();
    if let Ok(p) = env::var("ZENOHC_PREFIX") {
        if !p.is_empty() {
            prefix_candidates.push(PathBuf::from(p));
        }
    }
    if let Ok(p) = env::var("CONDA_PREFIX") {
        if !p.is_empty() {
            prefix_candidates.push(PathBuf::from(p));
        }
    }
    if let Ok(p) = env::var("PIXI_PROJECT_ROOT") {
        if !p.is_empty() {
            prefix_candidates.push(PathBuf::from(p).join(".pixi/envs/default"));
        }
    }
    if let Some(root) = manifest
        .ancestors()
        .find(|p| p.join(".pixi/envs/default/include/zenoh.h").exists())
    {
        prefix_candidates.push(root.join(".pixi/envs/default"));
    }
    prefix_candidates.push(PathBuf::from("/usr"));
    prefix_candidates.push(PathBuf::from("/usr/local"));

    let zenoh_inc = prefix_candidates
        .iter()
        .map(|p| p.join("include"))
        .find(|inc| inc.join("zenoh.h").exists())
        .expect("Could not locate zenoh.h (set ZENOHC_PREFIX or install libzenohc-dev)");

    let mut lib_candidates: Vec<PathBuf> = Vec::new();
    for p in &prefix_candidates {
        lib_candidates.push(p.join("lib"));
        lib_candidates.push(p.join("lib/x86_64-linux-gnu"));
    }
    let zenoh_lib = lib_candidates
        .into_iter()
        .find(|lib| {
            lib.join("libzenohc.so").exists()
                || lib.join("libzenohc.dylib").exists()
        })
        .unwrap_or_else(|| PathBuf::from("/usr/lib"));

    // Compile thin Zenoh 1.8 C shim (zenoh_configure.h already enables SHM + unstable API)
    cc::Build::new()
        .file("csrc/zenoh_shim.c")
        .include(&zenoh_inc)
        .flag_if_supported("-O2")
        .compile("zenoh_shim");

    println!("cargo:rustc-link-search=native={}", zenoh_lib.display());
    println!("cargo:rustc-link-lib=dylib=zenohc");
    println!("cargo:rustc-link-arg=-Wl,-rpath,{}", zenoh_lib.display());

    #[cfg(target_os = "macos")]
    {
        cc::Build::new()
            .file("csrc/macos_surface_ipc.m")
            .flag("-fobjc-arc")
            .flag("-Wno-deprecated-declarations")
            .flag("-O2")
            .compile("macos_surface_ipc");

        println!("cargo:rustc-link-lib=framework=Foundation");
        println!("cargo:rustc-link-lib=framework=CoreFoundation");
        println!("cargo:rustc-link-lib=framework=CoreVideo");
        println!("cargo:rustc-link-lib=framework=IOSurface");
        println!("cargo:rustc-link-lib=framework=Metal");
    }

    #[cfg(target_os = "linux")]
    {
        cc::Build::new()
            .file("../common/linux_surface_ipc_server.c")
            .include("../common")
            .flag("-O2")
            .compile("linux_surface_ipc");
    }
}
