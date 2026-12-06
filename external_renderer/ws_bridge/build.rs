use std::env;
use std::path::PathBuf;

fn main() {
    println!("cargo:rerun-if-changed=csrc/zenoh_shim.c");
    println!("cargo:rerun-if-env-changed=ZENOHC_PREFIX");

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
        .find(|lib| lib.join("libzenohc.so").exists() || lib.join("libzenohc.dylib").exists())
        .unwrap_or_else(|| PathBuf::from("/usr/lib"));

    cc::Build::new()
        .file("csrc/zenoh_shim.c")
        .include(&zenoh_inc)
        .flag_if_supported("-O2")
        .compile("zenoh_shim");

    println!("cargo:rustc-link-search=native={}", zenoh_lib.display());
    println!("cargo:rustc-link-lib=dylib=zenohc");
    println!("cargo:rustc-link-arg=-Wl,-rpath,{}", zenoh_lib.display());
}
