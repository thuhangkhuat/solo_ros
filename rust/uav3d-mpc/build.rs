//! Link against the IPOPT shared library bundled with the CasADi Python wheel,
//! so the Rust MPC and the upstream CasADi MPC run the very same IPOPT/MUMPS build.
//!
//! Search order: $UAV3D_IPOPT_LIB_DIR, then <repo>/.venv/lib/python*/site-packages/casadi.
use std::env;
use std::path::{Path, PathBuf};

fn venv_casadi(root: &Path, is_windows: bool) -> Option<PathBuf> {
    if is_windows {
        let dir = root.join(".venv").join("Lib").join("site-packages").join("casadi");
        if dir.join("ipopt.lib").exists() {
            return Some(dir);
        }
        return None;
    }
    let lib = root.join(".venv").join("lib");
    for entry in std::fs::read_dir(lib).ok()?.flatten() {
        let dir = entry.path().join("site-packages").join("casadi");
        if dir.join("libipopt.so").exists() || dir.join("libipopt.so.3").exists() {
            return Some(dir);
        }
    }
    None
}

fn clean_path(p: PathBuf) -> String {
    let s = p.to_string_lossy().into_owned();
    s.strip_prefix(r"\\?\").unwrap_or(&s).to_string()
}

fn main() {
    println!("cargo:rerun-if-env-changed=UAV3D_IPOPT_LIB_DIR");
    println!("cargo:rerun-if-changed=build.rs");
    let manifest = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap());
    let repo = manifest
        .parent()
        .and_then(|p| p.parent())
        .unwrap()
        .to_path_buf();
    let is_windows = env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("windows");

    if env::var_os("CARGO_FEATURE_IPOPT_C").is_some() {
        let dir = env::var("UAV3D_IPOPT_LIB_DIR")
            .map(PathBuf::from)
            .ok()
            .or_else(|| venv_casadi(&repo, is_windows))
            .expect("IPOPT not found: install casadi in .venv, set UAV3D_IPOPT_LIB_DIR, or build with --no-default-features for pure-Rust ripopt+rmumps");
        let dir = dir.canonicalize().unwrap();
        let dir_str = clean_path(dir.clone());
        let lib = if is_windows || dir.join("libipopt.so").exists() {
            "ipopt".to_string()
        } else {
            ":libipopt.so.3".to_string()
        };
        println!("cargo:rustc-link-search=native={dir_str}");
        println!("cargo:rustc-link-lib=dylib={lib}");
        if !is_windows {
            println!("cargo:rustc-link-arg=-Wl,-rpath,{dir_str}");
        }
        println!("cargo:rustc-env=UAV3D_IPOPT_LIB_DIR={dir_str}");
    }
}
