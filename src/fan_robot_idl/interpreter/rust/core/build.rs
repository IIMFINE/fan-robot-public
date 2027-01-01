use std::env;
use std::fs;
use std::path::PathBuf;

fn main() {
    println!("cargo:rerun-if-changed=src/lib.rs");
    println!("cargo:rerun-if-changed=cbindgen.toml");
    println!("cargo:rerun-if-env-changed=FAN_ROBOT_IDL_C_HEADER");

    let crate_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap());
    let output = env::var_os("FAN_ROBOT_IDL_C_HEADER")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from(env::var("OUT_DIR").unwrap()).join("interpreter.h"));
    if let Some(parent) = output.parent() {
        fs::create_dir_all(parent).expect("failed to create C header output directory");
    }

    let config = cbindgen::Config::from_file(crate_dir.join("cbindgen.toml"))
        .expect("failed to read cbindgen.toml");
    cbindgen::Builder::new()
        .with_crate(crate_dir)
        .with_config(config)
        .generate()
        .expect("failed to generate C bindings")
        .write_to_file(output);
}
