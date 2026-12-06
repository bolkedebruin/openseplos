fn main() {
    // memory.x is read by the linker; relink when it changes.
    println!("cargo:rerun-if-changed=memory.x");
    // The firmware's linker scripts, for its binaries only (they were
    // rustflags in .cargo/config.toml, which reach every workspace crate:
    // the bootloader links with its own). link.x (cortex-m-rt) includes
    // memory.x from this directory; defmt.x is defmt's.
    if std::env::var("TARGET").as_deref() == Ok("thumbv7m-none-eabi") {
        println!("cargo:rustc-link-arg-bins=-Tlink.x");
        println!("cargo:rustc-link-arg-bins=-Tdefmt.x");
    }
    // Build id for the Modbus log header (`debug_log::build_id`): the git
    // commit, "+" if the tree had changes. The log is decoded with the ELF
    // of exactly this build.
    let rev = std::process::Command::new("git")
        .args(["rev-parse", "--short=7", "HEAD"])
        .output()
        .ok()
        .filter(|o| o.status.success())
        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
        .unwrap_or_else(|| "nogit".into());
    let dirty = std::process::Command::new("git")
        .args(["diff", "--quiet", "HEAD", "--", "src", "Cargo.toml", "memory.x"])
        .status()
        .map(|s| !s.success())
        .unwrap_or(false);
    println!("cargo:rustc-env=FW_BUILD_ID={}{}", rev, if dirty { "+" } else { "" });
    println!("cargo:rerun-if-changed=.git/HEAD");
    println!("cargo:rerun-if-changed=.git/index");
}
