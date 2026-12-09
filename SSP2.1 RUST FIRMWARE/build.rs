use std::env;
use std::fs;
use std::path::PathBuf;
use std::process::Command;

fn main() {
    println!("cargo:rerun-if-changed=build.rs");

    // STM32F103C8T6: the top 20 KB of the 64 KB flash is reserved for the
    // USB updater (see ../bootloader). The app is linked at the base of flash
    // and must not grow into the updater. The updater's FAT metadata costs
    // 2 KB, so the largest image it can write is 42 KB; keep the app at or
    // below that (the 2 KB gap before the updater is unused).
    let memory_x = "\
MEMORY
{
  FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 42K
  RAM (rwx)  : ORIGIN = 0x20000000, LENGTH = 20K
}
";
    let out = PathBuf::from(env::var("OUT_DIR").unwrap());
    fs::write(out.join("memory.x"), memory_x).unwrap();
    println!("cargo:rustc-link-search={}", out.display());

    // Report the git revision via env!("GIT_REV") so a flashed device can be
    // traced back to its build (DAP_Info Product Firmware Version).
    let rev = Command::new("git")
        .args(["rev-parse", "--short", "HEAD"])
        .output()
        .ok()
        .filter(|o| o.status.success())
        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "unknown".to_string());
    println!("cargo:rustc-env=GIT_REV={rev}");
}
