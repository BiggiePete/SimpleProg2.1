use std::env;
use std::fs;
use std::path::PathBuf;

fn main() {
    println!("cargo:rerun-if-changed=build.rs");

    // The updater lives in the top 20 KB of the C8's 64 KB flash. The app is
    // linked at 0x0800_0000 with a 44 KB limit (see ../build.rs).
    let memory_x = "\
MEMORY
{
  FLASH (rx) : ORIGIN = 0x0800B000, LENGTH = 20K
  RAM (rwx)  : ORIGIN = 0x20000000, LENGTH = 20K
}
";
    let out = PathBuf::from(env::var("OUT_DIR").unwrap());
    fs::write(out.join("memory.x"), memory_x).unwrap();
    println!("cargo:rustc-link-search={}", out.display());
}
