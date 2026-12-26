fn main() {
    // Instead of linkall.x: it also places the busiest code in RAM
    let directory = env!("CARGO_MANIFEST_DIR").replace('\\', "/");
    let script = format!("{directory}/../examples/esp32s3_ram.x");
    println!("cargo:rustc-link-arg-bins=-T{script}");
    println!("cargo:rerun-if-changed={script}");
}
