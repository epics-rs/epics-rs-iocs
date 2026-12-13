//! Links the Andor SDK3 core library found under `ANDOR_SDK3_ROOT` (default
//! `/usr/local`, where the SDK's `install_andor` puts `lib/` and
//! `include/`).
//!
//! The SDK is a vendor download, not a package, so it is absent on a stock
//! machine. Like `ad-pylon`, this script degrades instead of failing: with no
//! SDK it emits no link flags, which leaves `cargo check`/`clippy` working
//! (the FFI is declared by hand and needs no header) and defers the failure
//! to the link of something that calls it.
fn main() {
    println!("cargo::rerun-if-env-changed=ANDOR_SDK3_ROOT");

    let root = std::env::var("ANDOR_SDK3_ROOT").unwrap_or_else(|_| "/usr/local".to_string());
    let lib = format!("{root}/lib");
    let core = format!("{lib}/libatcore.so");
    let exists = |path: &str| std::path::Path::new(path).exists();
    if !exists(&core) {
        // The nearest directory an install would add to, since the files it
        // adds can keep mtimes older than this run; a missing path would
        // rerun every build.
        if let Some(dir) = [&lib, &root].into_iter().find(|d| exists(d)) {
            println!("cargo::rerun-if-changed={dir}");
        }
        println!(
            "cargo::warning=Andor SDK3 not found under {root} (set ANDOR_SDK3_ROOT); \
             ad-andor3 will not link"
        );
        return;
    }
    println!("cargo::rerun-if-changed={core}");
    println!("cargo::rustc-link-search=native={lib}");
    println!("cargo::rustc-link-lib=dylib=atcore");
    // A link arg reaches only this package's own binaries (its tests); every
    // other binary that links ad-andor3 sets its rpath from DEP_ATCORE_LIBDIR
    // in its own build script.
    println!("cargo::metadata=libdir={lib}");
    // DT_RPATH, not RUNPATH: libatcore dlopens the camera libraries beside
    // it, which only the executable's DT_RPATH covers. The path goes through
    // -Xlinker, since -Wl splits it at commas.
    println!("cargo::rustc-link-arg=-Wl,--disable-new-dtags");
    for arg in ["-Xlinker", "-rpath", "-Xlinker", &lib] {
        println!("cargo::rustc-link-arg={arg}");
    }
}
