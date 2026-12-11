//! Sets the IOC's rpath to the SDK libdir ad-andor3 linked against. Without
//! the SDK ad-andor3 exports nothing and the link fails anyway.
fn main() {
    println!("cargo::rerun-if-changed=build.rs");
    if let Ok(dir) = std::env::var("DEP_ATCORE_LIBDIR") {
        // DT_RPATH, not RUNPATH: libatcore dlopens the camera libraries
        // beside it, which only the executable's DT_RPATH covers. The path
        // goes through -Xlinker, since -Wl splits it at commas.
        println!("cargo::rustc-link-arg=-Wl,--disable-new-dtags");
        for arg in ["-Xlinker", "-rpath", "-Xlinker", &dir] {
            println!("cargo::rustc-link-arg={arg}");
        }
    }
}
