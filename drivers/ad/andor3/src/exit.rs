//! The IOC's exit, once per process.

use std::sync::atomic::{AtomicBool, Ordering};

/// C `epicsExit(status)`, the way andor3Config ends an IOC that runs only
/// with its cameras. With an exit under way, andor3's or the process's, it
/// waits for the process to end instead: another would find the exit
/// callbacks taken and end the process while the first still closes cameras.
pub fn exit_ioc(status: i32) -> ! {
    if claim() {
        epics_libcom_rs::runtime::exit::exit(status);
    }
    loop {
        std::thread::park();
    }
}

/// True for the first claim in the process only: an andor3 exit request, or
/// the process's exit reaching an andor3 port's exit callback.
pub(crate) fn claim() -> bool {
    static STARTED: AtomicBool = AtomicBool::new(false);
    !STARTED.swap(true, Ordering::AcqRel)
}
