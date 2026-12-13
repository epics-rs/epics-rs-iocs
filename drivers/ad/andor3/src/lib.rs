//! areaDetector driver for Andor sCMOS cameras (Zyla, Neo, iStar) through
//! the Andor SDK3: a port of ADAndor3.

pub mod driver;
mod exit;
mod ffi;
mod frame;
mod sdk;
#[cfg(test)]
#[path = "../tests/support/mod.rs"]
mod support;
mod task;

pub use driver::{Andor3, Andor3Params};
pub use exit::exit_ioc;
pub use task::{Andor3Runtime, create_andor3};
