//! ADAndor3 areaDetector IOC binary — CA + PVA dual-protocol.
//!
//! Mirrors `iocs/andor3IOC/iocBoot/iocAndor3/st.cmd` from upstream ADAndor3.
//!
//! Usage:
//!   cargo run -p andor3-ioc -- iocs/ad/andor3-ioc/st.cmd

mod ioc_support;

use epics_rs::ad_plugins::ioc::AdIoc;
use epics_rs::base::error::CaResult;

#[epics_rs::base::epics_main]
async fn main() -> CaResult<()> {
    let mut ioc = AdIoc::new();
    ioc_support::register(&mut ioc);
    ioc.run_from_args_with_pva().await
}
