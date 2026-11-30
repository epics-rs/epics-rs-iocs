//! An OPC UA `ao` readback that falls off its breakpoint table keeps the UDF
//! its pop set. The C leaf clears `udf` as it pops the update
//! (DataElementOpen62541Leaf.h:718), before devOpcua converts the raw, and a
//! refused `cvtRawToEngBpt` only skips the later `udf = isnan(val)`
//! (devOpcua.cpp:676-687). So UDF ends 0 whatever VAL holds after the record
//! defined itself from a NaN (aoRecord.c:189, :208-213).

mod common;

use std::sync::Arc;
use std::time::{Duration, SystemTime};

use async_opcua::types::{StatusCode, Variant};
use epics_rs::base::server::ioc_builder::IocBuilder;
use epics_rs::base::server::recgbl::alarm_status::UDF_ALARM;
use epics_rs::base::server::record::{AlarmSeverity, DbLinkType, DevSup, Dset};
use epics_rs::base::types::EpicsValue;
use opcua::device_support;
use opcua::queue::{ConnectionStatus, ProcessReason, Update};

use common::{Server, registry};

static DEVICES: &[(&str, &[DevSup])] = &[(
    "ao",
    &[DevSup {
        name: "devAoOpcua",
        choice: device_support::DTYP,
        link_type: DbLinkType::InstIo,
        dset: Dset::new(6, &[3, 4], true).with_init(device_support::opcua_init),
    }],
)];

/// PASSES counts AO's passes through its FLNK.
fn records(ivoa: &str) -> String {
    format!(
        r#"
breaktable(ramp) {{
    0    0
    100  10
}}
record(ao, "AO") {{
    field(DTYP, "OPCUA") field(OUT, "@S1 ns=2;s=Sim.Int32 monitor=n")
    field(LINR, "ramp") field(IVOA, "{ivoa}") field(IVOV, "0")
    field(FLNK, "PASSES")
}}
record(calc, "PASSES") {{ field(INPA, "PASSES") field(CALC, "A+1") }}
"#
    )
}

/// IVOV is in VAL by the time the device reads.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_refused_ao_readback_keeps_the_pop_s_udf_over_ivov() {
    let (val, udf) = refused_readback("Set output to IVOV").await;
    assert_eq!(val, 0.0);
    assert_eq!(udf, 0);
}

/// The NaN is still in VAL by the time the device reads.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_refused_ao_readback_keeps_the_pop_s_udf_over_a_nan_val() {
    let (val, udf) = refused_readback("Continue normally").await;
    assert!(val.is_nan(), "VAL {val}");
    assert_eq!(udf, 0);
}

/// Puts a NaN in AO's VAL, has the device read back a raw past the table's
/// end in the pass that follows, and returns AO's VAL and UDF after it.
async fn refused_readback(ivoa: &str) -> (f64, u8) {
    let server = Arc::new(Server::default());
    let registry = registry(&server, "autoconnect=n");
    let (db, _) = IocBuilder::new()
        .register_dynamic_device_support(DEVICES, device_support::factory(registry.clone()))
        .db_string(&records(ivoa), &Default::default())
        .unwrap()
        .build()
        .await
        .unwrap();

    // A NaN through an NPP link: VAL changes, the record does not process.
    let rec = db.get_record("AO").unwrap();
    rec.write()
        .record
        .put_field("VAL", EpicsValue::Double(f64::NAN))
        .unwrap();

    // An update past the table's last raw point (100); its pulse runs the pass.
    let leaf = {
        let session = registry.session("S1").unwrap();
        let items = session.items.lock();
        let item = items.last().expect("AO added an item").clone();
        item.lock().leaves[0].clone()
    };
    {
        let v = Variant::Int32(999_999);
        let mut leaf = leaf.lock();
        leaf.state = ConnectionStatus::Up;
        leaf.incoming = Some(v.clone());
        leaf.push(Update::new(
            ProcessReason::IncomingData,
            Some(v),
            StatusCode::Good,
            SystemTime::UNIX_EPOCH + Duration::from_secs(1),
        ));
    }
    let passes = || db.get_pv("PASSES").unwrap().to_f64().unwrap();
    for _ in 0..2000 {
        if passes() >= 1.0 {
            break;
        }
        tokio::time::sleep(Duration::from_millis(1)).await;
    }
    // Room for a pass that should not come.
    tokio::time::sleep(Duration::from_millis(100)).await;
    assert_eq!(passes(), 1.0);

    let inst = rec.read();
    // The record defined itself from the NaN and raised UDF_ALARM at INVALID
    // before the device read.
    assert_eq!(
        (inst.common.stat, inst.common.sevr),
        (UDF_ALARM, AlarmSeverity::Invalid)
    );
    let Some(EpicsValue::Double(val)) = inst.record.get_field("VAL") else {
        panic!("AO's VAL is not a double");
    };
    (val, inst.common.udf)
}
