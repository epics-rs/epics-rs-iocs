//! C `dataCallback` calls getAttributes on each readout after storing
//! NDArrayCounter and adding ColorMode, before the callback
//! (mythen.cpp:988-1000).

use std::io::{Read, Write};
use std::net::TcpListener;
use std::sync::Arc;

use epics_rs::ad_core::plugin::channel::{NDArrayOutput, ndarray_channel};
use epics_rs::ad_core::runtime as rt;
use epics_rs::asyn::drivers::ip_port::DrvAsynIPPort;
use epics_rs::asyn::port_handle::PortHandle;
use epics_rs::asyn::registry::claim_port;
use epics_rs::asyn::runtime::config::RuntimeConfig;
use epics_rs::asyn::runtime::port::create_port_runtime;

use mythen::detector::Detector;
use mythen::driver::MythenDriver;
use mythen::task::{self, Shared};
use mythen::transport::Transport;

/// An idle one-module 24-bit detector that answers one readout.
fn one_readout_detector() -> PortHandle {
    let listener = TcpListener::bind("127.0.0.1:0").expect("listener");
    let addr = format!("127.0.0.1:{}", listener.local_addr().unwrap().port());
    std::thread::spawn(move || {
        let (mut stream, _) = listener.accept().expect("connection");
        let mut buf = [0u8; 256];
        while let Ok(n) = stream.read(&mut buf) {
            if n == 0 {
                break;
            }
            let reply = match String::from_utf8_lossy(&buf[..n]).trim() {
                "-readoutraw" => vec![0; 1280 * 4],
                "-get version" => b"M3.0.0\0".to_vec(),
                "-get nmodules" => 1i32.to_le_bytes().to_vec(),
                // Not running, no data: idle (bit 16 set, bit 0 clear).
                "-get status" => (1i32 << 16).to_le_bytes().to_vec(),
                "-get nbits" => 24i32.to_le_bytes().to_vec(),
                "-get tau" => (-1.0f32).to_le_bytes().to_vec(),
                _ => 0i32.to_le_bytes().to_vec(),
            };
            if stream.write_all(&reply).is_err() {
                break;
            }
        }
    });

    let driver = DrvAsynIPPort::new("MYTHEN_ATTRS_IP", &addr).expect("ip port");
    let (runtime, _) = create_port_runtime(
        &claim_port("MYTHEN_ATTRS_IP").unwrap(),
        driver,
        RuntimeConfig::default(),
    )
    .expect("ip port runtime");
    let handle = runtime.port_handle().clone();
    // The port actor must outlive the test.
    std::mem::forget(runtime);
    handle
}

#[test]
fn a_readout_carries_the_attributes_file_set() {
    use epics_rs::ad_core::attributes::NDAttrValue;
    use epics_rs::asyn::request::RequestOp;
    use epics_rs::asyn::user::AsynUser;

    let det = Arc::new(Detector::new(
        Transport::new(one_readout_detector()),
        "MYTHEN_ATTRS",
    ));
    let (start_tx, start_rx) = rt::command_channel::<()>(1);
    let driver = MythenDriver::new("MYTHEN_ATTRS", det.clone(), 0, start_tx).unwrap();
    let (p, ad, pool) = (driver.p, driver.ad.params, driver.ad.pool.clone());
    let (runtime, _) = create_port_runtime(
        &claim_port("MYTHEN_ATTRS").unwrap(),
        driver,
        RuntimeConfig::default(),
    )
    .unwrap();
    let handle = runtime.port_handle().clone();
    let owner = pool.owner().clone();
    owner
        .attributes()
        .lock()
        .functions
        .register("tag", |p: &str| NDAttrValue::String(format!("tag:{p}")));
    let xml = r#"<Attributes>
        <Attribute name="Counter" type="PARAM" source="ARRAY_COUNTER" datatype="INT"/>
        <Attribute name="Pv" type="EPICS_PV" source="MYTHEN:ATTRS:PV" dbrtype="DBR_DOUBLE"/>
        <Attribute name="Fn" type="FUNCTION" source="tag" param="x"/>
    </Attributes>"#;
    handle
        .submit_blocking(
            RequestOp::OctetWrite {
                data: xml.as_bytes().to_vec(),
            },
            AsynUser::new(ad.base.attributes_file).with_addr(0),
        )
        .unwrap();
    owner
        .attributes()
        .lock()
        .list
        .get("Pv")
        .and_then(|a| a.epics_pv_source())
        .expect("EPICS_PV attribute loaded")
        .cell()
        .set(NDAttrValue::Float64(2.5));
    let (sender, mut receiver) = ndarray_channel("MYTHEN_ATTRS_SINK", 4);
    let mut output = NDArrayOutput::new();
    output.add(sender);
    let _task = task::start(
        Arc::new(Shared {
            handle: handle.clone(),
            p,
            ad,
            det,
            output: Arc::new(parking_lot::Mutex::new(output)),
            pool,
        }),
        start_rx,
    );

    handle
        .write_int32_blocking(ad.base.array_callbacks, 0, 1)
        .unwrap();
    handle.write_int32_blocking(ad.acquire, 0, 1).unwrap();
    let frame = receiver.blocking_recv().expect("no frame was published");
    let value = |name| frame.attributes.get(name).map(|a| a.value.clone());
    assert_eq!(value("Counter"), Some(NDAttrValue::Int32(frame.unique_id)));
    assert_eq!(frame.unique_id, 1);
    assert_eq!(value("Pv"), Some(NDAttrValue::Float64(2.5)));
    assert_eq!(value("Fn"), Some(NDAttrValue::String("tag:x".into())));
    assert!(value("ColorMode").is_some());
}
