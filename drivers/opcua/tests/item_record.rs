//! The `opcuaItem` record: the record type (`opcuaItemRecord.cpp`) and the
//! action its device support takes for it (`opcua_action_item`).
//!
//! The record has no value of its own. It exists so that several records can
//! bind to the elements of one structured node, and so that the read or the
//! write of the whole node can be ordered from the database: READ, WRITE,
//! DEFACTN and WOC.
//!
//! The tests that only need a reason to process drive the record's queue
//! directly; the ones that assert an OPC UA service call actually went out run
//! the session worker against the client-boundary double.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

use async_opcua::types::{
    AttributeId, DataValue, NodeId, ReadValueId, StatusCode, Variant, WriteValue,
};
use async_trait::async_trait;
use parking_lot::Mutex;
use tokio::sync::mpsc;

use epics_rs::base::server::device_support::{DeviceAlarm, DeviceSupport};
use epics_rs::base::server::ioc_builder::IocBuilder;
use epics_rs::base::server::record::{Record, ScanType};
use epics_rs::base::server::records::longout::LongoutRecord;
use epics_rs::base::types::EpicsValue;

use opcua::client::{
    CreatedSubscription, Identity, Notification, ServerInfo, SetupError, UaClient, UaConnection,
    UaConnector,
};
use opcua::device_support::OpcuaDevice;
use opcua::item::Leaf;
use opcua::queue::{ConnectionStatus, ProcessReason, Update};
use opcua::record::OpcuaItemRecord;
use opcua::registry::Registry;
use opcua::session::SessionConfig;
use opcua::subscription::SubscriptionConfig;

// --------------------------------------------------------------- the test double

#[derive(Default)]
struct Calls {
    reads: Vec<Vec<ReadValueId>>,
    writes: Vec<Vec<WriteValue>>,
}

#[derive(Default)]
struct Mock {
    calls: Mutex<Calls>,
    values: Mutex<HashMap<NodeId, Variant>>,
}

struct MockConnector(Arc<Mock>);

#[async_trait]
impl UaConnector for MockConnector {
    async fn setup(&self, config: &SessionConfig) -> Result<Box<dyn UaClient>, SetupError> {
        Ok(Box::new(MockClient(
            self.0.clone(),
            config.setup_identity(),
        )))
    }
}

struct MockClient(Arc<Mock>, Identity);

#[async_trait]
impl UaClient for MockClient {
    fn identity(&self) -> &Identity {
        &self.1
    }
    async fn connect(&mut self) -> Result<Arc<dyn UaConnection>, StatusCode> {
        Ok(self.0.clone())
    }
}

#[async_trait]
impl UaConnection for Mock {
    async fn read(&self, nodes: &[ReadValueId]) -> (u32, Result<Vec<DataValue>, StatusCode>) {
        let id = {
            let mut calls = self.calls.lock();
            calls.reads.push(nodes.to_vec());
            calls.reads.len() as u32
        };
        let values = self.values.lock();
        let results = nodes
            .iter()
            .map(|node| {
                if node.attribute_id == AttributeId::DataType as u32 {
                    // Int32 — i=6.
                    DataValue::value_only(Variant::NodeId(Box::new(NodeId::new(0, 6u32))))
                } else {
                    DataValue {
                        value: Some(
                            values
                                .get(&node.node_id)
                                .cloned()
                                .unwrap_or(Variant::Int32(42)),
                        ),
                        status: Some(StatusCode::Good),
                        ..Default::default()
                    }
                }
            })
            .collect();
        (id, Ok(results))
    }

    async fn write(&self, values: &[WriteValue]) -> (u32, Result<Vec<StatusCode>, StatusCode>) {
        let mut calls = self.calls.lock();
        calls.writes.push(values.to_vec());
        (
            calls.writes.len() as u32,
            Ok(vec![StatusCode::Good; values.len()]),
        )
    }

    async fn register_nodes(&self, nodes: &[NodeId]) -> Result<Vec<NodeId>, StatusCode> {
        Ok(nodes.to_vec())
    }

    async fn server_info(&self) -> Result<ServerInfo, StatusCode> {
        Ok(ServerInfo::default())
    }

    async fn type_tree(&self) -> Result<Arc<async_opcua::types::custom::DataTypeTree>, StatusCode> {
        Err(StatusCode::BadNotSupported)
    }

    async fn create_subscription(
        &self,
        config: &SubscriptionConfig,
        _sink: mpsc::UnboundedSender<Notification>,
    ) -> Result<CreatedSubscription, StatusCode> {
        Ok(CreatedSubscription {
            id: 1,
            revised_publishing_interval: config.publishing_interval,
        })
    }

    async fn create_monitored_items(
        &self,
        _subscription_id: u32,
        items: Vec<async_opcua::types::MonitoredItemCreateRequest>,
    ) -> Result<Vec<async_opcua::types::MonitoredItemCreateResult>, StatusCode> {
        Ok(vec![Default::default(); items.len()])
    }

    async fn disconnect(&self) {}
}

// -------------------------------------------------------------------- test setup

/// A registry whose session never connects: what the record does is observable
/// on its own queue and in its own fields.
fn offline() -> Arc<Registry> {
    struct Offline;
    #[async_trait]
    impl UaConnector for Offline {
        async fn setup(&self, _config: &SessionConfig) -> Result<Box<dyn UaClient>, SetupError> {
            Err(SetupError::new("no server"))
        }
    }
    let registry = Registry::new(Arc::new(Offline));
    registry
        .add_session(SessionConfig::new("S", "opc.tcp://server:4840"))
        .unwrap();
    registry
}

fn live(mock: &Arc<Mock>) -> Arc<Registry> {
    let registry = Registry::new(Arc::new(MockConnector(mock.clone())));
    registry
        .add_session(SessionConfig::new("S", "opc.tcp://server:4840"))
        .unwrap();
    registry
}

fn bind(registry: &Arc<Registry>, name: &str, record: &mut dyn Record, link: &str) -> OpcuaDevice {
    record.init_record(0).expect("the record initialises");
    let mut device = OpcuaDevice::new(registry.clone(), link.to_string(), record.record_type());
    device.set_record_info(name, ScanType::IoIntr);
    device.init(record).expect("the link binds");
    record.after_dset_init();
    device
}

/// The item record's own leaf — the one its `special()` and its device support
/// put a reason to process on.
fn leaf_of(record: &mut OpcuaItemRecord) -> Arc<Mutex<Leaf>> {
    record.binding().expect("the record is bound").leaf.clone()
}

/// One process pass of the item record, as the framework runs it: the device's
/// read stage (the item's action), then the record itself.
fn process(device: &mut OpcuaDevice, record: &mut OpcuaItemRecord) {
    let outcome = device.read(record).expect("the item acts");
    record.set_device_did_compute(outcome.did_compute());
    record.process().expect("the record processes");
}

/// The pass an update's pulse brings: [`process`], armed and reconciled as
/// `process_record_readback` does.
fn pulse(device: &mut OpcuaDevice, record: &mut OpcuaItemRecord) {
    device.arm_readback_callback();
    process(device, record);
    device.reconcile_readback_callback();
}

/// A put from a client: the field, then the `special()` the framework calls.
fn put(record: &mut OpcuaItemRecord, field: &str, value: EpicsValue) {
    record.put_field(field, value).expect("the field takes it");
    record
        .special(field, true, &Default::default())
        .expect("special runs");
}

fn up(leaf: &Arc<Mutex<Leaf>>) {
    leaf.lock().state = ConnectionStatus::Up;
}

fn queue(leaf: &Arc<Mutex<Leaf>>, reason: ProcessReason, status: StatusCode) {
    leaf.lock().push(Update::new(
        reason,
        None,
        status,
        std::time::SystemTime::UNIX_EPOCH,
    ));
}

async fn until(f: impl Fn() -> bool) {
    for _ in 0..2000 {
        if f() {
            return;
        }
        tokio::time::sleep(Duration::from_millis(1)).await;
    }
    panic!("the condition did not hold within two seconds");
}

/// Wait for the session's initial read of the item to reach the record, and take
/// every update queued up to it — the connectionLoss each item takes before its
/// session connects (`SessionOpen62541.cpp:2701`), then the read's. Every test
/// below is about what the record does *next*, so the queue must start from the
/// state a live IOC reaches right after `iocInit`: connected, read once,
/// nothing outstanding.
async fn settled(mock: &Arc<Mock>, leaf: &Arc<Mutex<Leaf>>) {
    until(|| !mock.calls.lock().reads.is_empty()).await;
    until(|| {
        matches!(
            leaf.lock().pop(),
            Some(update) if update.reason == ProcessReason::ReadComplete
        )
    })
    .await;
}

// ------------------------------------------------------------------------- init

#[test]
fn init_shows_the_session_the_link_named() {
    let registry = offline();
    let mut record = OpcuaItemRecord::default();
    bind(&registry, "ITEM", &mut record, "S ns=2;s=Struct monitor=n");

    assert_eq!(record.sess, "S");
    assert_eq!(record.subs, "");
    assert!(record.binding().is_some());
}

/// `strncpy(prec->sess, .., MAX_STRING_SIZE)` (`opcuaItemRecord.cpp:67-70`).
#[test]
fn init_cuts_a_long_session_name_at_the_field_size() {
    let name = format!("S{}", "x".repeat(44));
    let registry = offline();
    registry
        .add_session(SessionConfig::new(&name, "opc.tcp://server:4840"))
        .unwrap();
    let mut record = OpcuaItemRecord::default();
    bind(
        &registry,
        "ITEM",
        &mut record,
        &format!("{name} ns=2;s=Struct monitor=n"),
    );

    assert_eq!(
        record.get_field("SESS"),
        Some(EpicsValue::String(name.as_bytes()[..40].into()))
    );
}

/// A DBF_STRING field holds bytes: a client's put that is not UTF-8 is kept as
/// it came, as the C's `char[41]` keeps it.
#[test]
fn a_string_field_keeps_the_bytes_a_client_put() {
    let mut record = OpcuaItemRecord::default();
    let bytes = vec![0xff; 14];
    for field in ["SESS", "SUBS", "STATTEXT"] {
        record
            .put_field(field, EpicsValue::String(bytes.clone().into()))
            .expect("the field takes it");
        assert_eq!(
            record.get_field(field),
            Some(EpicsValue::String(bytes.clone().into())),
            "{field}"
        );
    }
}

/// READ and WRITE are `DBF_UCHAR` (`opcuaItemRecord.dbd:56,62`): a client's
/// 200 reads back as 200, not as a signed -56.
#[tokio::test]
async fn read_and_write_hold_an_unsigned_byte() {
    let (name, factory) = opcua::ioc::item_record_factory();
    let (db, _) = IocBuilder::new()
        .register_record_type(name, factory)
        .db_string("record(opcuaItem, \"IT\") {}\n", &Default::default())
        .unwrap()
        .build()
        .await
        .unwrap();
    for field in ["IT.READ", "IT.WRITE"] {
        db.put_pv(field, EpicsValue::Double(200.0)).await.unwrap();
        assert_eq!(db.get_pv(field).unwrap().to_f64(), Some(200.0), "{field}");
    }
}

#[test]
fn init_takes_the_links_bini_when_the_database_set_none() {
    let registry = offline();
    let mut record = OpcuaItemRecord::default();
    bind(
        &registry,
        "ITEM",
        &mut record,
        "S ns=2;s=Struct monitor=n bini=write",
    );

    // menuBini: read, ignore, write.
    assert_eq!(record.bini, 2);
}

#[test]
fn a_bini_the_database_set_is_not_overwritten_by_the_link() {
    let registry = offline();
    let mut record = OpcuaItemRecord::default();
    record.bini = 1; // ignore
    bind(
        &registry,
        "ITEM",
        &mut record,
        "S ns=2;s=Struct monitor=n bini=write",
    );

    assert_eq!(record.bini, 1);
}

// --------------------------------------------------------- one pass per update

/// The item's pass, like every record's, wakes the record again when it leaves
/// an update queued, and not when it takes the last one.
#[test]
fn an_item_pass_that_leaves_an_update_queued_wakes_the_record_again() {
    let registry = offline();
    let mut record = OpcuaItemRecord::default();
    let mut device = bind(&registry, "ITEM", &mut record, "S ns=2;s=Struct monitor=n");
    let mut wake = device.io_intr_receiver().expect("the record has a wake-up");
    let leaf = leaf_of(&mut record);
    up(&leaf);
    leaf.lock().request_processing(ProcessReason::ReadFailure);
    leaf.lock().request_processing(ProcessReason::WriteFailure);
    assert!(wake.try_recv().is_ok(), "the first update wakes the record");
    assert!(
        wake.try_recv().is_err(),
        "the second finds it already woken"
    );

    pulse(&mut device, &mut record);
    assert!(wake.try_recv().is_ok(), "one update is still queued");

    pulse(&mut device, &mut record);
    assert!(wake.try_recv().is_err(), "nothing is left to wake for");
}

/// A pass no pulse brought (a put to VAL, a scan, a `.PROC`) is the C's
/// `reason == none` (`devOpcua.cpp:1313`): DEFACTN acts, and the update stays
/// queued for its pulse's pass.
#[test]
fn a_bare_process_leaves_a_queued_update_to_its_pulse() {
    let registry = offline();
    let mut record = OpcuaItemRecord::default();
    let mut device = bind(&registry, "ITEM", &mut record, "S ns=2;s=Struct monitor=n");
    let leaf = leaf_of(&mut record);
    up(&leaf);
    queue(&leaf, ProcessReason::ReadFailure, StatusCode::BadTimeout);

    process(&mut device, &mut record);

    assert_eq!(device.last_alarm(), None);
    assert_eq!(leaf.lock().queue().len(), 1);
}

/// A pulse's pass that a put to READ took leaves the update it was for queued
/// with no wake-up; the next update wakes the record for it.
#[test]
fn a_pulse_pass_a_read_put_took_leaves_its_wake_to_the_next_update() {
    let registry = offline();
    let mut record = OpcuaItemRecord::default();
    let mut device = bind(&registry, "ITEM", &mut record, "S ns=2;s=Struct monitor=n");
    let mut wake = device.io_intr_receiver().expect("the record has a wake-up");
    let leaf = leaf_of(&mut record);
    up(&leaf);
    queue(&leaf, ProcessReason::ReadFailure, StatusCode::BadTimeout);
    assert!(wake.try_recv().is_ok());

    put(&mut record, "READ", EpicsValue::Char(1));
    pulse(&mut device, &mut record);
    assert_eq!(leaf.lock().queue().len(), 1, "the read took the pass");
    assert!(wake.try_recv().is_err());

    queue(&leaf, ProcessReason::WriteFailure, StatusCode::BadTimeout);
    assert!(
        wake.try_recv().is_ok(),
        "the next update wakes for the first"
    );
}

// ---------------------------------------------------------------------- failures

#[test]
fn a_connection_loss_is_a_comm_alarm_and_leaves_the_record_undefined() {
    let registry = offline();
    let mut record = OpcuaItemRecord::default();
    let mut device = bind(&registry, "ITEM", &mut record, "S ns=2;s=Struct monitor=n");
    let leaf = leaf_of(&mut record);
    up(&leaf);
    queue(&leaf, ProcessReason::ConnectionLoss, StatusCode::Good);

    pulse(&mut device, &mut record);

    // COMM_ALARM, INVALID_ALARM.
    assert_eq!(
        device.last_alarm(),
        Some(DeviceAlarm {
            stat: 9,
            sevr: 3,
            msg: ""
        })
    );
    assert!(record.value_is_undefined());
}

#[test]
fn a_read_failure_is_a_read_alarm() {
    let registry = offline();
    let mut record = OpcuaItemRecord::default();
    let mut device = bind(&registry, "ITEM", &mut record, "S ns=2;s=Struct monitor=n");
    let leaf = leaf_of(&mut record);
    up(&leaf);
    queue(&leaf, ProcessReason::ReadFailure, StatusCode::BadTimeout);

    pulse(&mut device, &mut record);

    // READ_ALARM, INVALID_ALARM.
    assert_eq!(
        device.last_alarm(),
        Some(DeviceAlarm {
            stat: 1,
            sevr: 3,
            msg: ""
        })
    );
    assert!(record.value_is_undefined());
}

#[test]
fn a_write_failure_is_a_write_alarm() {
    let registry = offline();
    let mut record = OpcuaItemRecord::default();
    let mut device = bind(&registry, "ITEM", &mut record, "S ns=2;s=Struct monitor=n");
    let leaf = leaf_of(&mut record);
    up(&leaf);
    queue(&leaf, ProcessReason::WriteFailure, StatusCode::BadTimeout);

    pulse(&mut device, &mut record);

    // WRITE_ALARM, INVALID_ALARM.
    assert_eq!(
        device.last_alarm(),
        Some(DeviceAlarm {
            stat: 2,
            sevr: 3,
            msg: ""
        })
    );
    assert!(record.value_is_undefined());
}

#[test]
fn a_session_that_is_down_is_a_comm_alarm() {
    let registry = offline();
    let mut record = OpcuaItemRecord::default();
    let mut device = bind(&registry, "ITEM", &mut record, "S ns=2;s=Struct monitor=n");

    // No reason, and the session never came up.
    process(&mut device, &mut record);

    assert_eq!(
        device.last_alarm(),
        Some(DeviceAlarm {
            stat: 9,
            sevr: 3,
            msg: ""
        })
    );
}

// ------------------------------------------------------------------- the status

#[test]
fn the_nodes_status_lands_in_statcode_and_stattext() {
    let registry = offline();
    let mut record = OpcuaItemRecord::default();
    let mut device = bind(&registry, "ITEM", &mut record, "S ns=2;s=Struct monitor=n");
    let leaf = leaf_of(&mut record);
    up(&leaf);
    {
        let binding = record.binding().expect("bound").clone();
        let mut item = binding.item.lock();
        item.last_status = StatusCode::BadNodeIdUnknown;
    }
    queue(&leaf, ProcessReason::ReadComplete, StatusCode::Good);

    pulse(&mut device, &mut record);

    assert_eq!(record.statcode, StatusCode::BadNodeIdUnknown.bits());
    assert_eq!(record.stattext, "BadNodeIdUnknown");
    // The status is not a failure of the *action*: the C clears UDF for every
    // reason but the three failures.
    assert!(!record.value_is_undefined());
}

#[test]
fn a_status_change_posts_statcode_and_stattext_once() {
    use epics_rs::base::runtime::task::{background_arm, test_block_on};
    use epics_rs::base::server::database::PvDatabase;
    use epics_rs::base::server::recgbl::EventMask;
    use epics_rs::base::types::DbFieldType;

    background_arm();
    test_block_on(async {
        let db = PvDatabase::new();
        db.add_record("ITEM", Box::new(OpcuaItemRecord::default()))
            .await
            .unwrap();
        let cell = db.get_record("ITEM").unwrap();
        let mut code = cell
            .write()
            .add_subscriber("STATCODE", 1, DbFieldType::ULong, 0x07)
            .unwrap();
        let mut text = cell
            .write()
            .add_subscriber("STATTEXT", 2, DbFieldType::String, 0x07)
            .unwrap();
        db.process_record("ITEM").await.unwrap();
        for rx in [&mut code, &mut text] {
            while rx.try_recv().is_ok() {}
        }

        {
            let mut inst = cell.write();
            let bad = StatusCode::BadNodeIdUnknown;
            inst.record
                .put_field("STATCODE", EpicsValue::ULong(bad.bits()))
                .unwrap();
            inst.record
                .put_field("STATTEXT", EpicsValue::String("BadNodeIdUnknown".into()))
                .unwrap();
        }
        db.process_record("ITEM").await.unwrap();
        for rx in [&mut code, &mut text] {
            let ev = rx.try_recv().expect("the status change posted nothing");
            assert!(ev.mask().contains(EventMask::VALUE | EventMask::LOG));
        }

        db.process_record("ITEM").await.unwrap();
        assert!(code.try_recv().is_err(), "an unchanged STATCODE posted");
        assert!(
            text.try_recv().is_err(),
            "an unchanged STATCODE posted STATTEXT"
        );
    });
}

// ------------------------------------------------------------- the binding order

#[tokio::test]
async fn an_element_record_may_bind_before_the_item_record_it_belongs_to() {
    // Every record attaches (and so declares itself) at load, before any init;
    // the inits may then run in either order. The item exists from whichever
    // record binds first; the item record's binding is the one that gives it its
    // node and its session.
    let mock = Arc::new(Mock::default());
    let registry = live(&mock);
    registry.declare_record("ITEM", "opcuaItem");

    let mut element = LongoutRecord::new(0);
    let mut element_device = bind(&registry, "EL", &mut element, "ITEM monitor=n");

    let mut item = OpcuaItemRecord::default();
    let mut item_device = bind(&registry, "ITEM", &mut item, "S ns=2;s=Struct monitor=n");
    let leaf = leaf_of(&mut item);
    registry.start();
    settled(&mock, &leaf).await;

    // The element is on the item the item record adopted: its value goes out in
    // the item's write, and the write reaches the server.
    element.put_field("VAL", EpicsValue::Long(5)).unwrap();
    element.process().unwrap();
    element_device
        .write(&mut element)
        .expect("the value is set");
    put(&mut item, "WRITE", EpicsValue::Char(1));
    process(&mut item_device, &mut item);

    until(|| !mock.calls.lock().writes.is_empty()).await;
    let writes = mock.calls.lock().writes.clone();
    assert_eq!(writes[0][0].value.value, Some(Variant::Int32(5)));
}

/// Init an element record whose link names `target`, expecting C's refusal.
fn refused(registry: &Arc<Registry>, target: &str) -> String {
    let mut element = LongoutRecord::new(0);
    element.init_record(0).expect("the record initialises");
    let mut device = OpcuaDevice::new(registry.clone(), target.to_string(), "longout");
    device.set_record_info("EL", ScanType::IoIntr);
    device
        .init(&mut element)
        .expect_err("linkParser.cpp refuses the link")
        .to_string()
}

#[test]
fn an_element_record_naming_no_opc_ua_record_is_refused() {
    let registry = offline();
    let err = refused(&registry, "MISSING");
    assert!(
        err.contains("unknown subscription/session/opcuaItemRecord 'MISSING'"),
        "{err}"
    );
}

#[test]
fn an_element_record_naming_a_record_of_another_type_is_refused() {
    let registry = offline();
    registry.declare_record("AI", "ai");
    let err = refused(&registry, "AI");
    assert!(
        err.contains("record 'AI' is not of type opcuaItem"),
        "{err}"
    );
}

#[test]
fn an_element_record_naming_an_item_record_whose_init_failed_is_refused() {
    let registry = offline();
    let mut item = OpcuaItemRecord::default();
    let mut item_device =
        OpcuaDevice::new(registry.clone(), "NOSESSION ns=2;s=X".into(), "opcuaItem");
    item_device.set_record_info("ITEM", ScanType::Passive);
    item_device
        .init(&mut item)
        .expect_err("the item record names no session");

    let err = refused(&registry, "ITEM");
    assert!(
        err.contains("opcuaItemRecord 'ITEM' was not initialized correctly"),
        "{err}"
    );
}

#[tokio::test]
async fn an_element_record_bound_before_its_item_record_failed_is_left_unadopted() {
    // The element's init ran first, so only `start` can report it. It must not
    // take the IOC down, and must not be adopted.
    let registry = offline();
    registry.declare_record("ITEM", "opcuaItem");
    let mut element = LongoutRecord::new(0);
    let device = bind(&registry, "EL", &mut element, "ITEM");

    registry.start();

    let binding = device.binding().expect("the element bound to an item");
    assert!(
        !binding.item.lock().is_adopted(),
        "no item record ever gave the item a node or a session"
    );
}

#[test]
fn an_element_record_asking_an_unmonitored_item_for_monitor_updates_is_refused() {
    let registry = offline();
    let mut item = OpcuaItemRecord::default();
    bind(&registry, "ITEM", &mut item, "S ns=2;s=Struct monitor=n");

    let err = refused(&registry, "ITEM monitor=y");
    assert!(
        err.contains("monitor=y requires link to monitored opcuaItemRecord (but ITEM is not)"),
        "{err}"
    );
    let mut element = LongoutRecord::new(0);
    bind(&registry, "EL2", &mut element, "ITEM monitor=n");
}

#[tokio::test]
async fn an_element_record_bound_before_its_unmonitored_item_record_is_not_served() {
    // The element's init ran first, so only `start` can refuse it.
    let mock = Arc::new(Mock::default());
    let registry = live(&mock);
    registry.declare_record("ITEM", "opcuaItem");
    let mut element = LongoutRecord::new(0);
    let mut element_device = bind(&registry, "EL", &mut element, "ITEM monitor=y");
    let mut item = OpcuaItemRecord::default();
    bind(&registry, "ITEM", &mut item, "S ns=2;s=Struct monitor=n");
    let leaf = leaf_of(&mut item);
    registry.start();
    settled(&mock, &leaf).await;

    // The item is up, but the element is not on it.
    element.put_field("VAL", EpicsValue::Long(5)).unwrap();
    element.process().unwrap();
    element_device.write(&mut element).unwrap();
    assert_eq!(
        element_device.last_alarm(),
        Some(DeviceAlarm {
            stat: 9,
            sevr: 3,
            msg: ""
        })
    );
}

// -------------------------------------------------------------------- the actions

#[tokio::test]
async fn a_put_to_read_reads_the_node() {
    let mock = Arc::new(Mock::default());
    let registry = live(&mock);
    let mut record = OpcuaItemRecord::default();
    let mut device = bind(&registry, "ITEM", &mut record, "S ns=2;s=Struct monitor=n");
    let leaf = leaf_of(&mut record);
    registry.start();
    settled(&mock, &leaf).await;
    let reads = mock.calls.lock().reads.len();

    put(&mut record, "READ", EpicsValue::Char(1));
    process(&mut device, &mut record);

    until(|| mock.calls.lock().reads.len() > reads).await;
}

#[tokio::test]
async fn a_put_to_write_sends_what_the_elements_wrote() {
    let mock = Arc::new(Mock::default());
    let registry = live(&mock);
    let mut item = OpcuaItemRecord::default();
    let mut item_device = bind(&registry, "ITEM", &mut item, "S ns=2;s=Struct monitor=n");
    // An element of the item: its value goes out inside the item's write, and it
    // asks for no write of its own.
    let mut element = LongoutRecord::new(0);
    let mut element_device = bind(&registry, "EL", &mut element, "ITEM monitor=n");
    let leaf = leaf_of(&mut item);
    registry.start();
    settled(&mock, &leaf).await;

    element.put_field("VAL", EpicsValue::Long(7)).unwrap();
    element.process().unwrap();
    element_device
        .write(&mut element)
        .expect("the value is set");
    assert!(mock.calls.lock().writes.is_empty(), "the element waits");

    put(&mut item, "WRITE", EpicsValue::Char(1));
    process(&mut item_device, &mut item);

    until(|| !mock.calls.lock().writes.is_empty()).await;
    let writes = mock.calls.lock().writes.clone();
    assert_eq!(writes[0].len(), 1);
    assert_eq!(
        writes[0][0].value.value,
        Some(Variant::Int32(7)),
        "the element's value, in the type the node last delivered"
    );
}

#[tokio::test]
async fn defactn_write_makes_a_bare_process_a_write() {
    let mock = Arc::new(Mock::default());
    let registry = live(&mock);
    let mut item = OpcuaItemRecord::default();
    // menuDefAction: read, write.
    item.defactn = 1;
    let mut item_device = bind(&registry, "ITEM", &mut item, "S ns=2;s=Struct monitor=n");
    let mut element = LongoutRecord::new(0);
    let mut element_device = bind(&registry, "EL", &mut element, "ITEM monitor=n");
    let leaf = leaf_of(&mut item);
    registry.start();
    settled(&mock, &leaf).await;

    element.put_field("VAL", EpicsValue::Long(3)).unwrap();
    element.process().unwrap();
    element_device
        .write(&mut element)
        .expect("the value is set");

    // A put to VAL — no reason of its own, so DEFACTN decides.
    put(&mut item, "VAL", EpicsValue::ULong(0));
    process(&mut item_device, &mut item);

    until(|| !mock.calls.lock().writes.is_empty()).await;
}

#[tokio::test]
async fn woc_immediate_sends_what_the_elements_have_already_written() {
    let mock = Arc::new(Mock::default());
    let registry = live(&mock);
    let mut item = OpcuaItemRecord::default();
    let mut item_device = bind(&registry, "ITEM", &mut item, "S ns=2;s=Struct monitor=n");
    let mut element = LongoutRecord::new(0);
    let mut element_device = bind(&registry, "EL", &mut element, "ITEM monitor=n");
    let leaf = leaf_of(&mut item);
    registry.start();
    settled(&mock, &leaf).await;

    element.put_field("VAL", EpicsValue::Long(9)).unwrap();
    element.process().unwrap();
    element_device
        .write(&mut element)
        .expect("the value is set");
    assert!(mock.calls.lock().writes.is_empty(), "WOC is still manual");

    // Switching WOC to immediate sends the dirty element there and then — the
    // item asks its own record to process for a write (`requestWriteIfDirty`),
    // and that request is the update its pulse's pass pops.
    put(&mut item, "WOC", EpicsValue::Enum(1));
    pulse(&mut item_device, &mut item);

    until(|| !mock.calls.lock().writes.is_empty()).await;
}

#[tokio::test]
async fn woc_immediate_with_nothing_dirty_sends_nothing() {
    let mock = Arc::new(Mock::default());
    let registry = live(&mock);
    let mut item = OpcuaItemRecord::default();
    let mut item_device = bind(&registry, "ITEM", &mut item, "S ns=2;s=Struct monitor=n");
    let mut element = LongoutRecord::new(0);
    bind(&registry, "EL", &mut element, "ITEM monitor=n");
    let leaf = leaf_of(&mut item);
    registry.start();
    settled(&mock, &leaf).await;

    put(&mut item, "WOC", EpicsValue::Enum(1));
    assert!(
        leaf.lock().pop().is_none(),
        "no element has written, so the item asks for no write"
    );

    // The bare process that follows is the default action, a read — not a write.
    process(&mut item_device, &mut item);
    assert!(mock.calls.lock().writes.is_empty());
}
