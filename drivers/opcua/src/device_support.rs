//! Device support for the standard record types (`devOpcua.cpp`).
//!
//! # How a record processes
//!
//! The C runs every OPC UA operation asynchronously: the record's `process`
//! sets `PACT`, asks the client to read or write, and the client later calls
//! back into `dbProcess` with a `ProcessReason` it stashed in the connector,
//! completing the record.
//!
//! **Framework gap.** `epics_rs`'s `DeviceSupport` cannot signal asynchronous
//! completion — `read`/`write` return their result there and then, and
//! `RecordProcessResult::AsyncPending` is reachable from *record* support only.
//! So the record is never left `PACT`.
//!
//! What replaces it: the driver owns each record's update queue and keeps a
//! pulse on the record's I/O Intr channel while an update is queued
//! ([`Leaf::pop`](crate::item::Leaf::pop) pulses again when it leaves one
//! behind). The pulse is what processes the record
//! ([`DeviceSupport::io_intr_scan_independent`] is `true`, so it fires
//! whatever the record's `SCAN`), and the framework runs that pass
//! as a driver-callback cycle. On an output record that cycle reads in place of
//! writing ([`OpcuaDevice::output_callback_readback`]), as the C write dsets pop
//! the update in place of writing it (`devOpcua.cpp:418-435`). So the two
//! directions split cleanly:
//!
//! * [`OpcuaDevice::read`] on the pass an update's pulse brought — deliver the
//!   update. This is the C's `pcon->reason != none` branch.
//! * [`OpcuaDevice::write`] — the record processed on its own (a put, a scan, a
//!   `.PROC`); send its value. This is the C's `reason == none` branch.
//!
//! The update the record pops carries the reason it is processing for, which
//! also removes the C's *second* copy of that reason (`RecordConnector::reason`,
//! set around `dbProcess` in `RecordConnector.cpp:56-77`, against the reason
//! already inside the queued update, `Update.h:45`): here the queue is the only
//! source.
//!
//! Deviation, in full: an input record that starts a read of its own (a periodic
//! scan, or a `.PROC`) does not stay `PACT` waiting for the value. It completes
//! at once with the value it already had, and the value that arrives processes it
//! again through the I/O Intr pulse. Every value still reaches the record, in
//! order, exactly once; what differs is that one extra process pass publishes the
//! unchanged value first, and that the record is not `ACTIVE` in between.

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::SystemTime;

use async_opcua::types::Variant;
use epics_rs::base::error::{CaError, CaResult, LinkRefusal};
use epics_rs::base::runtime::log::errlog_vprintf;
use epics_rs::base::runtime::sync::mpsc;
use epics_rs::base::server::database::AsyncDbHandle;
use epics_rs::base::server::device_support::{
    DeviceAlarm, DeviceInitOutcome, DeviceReadOutcome, DeviceSupport, DeviceUdf, IoIntrAction,
    PropertyPost,
};
use epics_rs::base::server::recgbl::alarm_status::{COMM_ALARM, READ_ALARM, WRITE_ALARM};
use epics_rs::base::server::record::{ProcessContext, RawReadback, Record, ScanType};
use epics_rs::base::types::{EpicsValue, WallTime};
use epics_rs::ca::server::ioc_app::DeviceSupportContext;

use crate::item::Action;
use crate::link::{Bini, InfoDefaults, RecordKind, parse_link};
use crate::queue::{ConnectionStatus, ProcessReason, Update};
use crate::record::OpcuaItemRecord;
use crate::registry::{Binding, Registry};
use crate::session::Priority;
use crate::value::{self, EnumChoices};

/// opcua_init's banner (devOpcua.cpp:128-135), the rs crate and client
/// library standing in for EPICS_OPCUA_* and Open62541.
pub const BANNER: &str = concat!(
    "OPC UA Client Device Support ",
    env!("CARGO_PKG_VERSION"),
    " (",
    env!("OPCUA_GIT_COMMIT"),
    "); using ",
    env!("OPCUA_CLIENT_API"),
    "\n"
);

/// `opcua_init(pass)` (devOpcua.cpp:123-141), every opcua dset's `init` but
/// devItemOpcua's: the banner on the first call of any of them.
pub fn opcua_init(_after: bool) {
    static BLURP: AtomicBool = AtomicBool::new(false);
    if !BLURP.swap(true, Ordering::SeqCst) {
        errlog_vprintf(format_args!("{BANNER}"));
    }
}

/// The DTYP every OPC UA record uses (`opcua.dbd`: `device(ai, INST_IO,
/// devAiOpcua, "OPCUA")`).
pub const DTYP: &str = "OPCUA";

/// INVALID — the severity the C device support raises on every failure
/// (`recGblSetSevr(prec, *_ALARM, INVALID_ALARM)`).
const INVALID: u16 = 3;
/// MINOR — an uncertain status code still carries a value
/// (`DataElementOpen62541Leaf.h:733-737`).
const MINOR: u16 = 1;

const MAX_STRING_SIZE: usize = 40;

/// How many state fields an mbbi/mbbo has (`NUMBER_OF_ENUM_CHOICES`,
/// `devOpcua.cpp:703`).
const ENUM_CHOICES: usize = 16;
const ENUM_VALUE_FIELDS: [&str; ENUM_CHOICES] = [
    "ZRVL", "ONVL", "TWVL", "THVL", "FRVL", "FVVL", "SXVL", "SVVL", "EIVL", "NIVL", "TEVL", "ELVL",
    "TVVL", "TTVL", "FTVL", "FFVL",
];
const ENUM_STRING_FIELDS: [&str; ENUM_CHOICES] = [
    "ZRST", "ONST", "TWST", "THST", "FRST", "FVST", "SXST", "SVST", "EIST", "NIST", "TEST", "ELST",
    "TVST", "TTST", "FTST", "FFST",
];
/// What the C parks in an unused state slot: "as invalid as possible"
/// (`devOpcua.cpp:725-727`). It must not be 0 — an incoming 0 would then match
/// the first unused slot instead of the state that really carries it.
const UNUSED_STATE_VALUE: u32 = u32::MAX;

/// How a record's fields map onto the node's value — the C's per-record `dset`
/// (`devOpcua.cpp:1349-1370`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Op {
    /// longin, longout — VAL as an `epicsInt32`.
    Int32,
    /// int64in, int64out — VAL as an `epicsInt64`.
    Int64,
    /// bi, mbbiDirect — RVAL as an `epicsUInt32`; the record converts it.
    UInt32Rval,
    /// bo — RVAL out; RVAL and VAL back.
    Bo,
    /// mbboDirect — RVAL out; RVAL, VAL and B0..B1F back.
    MbboDirect,
    /// mbbi, mbbo — RVAL (or VAL) plus the state table the server defines.
    Enum,
    /// ai, ao — VAL or RVAL, chosen by LINR.
    Analog,
    /// stringin, stringout — VAL as a 40-byte string.
    String,
    /// lsi, lso — VAL as a long string.
    LongString,
    /// waveform, aai, aao — VAL as an array, typed by FTVL.
    Array,
    /// opcuaItem — no value of its own; it reads or writes the whole node
    /// (`opcua_action_item`).
    Item,
}

impl Op {
    /// `(op, is_output)` for a record type, or `None` if the type has no OPC UA
    /// device support.
    fn of(record_type: &str) -> Option<(Op, bool)> {
        Some(match record_type {
            "longin" => (Op::Int32, false),
            "longout" => (Op::Int32, true),
            "int64in" => (Op::Int64, false),
            "int64out" => (Op::Int64, true),
            "bi" | "mbbiDirect" => (Op::UInt32Rval, false),
            "bo" => (Op::Bo, true),
            "mbboDirect" => (Op::MbboDirect, true),
            "mbbi" => (Op::Enum, false),
            "mbbo" => (Op::Enum, true),
            "ai" => (Op::Analog, false),
            "ao" => (Op::Analog, true),
            "stringin" => (Op::String, false),
            "stringout" => (Op::String, true),
            "lsi" => (Op::LongString, false),
            "lso" => (Op::LongString, true),
            "waveform" | "aai" => (Op::Array, false),
            "aao" => (Op::Array, true),
            // The item record has no value to write; its writes send what its
            // element records put into the item, so the framework must run its
            // *read* stage — which is the single `readwrite` entry the C's item
            // dset has (`SUPI(devItemOpcua, opcuaItem, item, action)`).
            "opcuaItem" => (Op::Item, false),
            _ => return None,
        })
    }
}

/// What an mbbi/mbbo's state table holds — the C's `SDEF` bits
/// (`devOpcua.cpp:705-707`).
///
/// The C reads `prec->sdef`, which the record sets when the database defines a
/// state string, and then adds two bits of its own to remember whether it has
/// checked for state *values* and whether any are defined. `epics_rs`'s mbbi/mbbo
/// keep their `sdef` private, so the same three facts are derived from the state
/// fields at `init` — which is what the C's `ENUM_VALUES_CHECKED` pass does too,
/// one field at a time.
#[derive(Debug, Default, Clone, Copy)]
struct EnumState {
    /// The database defined a state table (C: `prec->sdef != 0`) — a string or a
    /// value. The server's enumeration must not overwrite it.
    defined_by_db: bool,
    /// The database defined state *values* (C: `SDEF & ENUM_VALUES_DEFINED`), so
    /// RVAL — not VAL — is what goes out, and what the state index comes from.
    values_defined: bool,
    /// The server's enumeration has been written into the state table (C:
    /// `SDEF & ENUMS_BY_OPCUA`), so it is applied once, not on every value.
    from_server: bool,
}

pub struct OpcuaDevice {
    registry: Arc<Registry>,
    link_text: String,
    /// The record type the factory saw, declared to the registry at attach.
    record_type: String,
    record_name: String,
    op: Op,
    is_output: bool,
    bound: Option<Binding>,
    /// Pulses the record when an update is queued for it.
    notify: Option<mpsc::Receiver<()>>,
    /// The database the record is in, for the PROPERTY post its state
    /// table makes from inside a pass (`devOpcua.cpp:732`).
    db: Option<AsyncDbHandle>,
    info: HashMap<String, String>,
    enums: EnumState,
    /// The record's UDF at the start of this cycle — the ai smoothing needs it
    /// (`devOpcua.cpp:602`) and it is not a field the device can read.
    udf: bool,
    alarm: Option<(u16, u16)>,
    timestamp: Option<SystemTime>,
    /// This pass is the one an update's pulse brought. Only it pops: the C
    /// sets `reason` around that callback's own `dbProcess`
    /// (`RecordConnector.cpp:98-110`), so every other pass is `reason == none`.
    pulse_pass: bool,
}

impl OpcuaDevice {
    pub fn new(registry: Arc<Registry>, link_text: String, record_type: &str) -> Self {
        Self {
            registry,
            link_text,
            record_type: record_type.to_string(),
            record_name: String::new(),
            op: Op::Int32,
            is_output: false,
            bound: None,
            notify: None,
            db: None,
            info: HashMap::new(),
            enums: EnumState::default(),
            udf: true,
            alarm: None,
            timestamp: None,
            pulse_pass: false,
        }
    }

    fn bound(&self) -> CaResult<&Binding> {
        self.bound
            .as_ref()
            .ok_or_else(|| CaError::LinkError(format!("{}: link not bound", self.record_name)))
    }

    /// The item and the leaf this record's link bound to — the C's `prec->dpvt`.
    pub fn binding(&self) -> Option<&Binding> {
        self.bound.as_ref()
    }

    /// The update this pass takes: the next queued one on the pass its pulse
    /// brought, none on any other.
    fn take_update(&mut self) -> CaResult<Option<Update>> {
        if !std::mem::take(&mut self.pulse_pass) {
            return Ok(None);
        }
        Ok(self.bound()?.leaf.lock().pop())
    }

    /// The record wants a value it does not have: ask the session to read the
    /// node (the C's `pcon->requestOpcuaRead()`).
    fn request_read(&mut self) -> CaResult<DeviceReadOutcome> {
        let bound = self.bound()?;
        if bound.leaf.lock().state == ConnectionStatus::Down {
            self.alarm = Some((COMM_ALARM, INVALID));
        } else {
            bound.item.lock().request(Priority::Low, Action::Read);
        }
        // Nothing about the record's value changed on this pass, so its
        // conversion must not run again over an unchanged RVAL. The C's
        // `reason == none` branch never touches `prec->udf` either.
        Ok(DeviceReadOutcome::computed(DeviceUdf::Untouched))
    }

    /// Send whatever the item's element records have written into it (the C's
    /// `pcon->requestOpcuaWrite()` on an item record).
    fn request_write(&mut self) -> CaResult<()> {
        self.bound()?
            .item
            .lock()
            .request(Priority::Low, Action::Write);
        Ok(())
    }

    /// The `opcuaItem` record processes (`opcua_action_item`,
    /// `devOpcua.cpp:1265-1334`).
    ///
    /// The record has no value: it reads or writes the whole node, and shows
    /// what came of it in STATCODE/STATTEXT. Which action it takes is the reason
    /// it is processing for — a put to READ or WRITE ([`OpcuaItemRecord::special`]),
    /// an update the item queued for it, or, for a process with no reason at all
    /// (a put to VAL, a scan, a `.PROC`), DEFACTN.
    fn item_action(&mut self, record: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
        let rec = item_record(record, &self.record_name)?;
        // A put to READ/WRITE processes the record itself, so its reason takes
        // this pass; an update stays queued for the pass its own pulse brings.
        let ordered = rec.take_pending();
        let default_reason = rec.default_reason();
        let reason = match ordered {
            Some(reason) => reason,
            None => match self.take_update()? {
                Some(update) => update.reason,
                None => ProcessReason::None,
            },
        };

        let state = self.bound()?.leaf.lock().state;
        // The C returns 1 — leaving UDF set — for the three failures, and 0 for
        // everything else, including a request refused because the session is
        // down (`devOpcua.cpp:1271-1310` against `opcuaItemRecord.cpp:158-166`).
        let mut ok = true;
        if reason == ProcessReason::ConnectionLoss {
            self.alarm = Some((COMM_ALARM, INVALID));
            ok = false;
        } else if state == ConnectionStatus::Down {
            self.alarm = Some((COMM_ALARM, INVALID));
        } else {
            match reason {
                ProcessReason::ReadFailure => {
                    self.alarm = Some((READ_ALARM, INVALID));
                    ok = false;
                }
                ProcessReason::WriteFailure => {
                    self.alarm = Some((WRITE_ALARM, INVALID));
                    ok = false;
                }
                ProcessReason::ReadRequest => {
                    self.request_read()?;
                }
                ProcessReason::WriteRequest => self.request_write()?,
                // No reason of its own: DEFACTN says what to do.
                ProcessReason::None => match default_reason {
                    ProcessReason::WriteRequest => self.request_write()?,
                    _ => {
                        self.request_read()?;
                    }
                },
                // A value, or a write that completed — the item's status is all
                // the item record takes from it.
                _ => {}
            }
        }

        let (status, timestamp) = {
            let item = self.bound()?.item.lock();
            (item.last_status, item.last_timestamp)
        };
        self.timestamp = timestamp;
        let rec = item_record(record, &self.record_name)?;
        rec.set_acted(ok);
        rec.statcode = status.bits();
        rec.stattext = status.to_string().as_str().into();
        // UDF belongs to the record here: `opcua_action_item` never writes it,
        // the record support's `readwrite` wrapper clears it on dset success
        // (`opcuaItemRecord.cpp:159-162`) — which is what `set_acted` ports.
        Ok(DeviceReadOutcome::computed(DeviceUdf::Untouched))
    }

    /// The record's value goes to the server (`opcua_write_*`, the
    /// `reason == none || writeRequest` branch).
    fn send(&mut self, record: &mut dyn Record) -> CaResult<()> {
        let bound = self.bound()?;
        let (state, incoming, choices, linked_to_item) = {
            let leaf = bound.leaf.lock();
            (
                leaf.state,
                leaf.incoming.clone(),
                leaf.choices.clone(),
                leaf.link.linked_to_item,
            )
        };
        match state {
            ConnectionStatus::Down => {
                self.alarm = Some((COMM_ALARM, INVALID));
                return Ok(());
            }
            // The initial read is still on its way; the record's value must not
            // overtake it (`devOpcua.cpp:425`).
            ConnectionStatus::InitialRead => return Ok(()),
            _ => {}
        }

        // The node's type is the type of the value it last delivered — the C
        // switches on `typeKindOf(incomingData)` inside every `writeScalar`.
        let incoming = incoming.unwrap_or(Variant::Empty);
        let outgoing = match self.outgoing_value(record, &incoming, choices.as_deref()) {
            Ok(v) => v,
            Err(e) => {
                e.log(&self.record_name);
                self.alarm = Some((WRITE_ALARM, INVALID));
                return Ok(());
            }
        };

        {
            let mut leaf = bound.leaf.lock();
            leaf.outgoing = Some(outgoing);
            leaf.dirty = true;
        }
        // Only a record with an item of its own writes it; an element leaves
        // that to its opcuaItem record (`devOpcua.cpp:428`).
        if linked_to_item && matches!(state, ConnectionStatus::Up | ConnectionStatus::InitialWrite)
        {
            bound.item.lock().request(Priority::Low, Action::Write);
        }
        Ok(())
    }

    /// Build the value to send out of the record's fields.
    fn outgoing_value(
        &self,
        record: &mut dyn Record,
        incoming: &Variant,
        choices: Option<&EnumChoices>,
    ) -> Result<Variant, Failure> {
        let err = Failure::from;
        match self.op {
            Op::Int32 => value::write_scalar(long(record, "VAL")?, incoming, choices).map_err(err),
            Op::Int64 => value::write_scalar(int64(record, "VAL")?, incoming, choices).map_err(err),
            // bo, mbboDirect and an mbbo whose state values the database defined
            // all send RVAL; an mbbo without state values sends VAL, the state
            // index itself (`devOpcua.cpp:793-799`).
            Op::Bo | Op::MbboDirect | Op::UInt32Rval => {
                value::write_scalar(ulong(record, "RVAL")?, incoming, choices).map_err(err)
            }
            Op::Enum => {
                if self.enums.values_defined {
                    value::write_scalar(ulong(record, "RVAL")?, incoming, choices).map_err(err)
                } else {
                    value::write_scalar(u32::from(enum_index(record, "VAL")?), incoming, choices)
                        .map_err(err)
                }
            }
            // ao sends VAL when it does not convert, RVAL when it does
            // (`devOpcua.cpp:641-648`).
            Op::Analog => {
                if no_conversion(record) {
                    value::write_scalar(double(record, "VAL")?, incoming, choices).map_err(err)
                } else {
                    value::write_scalar(long(record, "RVAL")?, incoming, choices).map_err(err)
                }
            }
            Op::String => {
                value::write_string(&string(record, "VAL")?, incoming, choices).map_err(err)
            }
            Op::LongString => {
                value::write_string(&long_string(record)?, incoming, choices).map_err(err)
            }
            Op::Array => outgoing_array(record, incoming, choices).map_err(err),
            Op::Item => Err("the item record has no value of its own".to_string().into()),
        }
    }

    /// What the C leaf overload that pops this record's updates does to
    /// `prec->udf` on a pop that delivers no usable value: the generic scalar
    /// template clears it before even looking at the update's reason
    /// (`DataElementOpen62541Leaf.h:718`), so every failure — readFailure,
    /// connectionLoss, a bad status, an unconvertible value, even a popped
    /// write completion — still says "defined"; the string and array overloads
    /// only write it when a value actually lands
    /// (`DataElementOpen62541Leaf.cpp:436`, `:581`, `:675`).
    fn popped_udf(&self) -> DeviceUdf {
        match self.op {
            Op::Int32
            | Op::Int64
            | Op::UInt32Rval
            | Op::Bo
            | Op::MbboDirect
            | Op::Enum
            | Op::Analog => DeviceUdf::Defined,
            Op::String | Op::LongString | Op::Array | Op::Item => DeviceUdf::Untouched,
        }
    }

    /// Hand a raw value to the record's own inverse conversion (MASK, SHFT,
    /// the state table, the breakpoint table); `udf` is what an applied
    /// readback makes of UDF. A raw the record refuses leaves VAL as it is
    /// and UDF as the pop set it: the C skips `val = value; udf = isnan(val)`
    /// when `cvtRawToEngBpt` fails (`devOpcua.cpp:676-687`).
    fn raw_readback(
        &self,
        record: &mut dyn Record,
        raw: u32,
        udf: impl FnOnce(&dyn Record) -> DeviceUdf,
    ) -> Result<DeviceReadOutcome, String> {
        match record.apply_raw_readback(raw as i32) {
            RawReadback::Applied => Ok(DeviceReadOutcome::computed(udf(record))),
            RawReadback::Rejected => Ok(DeviceReadOutcome::computed(self.popped_udf())),
            RawReadback::Declined => Err("the record has no raw readback".to_string()),
        }
    }

    /// One update the record popped.
    fn deliver(&mut self, update: Update, record: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
        self.timestamp = Some(update.timestamp);

        match update.reason {
            ProcessReason::ReadFailure => {
                self.alarm = Some((READ_ALARM, INVALID));
                Ok(DeviceReadOutcome::computed(self.popped_udf()))
            }
            ProcessReason::WriteFailure => {
                self.alarm = Some((WRITE_ALARM, INVALID));
                Ok(DeviceReadOutcome::computed(self.popped_udf()))
            }
            ProcessReason::ConnectionLoss => {
                self.alarm = Some((COMM_ALARM, INVALID));
                Ok(DeviceReadOutcome::computed(self.popped_udf()))
            }
            // The write reached the server; nothing about the record changes.
            ProcessReason::WriteComplete => Ok(DeviceReadOutcome::computed(self.popped_udf())),
            // `bini=write`: the item is asking the record to send its own value.
            ProcessReason::WriteRequest => {
                if self.is_output {
                    self.send(record)?;
                }
                // The C's `reason == writeRequest` arm is the write branch of
                // the write dset — it requests the write and pops nothing.
                Ok(DeviceReadOutcome::computed(DeviceUdf::Untouched))
            }
            // The item record's READ asks for a fresh value.
            //
            // The C treats a `readRequest` on an *output* record as incoming
            // data: `opcua_write_*` falls through to its read branch, which pops
            // an update that a read request never queued (`devOpcua.cpp:891`,
            // `:783`). Here it does what it says — request the read; the value
            // the server returns reaches the record through the normal
            // `readComplete` path.
            ProcessReason::ReadRequest | ProcessReason::None => self.request_read(),
            ProcessReason::IncomingData | ProcessReason::ReadComplete => {
                self.take_value(update, record)
            }
        }
    }

    /// A value from the server lands in the record.
    fn take_value(
        &mut self,
        update: Update,
        record: &mut dyn Record,
    ) -> CaResult<DeviceReadOutcome> {
        // A bad status carries no value (`DataElementOpen62541Leaf.h:730-734`).
        if update.status.is_bad() {
            self.alarm = Some((READ_ALARM, INVALID));
            return Ok(DeviceReadOutcome::computed(self.popped_udf()));
        }
        let Some(data) = update.data else {
            self.alarm = Some((READ_ALARM, INVALID));
            return Ok(DeviceReadOutcome::computed(self.popped_udf()));
        };
        if update.status.is_uncertain() {
            self.alarm = Some((READ_ALARM, MINOR));
        }

        let choices = self.bound()?.leaf.lock().choices.clone();
        match self.store(&data, choices.as_deref(), record) {
            Ok(outcome) => Ok(outcome),
            Err(e) => {
                e.log(&self.record_name);
                self.alarm = Some((READ_ALARM, INVALID));
                // The C clears UDF even on a failed conversion: the scalar
                // template cleared it at the pop and the array overload clears
                // it right after its failed type switch
                // (`DataElementOpen62541Leaf.cpp:581` — the FTVL=CHAR overload,
                // `:675`, does not, a per-FTVL split not visible here); only
                // the string overload writes it on success alone (`:436`).
                let udf = match self.op {
                    Op::String | Op::LongString | Op::Item => DeviceUdf::Untouched,
                    _ => DeviceUdf::Defined,
                };
                Ok(DeviceReadOutcome::computed(udf))
            }
        }
    }

    /// Convert one value into the record's fields.
    fn store(
        &mut self,
        data: &Variant,
        choices: Option<&EnumChoices>,
        record: &mut dyn Record,
    ) -> Result<DeviceReadOutcome, Failure> {
        match self.op {
            Op::Int32 => {
                let v: i32 = value::read_scalar(data, choices)?;
                put(record, "VAL", EpicsValue::Long(v))?;
                Ok(DeviceReadOutcome::computed(DeviceUdf::Defined))
            }
            Op::Int64 => {
                let v: i64 = value::read_scalar(data, choices)?;
                put(record, "VAL", EpicsValue::Int64(v))?;
                Ok(DeviceReadOutcome::computed(DeviceUdf::Defined))
            }
            // bi's ZSV/OSV and mbbiDirect's bits come out of the record's own
            // RVAL -> VAL conversion, which is what `ok()` asks it to run.
            Op::UInt32Rval => {
                let v: u32 = value::read_scalar(data, choices)?;
                put(record, "RVAL", EpicsValue::ULong(v))?;
                Ok(DeviceReadOutcome::ok())
            }
            // An output record inverts its own forward conversion: MASK, SHFT,
            // the state table and the breakpoint table all live in the record,
            // and `apply_raw_readback` is the framework's entry into them
            // (`record_trait.rs:533-549`; C `processBo`/`processMbbo`).
            Op::Bo | Op::MbboDirect => {
                let v: u32 = value::read_scalar(data, choices)?;
                Ok(self.raw_readback(record, v, |_| DeviceUdf::Defined)?)
            }
            Op::Enum => self.store_enum(data, choices, record),
            Op::Analog => self.store_analog(data, choices, record),
            // Byte data may fill all MAX_STRING_SIZE bytes in C, leaving VAL
            // with no NUL (`DataElementOpen62541Leaf.cpp:408`); not copied.
            Op::String => {
                let v = value::read_string(data, choices, MAX_STRING_SIZE)?;
                put(record, "VAL", EpicsValue::String(truncate(&v, 39).into()))?;
                Ok(DeviceReadOutcome::computed(DeviceUdf::Defined))
            }
            // lsi/lso clamp the string to SIZV themselves and set LEN from it.
            Op::LongString => {
                let sizv = usize::try_from(long(record, "SIZV")?).unwrap_or(0);
                let v = value::read_string(data, choices, sizv)?;
                put(record, "VAL", EpicsValue::CharArray(v.into()))?;
                Ok(DeviceReadOutcome::computed(DeviceUdf::Defined))
            }
            Op::Array => {
                store_array(data, choices, record)?;
                Ok(DeviceReadOutcome::computed(DeviceUdf::Defined))
            }
            // The item record takes no value from the node — its elements do.
            Op::Item => Ok(DeviceReadOutcome::computed(DeviceUdf::Untouched)),
        }
    }

    /// mbbi/mbbo (`opcua_read_enum`, and the read branch of `opcua_write_enum`).
    fn store_enum(
        &mut self,
        data: &Variant,
        choices: Option<&EnumChoices>,
        record: &mut dyn Record,
    ) -> Result<DeviceReadOutcome, Failure> {
        let raw: u32 = value::read_scalar(data, choices)?;
        self.update_enum_infos(choices, record)?;

        if !self.enums.values_defined {
            // Without state values the raw value *is* the state index: the C
            // returns 2 ("don't convert") and sets both fields
            // (`devOpcua.cpp:766-770`, `:823-828`). mbbo masks and shifts RVAL
            // in place first (`:813-816`); mbbi does not.
            let raw = if self.is_output {
                (raw & ulong(record, "MASK")?)
                    .checked_shr(ulong(record, "SHFT")?)
                    .unwrap_or(0)
            } else {
                raw
            };
            put(record, "RVAL", EpicsValue::ULong(raw))?;
            let index = u16::try_from(raw).unwrap_or(u16::MAX);
            put(record, "VAL", EpicsValue::Enum(index))?;
            return Ok(DeviceReadOutcome::computed(DeviceUdf::Defined));
        }
        if self.is_output {
            // The dset masks (`devOpcua.cpp:813`) over the MASK [`init_mask`]
            // installed; the record's readback does the shift and the state
            // lookup the C spells out inline (`devOpcua.cpp:814-826`).
            //
            // Deviation: the C shifts `prec->rval` down *in place* before the
            // lookup (`devOpcua.cpp:816`), leaving RVAL holding the shifted
            // value until the record's next forward conversion rebuilds it. Here
            // RVAL keeps the masked raw.
            let masked = raw & ulong(record, "MASK")?;
            Ok(self.raw_readback(record, masked, |_| DeviceUdf::Defined)?)
        } else {
            // mbbi converts RVAL itself: mask, shift, state lookup
            // (`mbbiRecord.c::convert`).
            put(record, "RVAL", EpicsValue::ULong(raw))?;
            Ok(DeviceReadOutcome::ok())
        }
    }

    /// Write the server's enumeration into the record's state table, once
    /// (`updateEnumInfos`, `devOpcua.cpp:709-744`).
    ///
    /// The C applies it on the *initial read* only, and only when the database
    /// left the state table empty. Which connection state a record is in when it
    /// processes is no longer observable here — the item advances the state when
    /// it queues the update, not when the record pops it — so the equivalent gate
    /// is that the server's enumeration is applied at most once, and only to a
    /// record whose database definition left the table empty.
    ///
    /// The C posts the new table with `db_post_events(..., DBE_PROPERTY)` from
    /// inside `process`, ahead of the record's own posts.
    fn update_enum_infos(
        &mut self,
        choices: Option<&EnumChoices>,
        record: &mut dyn Record,
    ) -> Result<(), String> {
        let Some(choices) = choices else {
            return Ok(());
        };
        if self.enums.defined_by_db || self.enums.from_server {
            return Ok(());
        }

        let mut posts: Vec<(String, EpicsValue)> = Vec::new();
        for (i, (value, name)) in choices.iter().take(ENUM_CHOICES).enumerate() {
            posts.push((ENUM_VALUE_FIELDS[i].to_string(), EpicsValue::ULong(*value)));
            posts.push((
                ENUM_STRING_FIELDS[i].to_string(),
                EpicsValue::String(truncate(name.as_bytes(), 25).into()),
            ));
        }
        // Clear the slots the server does not use, so no stale string shows and
        // no unused slot can match an incoming value.
        for i in choices.len().min(ENUM_CHOICES)..ENUM_CHOICES {
            posts.push((
                ENUM_VALUE_FIELDS[i].to_string(),
                EpicsValue::ULong(UNUSED_STATE_VALUE),
            ));
            posts.push((
                ENUM_STRING_FIELDS[i].to_string(),
                EpicsValue::String(String::new().into()),
            ));
        }

        for (field, value) in &posts {
            put(record, field, value.clone())?;
        }
        // The record derives "this state table is defined" (`sdef`, which is
        // what makes its RVAL -> VAL conversion a state lookup) only at init
        // and from a put's `special()`; C sets `sdef` here itself
        // (`devOpcua.cpp:714-716`).
        record.state_table_written();
        self.enums.from_server = true;
        self.enums.values_defined = true;
        // This pass holds the record, so the post is owed to the hold and
        // runs as this dset call returns, before the record body.
        if let Some(db) = &self.db {
            db.run_io_intr_callback_with(&self.record_name, |held| {
                let _ = held.put_property(PropertyPost {
                    writes: Vec::new(),
                    post_field: "VAL".to_string(),
                });
                IoIntrAction::Skip
            });
        }
        Ok(())
    }

    /// ai/ao (`opcua_read_analog`, and the read branch of `opcua_write_analog`).
    fn store_analog(
        &mut self,
        data: &Variant,
        choices: Option<&EnumChoices>,
        record: &mut dyn Record,
    ) -> Result<DeviceReadOutcome, Failure> {
        let converts = !no_conversion(record);

        if self.is_output {
            // ao inverts its forward conversion inside the record: ROFF,
            // ASLO/AOFF, ESLO/EOFF or the breakpoint table
            // (`devOpcua.cpp:659-680` == `AoRecord::convert_readback`). Without
            // conversion it is the plain ASLO/AOFF scaling
            // (`apply_float64_readback`).
            // `prec->udf = std::isnan(prec->val)` (`devOpcua.cpp:686`), over
            // the VAL the record's readback just rebuilt.
            let udf = |record: &dyn Record| {
                if double(record, "VAL").is_ok_and(f64::is_nan) {
                    DeviceUdf::Undefined
                } else {
                    DeviceUdf::Defined
                }
            };
            if converts {
                let raw: i32 = value::read_scalar(data, choices)?;
                return Ok(self.raw_readback(record, raw as u32, udf)?);
            }
            let v: f64 = value::read_scalar(data, choices)?;
            if !record.apply_float64_readback(v) {
                return Err("the record has no float64 readback".to_string().into());
            }
            return Ok(DeviceReadOutcome::computed(udf(record)));
        }

        if converts {
            // RVAL, and the record's LINR conversion turns it into VAL.
            let raw: i32 = value::read_scalar(data, choices)?;
            put(record, "RVAL", EpicsValue::Long(raw))?;
            return Ok(DeviceReadOutcome::ok());
        }

        // ai with LINR = NO CONVERSION: the device applies ASLO/AOFF and the
        // smoothing itself and hands the record a finished VAL
        // (`devOpcua.cpp:595-611`). The record's own no-conversion path would
        // route the value through RVAL, an `epicsInt32`, and lose its fraction.
        let mut v: f64 = value::read_scalar(data, choices)?;
        let aslo = double(record, "ASLO").unwrap_or(0.0);
        let aoff = double(record, "AOFF").unwrap_or(0.0);
        if aslo != 0.0 {
            v *= aslo;
        }
        v += aoff;

        let smoo = double(record, "SMOO").unwrap_or(0.0);
        let old = double(record, "VAL").unwrap_or(f64::NAN);
        let value = if smoo == 0.0 || self.udf || !old.is_finite() {
            v
        } else {
            old * smoo + v * (1.0 - smoo)
        };
        // `prec->udf = 0` (`devOpcua.cpp:607`).
        put(record, "VAL", EpicsValue::Double(value))?;
        Ok(DeviceReadOutcome::computed(DeviceUdf::Defined))
    }

    /// C `init_record` for this record: parse and bind its link.
    fn bind_link(&mut self, record: &mut dyn Record) -> CaResult<DeviceInitOutcome> {
        let record_type = record.record_type();
        let (op, is_output) = Op::of(record_type).ok_or_else(|| {
            CaError::LinkError(format!(
                "{}: record type '{record_type}' has no OPC UA device support",
                self.record_name
            ))
        })?;
        self.op = op;
        self.is_output = is_output;

        let kind = RecordKind {
            is_output,
            is_item_record: op == Op::Item,
        };
        let defaults = InfoDefaults::from_info(&self.info);
        let link = parse_link(
            &self.record_name,
            &self.link_text,
            kind,
            &defaults,
            &*self.registry,
        )
        .map_err(|e| CaError::LinkError(format!("{}: {e}", self.record_name)))?;

        let names = (
            link.session().unwrap_or_default().to_string(),
            link.subscription().unwrap_or_default().to_string(),
            link.bini,
        );

        let (notify_tx, notify_rx) = mpsc::channel(1);
        let binding = self
            .registry
            .bind(&self.record_name, record_type, link, notify_tx)
            .map_err(|e| CaError::LinkError(format!("{}: {e}", self.record_name)))?;
        self.bound = Some(binding.clone());
        self.notify = Some(notify_rx);

        if op == Op::Item {
            // The C's `init_record`: the item record shows the session and the
            // subscription its link named, takes the link's `bini` unless the
            // database set one of its own, and keeps the item in `dpvt`
            // (`opcuaItemRecord.cpp:56-71`).
            let (session, subscription, bini) = names;
            let item_record = item_record(record, &self.record_name)?;
            item_record.sess = session.as_str().into();
            item_record.subs = subscription.as_str().into();
            if item_record.bini == 0 {
                item_record.bini = bini_index(bini);
            }
            item_record.attach(binding);
        }

        init_mask(record).map_err(|e| CaError::LinkError(format!("{}: {e}", self.record_name)))?;

        if self.op == Op::Enum {
            let values_defined = ENUM_VALUE_FIELDS
                .iter()
                .any(|f| ulong(record, f).is_ok_and(|v| v != 0));
            let strings_defined = ENUM_STRING_FIELDS
                .iter()
                .any(|f| string(record, f).is_ok_and(|s| !s.is_empty()));
            self.enums = EnumState {
                defined_by_db: values_defined || strings_defined,
                values_defined,
                from_server: false,
            };
        }
        // devOpcua.cpp:94-97: every output dset's init returns 2.
        if self.is_output {
            return Ok(DeviceInitOutcome::DoNotConvert(DeviceUdf::Untouched));
        }
        Ok(DeviceInitOutcome::ok())
    }
}

impl DeviceSupport for OpcuaDevice {
    fn dtyp(&self) -> &str {
        DTYP
    }

    /// `opcua_del_record` (`devOpcua.cpp:111-116`): changing an OPCUA link
    /// is not supported, so every device-link put is refused with the link
    /// as it was.
    fn del_record(&mut self) -> Result<(), LinkRefusal> {
        Err(LinkRefusal::del_record("devOpcua"))
    }

    // Every C++ init failure is a `CATCH()` that returns an `S_*` status
    // (`devOpcua.cpp:106-108`), never touching pact — the record scans on:
    // the `Err` shape, kept by every `?` below.
    fn init(&mut self, record: &mut dyn Record) -> CaResult<DeviceInitOutcome> {
        let outcome = self.bind_link(record);
        if outcome.is_err() && record.record_type() == "opcuaItem" {
            self.registry.item_record_failed(&self.record_name);
        }
        outcome
    }

    fn set_record_info(&mut self, name: &str, _scan: ScanType) {
        self.record_name = name.to_string();
        self.registry.declare_record(name, &self.record_type);
    }

    fn apply_record_info(&mut self, info: &HashMap<String, String>) {
        self.info = info.clone();
    }

    fn set_process_context(&mut self, ctx: &ProcessContext) {
        self.udf = ctx.udf != 0;
    }

    fn bind_database(&mut self, db: AsyncDbHandle) {
        self.db = Some(db);
    }

    fn io_intr_receiver(&mut self) -> Option<mpsc::Receiver<()>> {
        self.notify.take()
    }

    /// Every update reaches its record whatever the record's SCAN — the C
    /// processes it from a `callbackRequest` (`RecordConnector.cpp:88-113`),
    /// which does not consult the scan list either.
    fn io_intr_scan_independent(&self) -> bool {
        true
    }

    /// That `callbackRequest` is not `scanIoRequest`: `iocPause` does not
    /// stop it, so a pulse that lands while paused is a pass then. Dropping
    /// it would leave an update queued with no pulse to take it.
    fn io_intr_processes_directly(&self) -> bool {
        true
    }

    /// The pass an update's pulse runs takes the update into an output record
    /// and writes nothing: the C write dsets pop it in place of writing
    /// (`devOpcua.cpp:418-435`).
    fn output_callback_readback(&self) -> bool {
        self.is_output
    }

    fn arm_readback_callback(&mut self) -> DeviceUdf {
        self.pulse_pass = true;
        DeviceUdf::Untouched
    }

    fn reconcile_readback_callback(&mut self) {
        // Still set: the pass never reached `read` and its update is queued.
        if std::mem::take(&mut self.pulse_pass)
            && let Some(bound) = &self.bound
        {
            bound.leaf.lock().owe_wake();
        }
    }

    fn read(&mut self, record: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
        self.alarm = None;
        if self.op == Op::Item {
            return self.item_action(record);
        }
        match self.take_update()? {
            Some(update) => self.deliver(update, record),
            // An output reads only on a pulse's pass. No pop, so nothing said
            // about UDF (the C leaf returns 1 untouched on an empty queue).
            None if self.is_output => Ok(DeviceReadOutcome::computed(DeviceUdf::Untouched)),
            // The C's `reason == none` on an input record: start a read.
            None => self.request_read(),
        }
    }

    fn write(&mut self, record: &mut dyn Record) -> CaResult<()> {
        self.alarm = None;
        self.send(record)
    }

    fn last_alarm(&self) -> Option<DeviceAlarm<'_>> {
        let (stat, sevr) = self.alarm?;
        Some(DeviceAlarm {
            stat,
            sevr,
            msg: "",
        })
    }

    fn last_timestamp(&self) -> Option<WallTime> {
        self.timestamp.map(WallTime::from)
    }
}

// ------------------------------------------------------------------ record fields

/// The `opcuaItem` record behind a `&mut dyn Record` — the C reads the same
/// fields straight off `prec`, having been given the concrete record type by its
/// `dset`.
fn item_record<'a>(record: &'a mut dyn Record, name: &str) -> CaResult<&'a mut OpcuaItemRecord> {
    record
        .as_any_mut()
        .and_then(|any| any.downcast_mut::<OpcuaItemRecord>())
        .ok_or_else(|| CaError::LinkError(format!("{name}: not an opcuaItem record")))
}

/// The `menuBini` index of a link's `bini` option — the two are the same menu
/// (`opcuaItemRecord.dbd:8-12`, `linkParser.cpp` `LinkOptionBini`).
fn bini_index(bini: Bini) -> u16 {
    match bini {
        Bini::Read => 0,
        Bini::Ignore => 1,
        Bini::Write => 2,
    }
}

/// Install the MASK the mbb* conversions run over (`opcua_init_mask_read` and
/// `opcua_init_mask_write`, `devOpcua.cpp:143-157`, which the C wires into the
/// mbbi, mbbo, mbbiDirect and mbboDirect dsets).
///
/// The record's own init derives an unshifted `MASK = (1 << NOBT) - 1`
/// (`mbboRecord.c:136-137`), which is 0 when the database left NOBT out. This
/// widens that to every bit and shifts the window to where SHFT says the node's
/// value sits. The framework runs `init_record` before the device's `init`
/// (`ioc_builder.rs:305-364`) — the same order as the C — so what is installed
/// here is what the record converts with.
fn init_mask(record: &mut dyn Record) -> Result<(), String> {
    if !matches!(
        record.record_type(),
        "mbbi" | "mbbo" | "mbbiDirect" | "mbboDirect"
    ) {
        return Ok(());
    }
    let nobt = match field(record, "NOBT")? {
        EpicsValue::UShort(v) => u32::from(v),
        EpicsValue::Short(v) => v as u32,
        other => return Err(format!("NOBT is not a short ({other:?})")),
    };
    let mask = if nobt == 0 {
        u32::MAX
    } else {
        ulong(record, "MASK")?
    };
    let shft = ulong(record, "SHFT")?;
    let mask = mask.checked_shl(shft).unwrap_or(0);
    put(record, "MASK", EpicsValue::ULong(mask))
}

fn put(record: &mut dyn Record, name: &str, value: EpicsValue) -> Result<(), String> {
    record
        .put_field(name, value)
        .map_err(|e| format!("cannot set {name}: {e}"))
}

fn field(record: &dyn Record, name: &str) -> Result<EpicsValue, String> {
    record
        .get_field(name)
        .ok_or_else(|| format!("the record has no {name} field"))
}

fn long(record: &dyn Record, name: &str) -> Result<i32, String> {
    match field(record, name)? {
        EpicsValue::Long(v) => Ok(v),
        EpicsValue::ULong(v) => Ok(v as i32),
        EpicsValue::Short(v) => Ok(i32::from(v)),
        EpicsValue::UShort(v) => Ok(i32::from(v)),
        EpicsValue::Enum(v) => Ok(i32::from(v)),
        other => Err(format!("{name} is not an integer ({other:?})")),
    }
}

fn int64(record: &dyn Record, name: &str) -> Result<i64, String> {
    match field(record, name)? {
        EpicsValue::Int64(v) => Ok(v),
        EpicsValue::Long(v) => Ok(i64::from(v)),
        other => Err(format!("{name} is not a 64-bit integer ({other:?})")),
    }
}

fn ulong(record: &dyn Record, name: &str) -> Result<u32, String> {
    match field(record, name)? {
        EpicsValue::ULong(v) => Ok(v),
        EpicsValue::Long(v) => Ok(v as u32),
        EpicsValue::UShort(v) => Ok(u32::from(v)),
        EpicsValue::Enum(v) => Ok(u32::from(v)),
        other => Err(format!("{name} is not an unsigned integer ({other:?})")),
    }
}

fn short(record: &dyn Record, name: &str) -> Result<i16, String> {
    match field(record, name)? {
        EpicsValue::Short(v) => Ok(v),
        EpicsValue::UShort(v) => Ok(v as i16),
        EpicsValue::Enum(v) => Ok(v as i16),
        other => Err(format!("{name} is not a short ({other:?})")),
    }
}

fn double(record: &dyn Record, name: &str) -> Result<f64, String> {
    match field(record, name)? {
        EpicsValue::Double(v) => Ok(v),
        EpicsValue::Float(v) => Ok(f64::from(v)),
        EpicsValue::Long(v) => Ok(f64::from(v)),
        other => Err(format!("{name} is not a number ({other:?})")),
    }
}

fn enum_index(record: &dyn Record, name: &str) -> Result<u16, String> {
    match field(record, name)? {
        EpicsValue::Enum(v) => Ok(v),
        EpicsValue::EnumWithChoices { index, .. } => Ok(index),
        EpicsValue::Short(v) => Ok(v as u16),
        EpicsValue::Long(v) => Ok(v as u16),
        other => Err(format!("{name} is not a state index ({other:?})")),
    }
}

fn string(record: &dyn Record, name: &str) -> Result<String, String> {
    match field(record, name)? {
        EpicsValue::String(s) => Ok(s.to_string()),
        other => Err(format!("{name} is not a string ({other:?})")),
    }
}

/// lsi/lso hold their value as bytes, LEN long.
fn long_string(record: &dyn Record) -> Result<String, String> {
    match field(record, "VAL")? {
        EpicsValue::CharArray(bytes) | EpicsValue::UCharArray(bytes) => {
            let end = bytes.iter().position(|b| *b == 0).unwrap_or(bytes.len());
            Ok(String::from_utf8_lossy(&bytes[..end]).into_owned())
        }
        EpicsValue::String(s) => Ok(s.to_string()),
        other => Err(format!("VAL is not a long string ({other:?})")),
    }
}

/// LINR = 0 is `menuConvertNO_CONVERSION`.
fn no_conversion(record: &dyn Record) -> bool {
    short(record, "LINR").unwrap_or(0) == 0
}

/// EPICS field sizes are byte counts, and the C copies that many bytes even
/// when the last character is cut in half (`DataElementOpen62541Leaf.cpp:427-431`).
fn truncate(s: &[u8], max: usize) -> &[u8] {
    &s[..s.len().min(max)]
}

// ------------------------------------------------------------------------ arrays

/// The record's VAL keeps its element type (its FTVL), so an incoming array is
/// converted to exactly that type — the C picks the `readArray<T>` overload from
/// FTVL (`devOpcua.cpp:1083-1134`).
fn store_array(
    data: &Variant,
    choices: Option<&EnumChoices>,
    record: &mut dyn Record,
) -> Result<(), Failure> {
    let nelm = usize::try_from(long(record, "NELM").unwrap_or(0)).unwrap_or(0);
    let current = field(record, "VAL")?;

    let value = match current {
        // FTVL = CHAR is always the long-string read (`devOpcua.cpp:1084-1087`).
        EpicsValue::CharArray(_) => {
            EpicsValue::CharArray(value::read_string(data, choices, nelm)?.into())
        }
        // FTVL = UCHAR is the `epicsUInt8` overload: a ByteString's raw bytes
        // or a Byte/Boolean array (`DataElementOpen62541Leaf.cpp:652-662`).
        EpicsValue::UCharArray(_) => {
            EpicsValue::UCharArray(clamp(value::read_array_u8(data)?, nelm).into())
        }
        EpicsValue::ShortArray(_) => {
            EpicsValue::ShortArray(clamp(value::read_array::<i16>(data)?, nelm).into())
        }
        EpicsValue::UShortArray(_) => {
            EpicsValue::UShortArray(clamp(value::read_array::<u16>(data)?, nelm).into())
        }
        EpicsValue::LongArray(_) => {
            EpicsValue::LongArray(clamp(value::read_array::<i32>(data)?, nelm).into())
        }
        EpicsValue::ULongArray(_) => {
            EpicsValue::ULongArray(clamp(value::read_array::<u32>(data)?, nelm).into())
        }
        EpicsValue::Int64Array(_) => {
            EpicsValue::Int64Array(clamp(value::read_array::<i64>(data)?, nelm).into())
        }
        EpicsValue::UInt64Array(_) => {
            EpicsValue::UInt64Array(clamp(value::read_array::<u64>(data)?, nelm).into())
        }
        EpicsValue::FloatArray(_) => {
            EpicsValue::FloatArray(clamp(value::read_array::<f32>(data)?, nelm).into())
        }
        EpicsValue::DoubleArray(_) => {
            EpicsValue::DoubleArray(clamp(value::read_array::<f64>(data)?, nelm).into())
        }
        EpicsValue::StringArray(_) => EpicsValue::StringArray(
            clamp(value::read_string_array(data, MAX_STRING_SIZE)?, nelm)
                .into_iter()
                .map(Into::into)
                .collect(),
        ),
        other => return Err(format!("VAL is not an array ({other:?})").into()),
    };
    Ok(put(record, "VAL", value)?)
}

/// VAL comes back NORD elements long, which is exactly what the C sends
/// (`writeArray(prec->bptr, prec->nord)`).
fn outgoing_array(
    record: &mut dyn Record,
    incoming: &Variant,
    choices: Option<&EnumChoices>,
) -> value::WriteResult {
    let current = record.get_field("VAL").unwrap_or(EpicsValue::Long(0));
    match current {
        // FTVL = CHAR is always the long-string write (`devOpcua.cpp:1162-1164`).
        EpicsValue::CharArray(v) => {
            let end = v.iter().position(|b| *b == 0).unwrap_or(v.len());
            value::write_string(&String::from_utf8_lossy(&v[..end]), incoming, choices)
        }
        // `writeArray<epicsUInt8>` (`DataElementOpen62541Leaf.cpp:1238-1252`).
        EpicsValue::UCharArray(v) => value::write_array_u8(&v, incoming),
        EpicsValue::ShortArray(v) => value::write_array(&v, incoming),
        EpicsValue::UShortArray(v) => value::write_array(&v, incoming),
        EpicsValue::LongArray(v) => value::write_array(&v, incoming),
        EpicsValue::ULongArray(v) => value::write_array(&v, incoming),
        EpicsValue::Int64Array(v) => value::write_array(&v, incoming),
        EpicsValue::UInt64Array(v) => value::write_array(&v, incoming),
        EpicsValue::FloatArray(v) => value::write_array(&v, incoming),
        EpicsValue::DoubleArray(v) => value::write_array(&v, incoming),
        EpicsValue::StringArray(v) => {
            let strings: Vec<String> = v.iter().map(|s| s.to_string()).collect();
            value::write_string_array(&strings, incoming)
        }
        other => Err(value::WriteError::Unsupported {
            from: format!("{other:?}"),
            to: value::type_name(incoming),
            text: None,
        }),
    }
}

/// Why a record pass could not move its value: the C's conversion lines, or
/// one line of the record's own.
struct Failure(Vec<String>);

impl Failure {
    /// Each line behind the record name, as the C's `errlogPrintf("%s : ...")`.
    fn log(&self, record: &str) {
        for line in &self.0 {
            errlog_vprintf(format_args!("{record} : {line}\n"));
        }
    }
}

impl From<String> for Failure {
    fn from(line: String) -> Self {
        Failure(vec![line])
    }
}

impl From<value::ReadError> for Failure {
    fn from(e: value::ReadError) -> Self {
        Failure(e.lines())
    }
}

impl From<value::WriteError> for Failure {
    fn from(e: value::WriteError) -> Self {
        Failure(e.lines())
    }
}

fn clamp<T>(mut v: Vec<T>, nelm: usize) -> Vec<T> {
    if nelm > 0 && v.len() > nelm {
        v.truncate(nelm);
    }
    v
}

// -------------------------------------------------------------------- the factory

/// The device-support factory the IOC registers for DTYP `OPCUA`.
pub fn factory(
    registry: Arc<Registry>,
) -> impl Fn(&DeviceSupportContext) -> Option<Box<dyn DeviceSupport>> + Send + Sync + 'static {
    move |ctx: &DeviceSupportContext| {
        if ctx.dtyp != DTYP {
            return None;
        }
        let raw = if ctx.inp.is_empty() { ctx.out } else { ctx.inp };
        // The link text is the db field verbatim, so an INST_IO link still
        // carries its leading '@'.
        let link_text = raw.strip_prefix('@').unwrap_or(raw).trim();
        Some(Box::new(OpcuaDevice::new(
            registry.clone(),
            link_text.to_string(),
            ctx.record_type,
        )) as Box<dyn DeviceSupport>)
    }
}
