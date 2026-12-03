//! `devAiHeidND261.c` — the `asyn ai HeidND261` device support for the
//! Heidenhain ND261 display unit.
//!
//! Per-record, as in C: each process queues one request whose callback writes
//! `^B\n`, sets the input EOS to `\n\n`, reads the reply and re-enters the
//! record. A failed or short read leaves VAL at 99999 with UDF set.

pub mod protocol;

use std::sync::{Arc, Mutex};

use epics_rs::asyn::adapter::parse_asyn_link;
use epics_rs::asyn::error::{AsynError, AsynStatus};
use epics_rs::asyn::manager::PortManager;
use epics_rs::asyn::port::QueuePriority;
use epics_rs::asyn::port_handle::{PortHandle, QueueOutcome};
use epics_rs::asyn::request::{CellBody, OctetReadOp, PortCalls, RequestCell, RequestOp, Unrun};
use epics_rs::asyn::trace::TraceMask;
use epics_rs::asyn::user::{AsynUser, timeout_from_secs};
use epics_rs::base::error::CaResult;
use epics_rs::base::runtime::log::errlog_vprintf;
use epics_rs::base::server::database::DeviceDoneSource;
use epics_rs::base::server::device_support::{
    DeviceAlarm, DeviceInitOutcome, DeviceReadOutcome, DeviceSupport, DeviceUdf, ReadStart,
};
use epics_rs::base::server::ioc_app::DeviceSupportContext;
use epics_rs::base::server::record::{Record, ScanType};
use epics_rs::base::types::EpicsValue;

use crate::{Reentry, Refused, Unconnected};
use protocol::{INVALID_VALUE, NCHAR, READ_COMMAND, TERM, parse_position};

/// The `device(ai,INST_IO,devAiHeidND261,…)` line of `ipSupport.dbd`.
pub const DTYP: &str = "asyn ai HeidND261";

/// The address C's `connectDevice(pasynUser, port, 0)` binds.
const ADDR: i32 = 0;

/// `pPvt->timeout`, seconds (`devAiHeidND261.c:102`).
const TIMEOUT: f64 = 1.0;

/// Dynamic device-support factory for `devAiHeidND261`. The link is parsed in
/// `init`, where C's `init_record` parses it.
pub fn device_support_factory()
-> impl Fn(&DeviceSupportContext) -> Option<Box<dyn DeviceSupport>> + Send + Sync + 'static {
    |ctx: &DeviceSupportContext| {
        (ctx.record_type == "ai" && ctx.dtyp == DTYP)
            .then(|| Box::new(DevHeidNd261::new(ctx.inp)) as Box<dyn DeviceSupport>)
    }
}

/// What `devAiHeidND261Callback` leaves in `devAiHeidND261Pvt`.
#[derive(Default)]
struct Exchange {
    /// `inbuf[0..nread]`.
    read: Vec<u8>,
    /// `pPvt->status`, the read's.
    status: i32,
}

/// The queued request's body — `devAiHeidND261Callback`.
struct Job {
    handle: PortHandle,
    exchange: Mutex<Exchange>,
    reentry: Reentry,
}

fn user() -> AsynUser {
    AsynUser::new(0)
        .with_addr(ADDR)
        .with_timeout_opt(timeout_from_secs(TIMEOUT))
}

impl CellBody for Job {
    /// The write's and `setInputEos`'s statuses are discarded: C overwrites
    /// the first with the read's and never reads the second.
    fn process(&self, port: &mut dyn PortCalls) {
        let data = READ_COMMAND.to_vec();
        let _ = port.call(&mut RequestOp::OctetWrite { data }, user());
        let eos = TERM.to_vec();
        let _ = port.call(&mut RequestOp::SetInputEos { eos }, user());
        let (read, status) = port
            .octet_read(OctetReadOp::Read { buf_size: NCHAR }, user())
            .into_parts();
        let mut ex = self.exchange.lock().unwrap();
        ex.read = read;
        ex.status = status.map_or_else(|e| e.c_status_code(), |()| 0);
        drop(ex);
        self.reentry.end();
    }

    /// No `timeoutUser`, so only a port shutting down with the request queued
    /// lands here; the pass completes as a failed read.
    fn unrun(&self, why: Unrun) {
        let mut ex = self.exchange.lock().unwrap();
        ex.read.clear();
        ex.status = match why {
            Unrun::Refused(e) => e.c_status_code(),
            _ => AsynStatus::Error as i32,
        };
        drop(ex);
        self.reentry.end();
    }

    /// `process` and `unrun` end the pass.
    fn done(self: Arc<Self>) {}

    /// `createAsynUser(devAiHeidND261Callback, 0)`.
    fn timeout_user(&self) -> bool {
        false
    }
}

/// `init_record`'s `bad:` arm after a failed asynManager call: the line its
/// `asynPrint` writes on the still unconnected asynUser (devAiHeidND261.c:144),
/// then `pact = 1`.
fn bad(name: &str, message: &str) -> DeviceInitOutcome {
    PortManager::global().trace_manager().print(
        None,
        None,
        0,
        TraceMask::ERROR,
        format_args!("{name} asynManager error {message}\n"),
    );
    DeviceInitOutcome::dead()
}

struct Live {
    job: Arc<Job>,
    cell: Arc<RequestCell>,
}

pub struct DevHeidNd261 {
    link: String,
    /// C `pr->name`.
    name: String,
    live: Option<Live>,
}

impl DevHeidNd261 {
    pub fn new(link: &str) -> Self {
        Self {
            link: link.to_owned(),
            name: String::new(),
            live: None,
        }
    }

    fn refused(&self) -> Option<Refused> {
        self.live.as_ref().and_then(|l| l.job.reentry.refused())
    }

    /// `completeIO`.
    fn complete(&mut self, record: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
        let Some(live) = self.live.as_ref() else {
            return Ok(DeviceReadOutcome::ok());
        };
        let position = {
            let ex = live.job.exchange.lock().unwrap();
            if ex.status == 0 {
                parse_position(&ex.read)
            } else {
                None
            }
        };
        Ok(match position {
            Some(v) => {
                record.put_field("VAL", EpicsValue::Double(v))?;
                DeviceReadOutcome::computed(DeviceUdf::Defined)
            }
            None => {
                record.put_field("VAL", EpicsValue::Double(INVALID_VALUE))?;
                DeviceReadOutcome::no_value(DeviceUdf::Undefined)
            }
        })
    }
}

impl DeviceSupport for DevHeidNd261 {
    fn dtyp(&self) -> &str {
        DTYP
    }

    fn holds_dpvt(&self) -> bool {
        self.live.is_some()
    }

    fn set_record_info(&mut self, name: &str, _scan: ScanType) {
        self.name = name.to_owned();
    }

    /// C `init_record`. Every refusal is its `bad:` arm, `pr->pact = 1`.
    fn init(&mut self, _record: &mut dyn Record) -> CaResult<DeviceInitOutcome> {
        let name = self.name.clone();
        let link = match parse_asyn_link(&self.link) {
            Ok(link) => link,
            Err(e) => {
                let message = match e {
                    AsynError::InvalidLinkSyntax(m) => m,
                    other => other.to_string(),
                };
                errlog_vprintf(format_args!(
                    "devAiHeidND261::init {name} bad link {message}\n"
                ));
                return Ok(bad(&name, &message));
            }
        };
        let handle = match crate::connect_octet(&link.port_name, ADDR) {
            Ok(handle) => handle,
            Err(Unconnected::Device(message)) => return Ok(bad(&name, &message)),
            Err(Unconnected::NoOctet) => return Ok(DeviceInitOutcome::dead()),
        };
        let trace = |args: std::fmt::Arguments<'_>| {
            handle.trace().print(
                Some(handle.port_name()),
                Some(ADDR),
                0,
                TraceMask::IO_DEVICE,
                args,
            );
        };
        let term = String::from_utf8_lossy(TERM);
        trace(format_args!("devAiHeidND261 {name} term = '{term}'\n"));
        // C prints the double timeout with `%d` and the int nchar with `%s`;
        // the values are what it meant.
        trace(format_args!("   timeout = {}\n", TIMEOUT as i32));
        trace(format_args!("   format = %lf\n"));
        trace(format_args!("   nchar = {NCHAR}\n"));
        let job = Arc::new(Job {
            handle: handle.clone(),
            exchange: Mutex::new(Exchange::default()),
            reentry: Reentry::default(),
        });
        let cell = handle.new_cell(job.clone());
        self.live = Some(Live { job, cell });
        Ok(DeviceInitOutcome::ok())
    }

    /// `io` with `pact == 0`.
    fn read_begin(
        &mut self,
        _record: &mut dyn Record,
        done: &DeviceDoneSource<'_>,
    ) -> CaResult<ReadStart> {
        let Some(live) = self.live.as_ref().filter(|_| !done.pact()) else {
            return Ok(ReadStart::Synchronous);
        };
        let user = AsynUser::new(0)
            .with_addr(ADDR)
            .with_priority(QueuePriority::Low);
        Ok(
            match live
                .job
                .reentry
                .queue(&live.job.handle, &live.cell, &user, done, false)
            {
                Ok(QueueOutcome::Queued) => ReadStart::Pending,
                Ok(QueueOutcome::Ran) | Err(_) => ReadStart::Synchronous,
            },
        )
    }

    fn read(&mut self, record: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
        if self.refused().is_some() {
            return Ok(DeviceReadOutcome::failed());
        }
        self.complete(record)
    }

    fn write(&mut self, _record: &mut dyn Record) -> CaResult<()> {
        Ok(())
    }

    fn last_alarm(&self) -> Option<DeviceAlarm<'_>> {
        self.refused().map(Refused::alarm)
    }
}

#[cfg(test)]
mod tests {
    use epics_rs::asyn::error::AsynResult;
    use epics_rs::asyn::interpose::EomReason;
    use epics_rs::asyn::request::{OctetRead, RequestResult};
    use epics_rs::base::server::records::ai::AiRecord;

    use super::*;

    fn live_dev(port: &str) -> DevHeidNd261 {
        use epics_rs::asyn::drivers::ip_port::DrvAsynIPPort;
        use epics_rs::asyn::manager::{PortManager, claim_port_driver};
        use epics_rs::asyn::port::PortDriver;
        use epics_rs::asyn::registry::open_owner;

        let mut driver = DrvAsynIPPort::new(port, "127.0.0.1:1").unwrap();
        driver.base_mut().init_auto_connect(false);
        let runtime = PortManager::new()
            .register_port(claim_port_driver(port).unwrap(), driver, &open_owner())
            .unwrap();
        let handle = runtime.port_handle().clone();
        std::mem::forget(runtime);
        let job = Arc::new(Job {
            handle: handle.clone(),
            exchange: Mutex::new(Exchange::default()),
            reentry: Reentry::default(),
        });
        let mut dev = DevHeidNd261::new("");
        dev.live = Some(Live {
            cell: handle.new_cell(job.clone()),
            job,
        });
        dev
    }

    /// A port that logs each op and answers a read with `reply`, or fails it.
    struct Wire {
        log: Vec<String>,
        reply: Option<Vec<u8>>,
    }

    impl PortCalls for Wire {
        fn call(&mut self, op: &mut RequestOp, _user: AsynUser) -> AsynResult<RequestResult> {
            self.log.push(match &*op {
                RequestOp::SetInputEos { eos } => format!("ieos {eos:?}"),
                RequestOp::OctetWrite { data } => format!("write {data:?}"),
                RequestOp::OctetRead { buf_size, .. } => format!("read {buf_size}"),
                other => format!("{other:?}"),
            });
            match (op, &self.reply) {
                (RequestOp::OctetRead { .. }, Some(reply)) => Ok(RequestResult::octet_read(
                    OctetRead::new(reply.clone(), EomReason::empty(), Ok(())),
                    reply.len(),
                )),
                (RequestOp::OctetRead { .. }, None) => Err(AsynError::Status {
                    status: AsynStatus::Timeout,
                    message: "timeout".into(),
                }),
                _ => Ok(RequestResult::write_ok()),
            }
        }
    }

    fn run(reply: Option<&[u8]>, port: &str) -> (Wire, AiRecord, DeviceReadOutcome) {
        let mut dev = live_dev(port);
        let mut wire = Wire {
            log: Vec::new(),
            reply: reply.map(<[u8]>::to_vec),
        };
        dev.live.as_ref().unwrap().job.process(&mut wire);
        let mut rec = AiRecord::default();
        let out = dev.read(&mut rec).unwrap();
        (wire, rec, out)
    }

    /// The callback: `^B\n`, then `setInputEos("\n\n")`, then an 18-byte read.
    #[test]
    fn the_callback_writes_then_sets_its_input_eos_then_reads() {
        let (wire, rec, out) = run(Some(b"- 0012.3456 mm"), "ND261_OK");
        assert_eq!(wire.log, ["write [2, 10]", "ieos [10, 10]", "read 18"]);
        assert_eq!(rec.val, -12.3456);
        assert!(out.did_compute());
        assert_eq!(out.udf(), DeviceUdf::Defined);
    }

    /// `completeIO`'s failure arm: VAL 99999, UDF 1, return -1.
    #[test]
    fn a_failed_or_short_read_is_99999_and_undefined() {
        for (reply, port) in [(None, "ND261_TMO"), (Some(&b"+ 12.3"[..]), "ND261_SHORT")] {
            let (_, rec, out) = run(reply, port);
            assert_eq!(rec.val, INVALID_VALUE, "{port}");
            assert!(out.status.read_failed(), "{port}");
            assert_eq!(out.udf(), DeviceUdf::Undefined, "{port}");
        }
    }

    #[test]
    fn the_factory_serves_only_its_ai() {
        let factory = device_support_factory();
        let ctx = |record_type, dtyp| DeviceSupportContext {
            record_type,
            dtyp,
            inp: "@asyn(P)",
            out: "",
        };
        assert!(factory(&ctx("ai", DTYP)).is_some());
        assert!(factory(&ctx("ao", DTYP)).is_none());
        assert!(factory(&ctx("ai", "asyn MPC")).is_none());
    }

    fn init_traced(link: &str, name: &str) -> (DeviceInitOutcome, String) {
        use epics_rs::asyn::trace::TraceFile;

        let path = std::env::temp_dir().join(format!("nd261-{name}-{}", std::process::id()));
        let file = std::fs::File::create(&path).unwrap();
        let trace = PortManager::global().trace_manager().clone();
        trace.set_trace_file(None, TraceFile::File(Arc::new(Mutex::new(file))));
        let mut dev = DevHeidNd261::new(link);
        dev.set_record_info(name, ScanType::Passive);
        let outcome = dev.init(&mut AiRecord::default()).unwrap();
        trace.set_trace_file(None, TraceFile::Stderr);
        let log = std::fs::read_to_string(&path).unwrap();
        let _ = std::fs::remove_file(&path);
        (outcome, log)
    }

    /// `init_record`'s `bad:` arm prints the failed `connectDevice`'s or
    /// `parseLink`'s errorMessage (devAiHeidND261.c:141-145) before
    /// `pact = 1`.
    #[test]
    fn a_failed_connect_or_link_prints_the_asyn_manager_error() {
        let (outcome, log) = init_traced("@asyn(ND261_NO_SUCH_PORT 0)", "R:np");
        assert_eq!(outcome, DeviceInitOutcome::dead());
        assert!(
            log.trim_end().ends_with(
                "R:np asynManager error asynManager:connectDevice port ND261_NO_SUCH_PORT not found"
            ),
            "{log:?}"
        );
        let message = match parse_asyn_link("not a link") {
            Err(AsynError::InvalidLinkSyntax(m)) => m,
            other => panic!("{other:?}"),
        };
        let (outcome, log) = init_traced("not a link", "R:bl");
        assert_eq!(outcome, DeviceInitOutcome::dead());
        assert!(
            log.trim_end()
                .ends_with(&format!("R:bl asynManager error {message}")),
            "{log:?}"
        );
    }

    /// A port without `asynOctet` fails `findInterface` with asynSuccess:
    /// `bad:` prints nothing and sets `pact = 1` (devAiHeidND261.c:122-123).
    #[test]
    fn a_port_without_octet_kills_the_record_silently() {
        crate::no_octet_port("ND261_INT32_ONLY");
        let (outcome, log) = init_traced("@asyn(ND261_INT32_ONLY 0)", "R:i32");
        assert_eq!(outcome, DeviceInitOutcome::dead());
        assert_eq!(log, "");
    }
}
