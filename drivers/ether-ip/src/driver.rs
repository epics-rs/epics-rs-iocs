//! The scan-list / PLC driver layer -- port of `drvEtherIP.c`.
//!
//! One scan thread per PLC. Each PLC owns a set of scan lists (one per scan
//! period); each list owns the tags scanned at that period. A scan pass packs
//! as many tag reads/writes as fit under the transfer-buffer limit into one CIP
//! MultiRequest, sends it, and fans the results back out to the tags.

use epics_libcom_rs::runtime::time::duration_from_secs;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use parking_lot::Mutex;
use tokio::sync::mpsc::Sender;

use crate::cip::{self, CipType, ParsedTag};
use crate::connection::{Connection, EipError};
use crate::encap::{self, ETHERIP_PORT};
use chrono::TimeZone;
use epics_libcom_rs::cfmt::CFloat;
use epics_rs::base::runtime::log::errlog_vprintf;
use epics_rs::base::server::database::{AsyncDbHandle, DeviceDone};
use epics_rs::base::server::ioc_app::InitHookState;

/// `EIP_TIMEOUT` -- default connect / response timeout.
pub const DEFAULT_TIMEOUT_MS: u32 = 5000;

/// `epicsThreadSleepQuantum()` on POSIX: one clock tick, 1/100 s.
const SLEEP_QUANTUM: f64 = 0.01;

/// `EIP_MIN_TIMEOUT` -- the idle delay when no scan list is due.
const MIN_TIMEOUT: Duration = Duration::from_millis(100);

/// Seconds between the UNIX epoch and the EPICS epoch (1990-01-01).
const EPICS_EPOCH_OFFSET: f64 = 631_152_000.0;

// ---------------------------------------------------------------------------
// Global driver options (the iocsh knobs)
// ---------------------------------------------------------------------------

/// `EIP_timeout` (ms).
pub static TIMEOUT_MS: AtomicU32 = AtomicU32::new(DEFAULT_TIMEOUT_MS);
/// `EIP_buffer_limit`.
pub static BUFFER_LIMIT: AtomicU32 = AtomicU32::new(encap::DEFAULT_BUFFER_LIMIT as u32);
/// `drvEtherIP_default_rate` (seconds), as f64 bits.
static DEFAULT_RATE_BITS: AtomicU64 = AtomicU64::new(0);

/// `drvEtherIP_default_rate`.
pub fn default_rate() -> f64 {
    f64::from_bits(DEFAULT_RATE_BITS.load(Ordering::Relaxed))
}

pub fn set_default_rate(secs: f64) {
    DEFAULT_RATE_BITS.store(secs.to_bits(), Ordering::Relaxed);
}

fn timeout() -> Duration {
    Duration::from_millis(TIMEOUT_MS.load(Ordering::Relaxed) as u64)
}

// ---------------------------------------------------------------------------
// Tags
// ---------------------------------------------------------------------------

/// The mutable half of a tag, guarded by one lock (C `TagInfo.data_lock`).
#[derive(Default)]
pub struct TagData {
    /// Raw `[type][data]`, exactly as the PLC returned it.
    pub buf: Vec<u8>,
    /// 0 means "no valid value" -- the record goes INVALID.
    pub valid_data_size: usize,
    /// Device support asked for a write; the next scan pass performs it.
    pub do_write: bool,
    /// A write for this tag is in flight in the current scan pass.
    pub is_writing: bool,
    /// How many writes the scan has taken from `do_write`; a write staged
    /// now rides the next one.
    writes_taken: u64,
    /// Round-trip time of the transfer this tag last took part in.
    pub transfer_time: f64,
    /// Sizes learned from the probe read at connect time; 0 = unusable tag.
    pub r_request: usize,
    pub r_response: usize,
    pub w_request: usize,
    pub w_response: usize,
}

impl TagData {
    pub fn has_value(&self) -> bool {
        self.valid_data_size > 0
    }

    /// The scan's half of the write handshake: take a staged write, and
    /// name the write transfer this pass sends, if it sends one.
    fn take_write(&mut self) -> Option<u64> {
        if self.do_write {
            self.do_write = false;
            self.is_writing = true;
            self.writes_taken += 1;
        }
        self.is_writing.then_some(self.writes_taken)
    }
}

/// What a transfer does for one bound record: C's `TagCallback`.
pub enum OnTransfer {
    /// An input's `scan_callback`: an I/O Intr pulse.
    Pulse,
    /// An output's `check_*_callback`, run on the scan thread under the
    /// record's lock; nothing without a database.
    Check(Option<(AsyncDbHandle, String)>),
}

/// A bound record's end of a tag's callbacks.
pub struct Listener {
    /// An input's pulse. An output never sends on it: it only keeps the I/O
    /// Intr list C files every record on (devEtherIP.c:1202), unposted.
    tx: Sender<()>,
    on_transfer: OnTransfer,
    /// Set by the transfer that runs the check: one that took the listener
    /// list before a device-link put removed this listener runs nothing of
    /// the device bound since. C walks the list under `plc->lock`, which
    /// the removal takes.
    fired: AtomicBool,
    write: Mutex<WriteSlot>,
}

/// A bound record's write, from its staging to the pass that ends it.
#[derive(Default)]
enum WriteSlot {
    #[default]
    Idle,
    /// The record is PACT on it until the PLC answers `carrier`, the
    /// write transfer that sends it.
    Pending { done: DeviceDone, carrier: u64 },
    /// Ended by a failed [`WriteEnd`]; its completion pass takes this.
    Failed,
}

/// Which pending writes a tag's callback ends.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum WriteEnd {
    /// A read's: it sent no staged write, so it ends none.
    Read,
    /// Write transfer `seq`'s: it ends every write it or an earlier one
    /// sent, with WRITE_ALARM unless the PLC took it.
    Write { seq: u64, taken: bool },
    /// `invalidate_tags`'s: every write, sent or not, with WRITE_ALARM.
    Dropped,
}

impl Listener {
    /// Whether a transfer is running this listener's check, consumed.
    pub fn take_fired(&self) -> bool {
        self.fired.swap(false, Ordering::AcqRel)
    }

    /// Hold the record PACT on its staged write until write transfer
    /// `carrier`, from [`TagInfo::request_write`], ends it.
    pub fn stage_write(&self, done: DeviceDone, carrier: u64) {
        *self.write.lock() = WriteSlot::Pending { done, carrier };
    }

    /// Whether the record is PACT on a staged write.
    pub fn write_pending(&self) -> bool {
        matches!(*self.write.lock(), WriteSlot::Pending { .. })
    }

    /// Take the pending write `end` ends, leaving `Failed` for its
    /// completion pass when it failed.
    fn end_write(&self, end: WriteEnd) -> Option<DeviceDone> {
        let mut write = self.write.lock();
        let failed = match (&*write, end) {
            (WriteSlot::Pending { carrier, .. }, WriteEnd::Write { seq, taken })
                if *carrier <= seq =>
            {
                !taken
            }
            (WriteSlot::Pending { .. }, WriteEnd::Dropped) => true,
            _ => return None,
        };
        let after = if failed {
            WriteSlot::Failed
        } else {
            WriteSlot::Idle
        };
        match std::mem::replace(&mut *write, after) {
            WriteSlot::Pending { done, .. } => Some(done),
            _ => None,
        }
    }

    /// Whether the write whose completion pass is running failed, consumed.
    pub fn take_failed_write(&self) -> bool {
        let mut write = self.write.lock();
        let failed = matches!(*write, WriteSlot::Failed);
        if failed {
            *write = WriteSlot::Idle;
        }
        failed
    }
}

pub struct TagInfo {
    pub string_tag: String,
    pub tag: ParsedTag,
    /// How many elements to request; grows as records register interest.
    pub elements: Mutex<usize>,
    pub data: Mutex<TagData>,
    /// One per bound record (C `TagInfo.callbacks`).
    listeners: Mutex<Vec<Arc<Listener>>>,
    /// The stats of the list this tag lives in -- the statistics device
    /// support reads them through the tag (C `TagInfo.scanlist`).
    /// Swapped when `add_tag` moves the tag to a faster list.
    list_stats: Mutex<Arc<Mutex<ListStats>>>,
}

impl TagInfo {
    /// The stats of the list this tag lives in -- the statistics device
    /// support reads them through the tag (C `TagInfo.scanlist`).
    pub fn list_stats(&self) -> Arc<Mutex<ListStats>> {
        self.list_stats.lock().clone()
    }

    /// C's callback loop after every transfer (drvEtherIP.c:819-823): a
    /// record whose write `end` ends finishes that write's cycle (`if
    /// (rec->pact) process`), an output runs its check here, an input gets
    /// an I/O Intr pulse. C ends a PACT write on any callback of its tag,
    /// so a read in flight when the write was staged ends it unsent.
    ///
    /// The list is copied first: a check takes the record's lock, under
    /// which a device-link put adds and removes listeners. Every caller is a
    /// scan thread or `drvEtherIP_restart`'s, holding no lock set, so a
    /// pending write ends here, as C's does, and no full band can refuse it.
    pub(crate) fn notify(&self, end: WriteEnd) {
        let listeners = self.listeners.lock().clone();
        for l in &listeners {
            if let Some(done) = l.end_write(end) {
                done.complete_now();
                continue;
            }
            match &l.on_transfer {
                OnTransfer::Check(Some((db, record))) => {
                    l.fired.store(true, Ordering::Release);
                    db.run_io_intr_callback(record);
                }
                OnTransfer::Check(None) => {}
                // Never blocks: a full channel already has a pending pulse,
                // and the record reads the *current* value when it
                // processes, so coalescing is correct.
                OnTransfer::Pulse => {
                    let _ = l.tx.try_send(());
                }
            }
        }
    }

    /// One scan transfer of this tag, as `process_scan_list` runs it: the
    /// staged write, which the PLC takes, or else a read.
    #[cfg(test)]
    pub(crate) fn transfer(&self) {
        let seq = {
            let mut d = self.data.lock();
            let seq = d.take_write();
            d.is_writing = false;
            seq
        };
        self.notify(seq.map_or(WriteEnd::Read, |seq| WriteEnd::Write { seq, taken: true }));
    }

    pub fn add_listener(&self, tx: Sender<()>, on_transfer: OnTransfer) -> Arc<Listener> {
        let l = Arc::new(Listener {
            tx,
            on_transfer,
            fired: AtomicBool::new(false),
            write: Mutex::default(),
        });
        self.listeners.lock().push(l.clone());
        l
    }

    /// C `drvEtherIP_remove_callback`.
    pub fn remove_listener(&self, l: &Arc<Listener>) {
        self.listeners.lock().retain(|x| !Arc::ptr_eq(x, l));
    }

    /// Device support side of the write handshake: stage the value in the tag
    /// buffer, then flag it. The scan thread clears `do_write` and sets
    /// `is_writing` when it picks the write up. Returns the write transfer
    /// that will send it.
    pub fn request_write(&self, data: &mut TagData, record: &str) -> u64 {
        if data.do_write {
            crate::eip_printf!(6, "'{record}': already writing\n");
        } else {
            data.do_write = true;
        }
        data.writes_taken + 1
    }

    /// End with WRITE_ALARM the writes up to transfer `seq`, which the scan
    /// took and cannot send; no other callback runs.
    fn drop_writes(&self, seq: u64) {
        let listeners = self.listeners.lock().clone();
        for l in &listeners {
            if let Some(done) = l.end_write(WriteEnd::Write { seq, taken: false }) {
                done.complete_now();
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Scan lists
// ---------------------------------------------------------------------------

#[derive(Clone, Default)]
pub struct ListStats {
    pub list_errors: u32,
    pub last_scan_time: f64,
    pub min_scan_time: f64,
    pub max_scan_time: f64,
    /// Seconds past the EPICS epoch when the list was last scanned.
    pub scan_time: f64,
}

pub struct ScanList {
    pub period: f64,
    pub enabled: AtomicBool,
    pub tags: Mutex<Vec<Arc<TagInfo>>>,
    pub stats: Arc<Mutex<ListStats>>,
    /// When this list is next due. Monotonic -- see `PlcHandle::scan_loop`.
    scheduled: Mutex<Instant>,
}

// ---------------------------------------------------------------------------
// PLCs
// ---------------------------------------------------------------------------

#[derive(Default)]
pub struct PlcStats {
    pub plc_errors: u32,
    pub slow_scans: u32,
}

pub struct Plc {
    pub name: String,
    /// `ip_addr` and `slot`; `drvEtherIP_define_PLC` may redefine them.
    pub addr: Mutex<(String, u8)>,
    pub scanlists: Mutex<Vec<Arc<ScanList>>>,
    pub stats: Mutex<PlcStats>,
    pub connected: AtomicBool,
    pub identity: Mutex<Option<crate::connection::IdentityInfo>>,
    /// C's `plc->connection` under `plc->lock`: the scan thread holds it for
    /// a pass, iocsh diagnostics borrow it between passes.
    conn: Mutex<Option<Connection>>,
    stop: AtomicBool,
    started: AtomicBool,
    /// C's `ETHERIP_PORT`; a test's fake PLC listens on a port of its own.
    port: u16,
    #[cfg(test)]
    panic_in_next_pass: AtomicBool,
}

impl Plc {
    fn new(name: &str, ip_addr: &str, slot: u8) -> Plc {
        Self::on_port(name, ip_addr, slot, ETHERIP_PORT)
    }

    fn on_port(name: &str, ip_addr: &str, slot: u8, port: u16) -> Plc {
        Plc {
            name: name.to_string(),
            addr: Mutex::new((ip_addr.to_string(), slot)),
            scanlists: Mutex::new(Vec::new()),
            stats: Mutex::new(PlcStats::default()),
            connected: AtomicBool::new(false),
            identity: Mutex::new(None),
            conn: Mutex::new(None),
            stop: AtomicBool::new(false),
            started: AtomicBool::new(false),
            port,
            #[cfg(test)]
            panic_in_next_pass: AtomicBool::new(false),
        }
    }

    #[cfg(test)]
    pub(crate) fn panic_in_next_pass(&self) {
        self.panic_in_next_pass.store(true, Ordering::SeqCst);
    }

    /// `drvEtherIP_add_tag`: register a tag for scanning at `period`,
    /// requesting at least `elements` elements. A tag already in a slower
    /// list moves to the list at `period`; the list it leaves stays.
    pub fn add_tag(&self, period: f64, string_tag: &str, elements: usize) -> Option<Arc<TagInfo>> {
        let mut lists = self.scanlists.lock();
        let get_list =
            |lists: &mut Vec<Arc<ScanList>>| match lists.iter().find(|l| l.period == period) {
                Some(l) => l.clone(),
                None => {
                    let l = Arc::new(ScanList {
                        period,
                        enabled: AtomicBool::new(true),
                        tags: Mutex::new(Vec::new()),
                        stats: Arc::new(Mutex::new(ListStats::default())),
                        scheduled: Mutex::new(Instant::now()),
                    });
                    lists.push(l.clone());
                    l
                }
            };

        let found = lists.iter().find_map(|list| {
            let tags = list.tags.lock();
            let info = tags.iter().find(|t| t.string_tag == string_tag)?.clone();
            Some((list.clone(), info))
        });
        if let Some((list, info)) = found {
            if list.period > period {
                list.tags.lock().retain(|t| !Arc::ptr_eq(t, &info));
                let faster = get_list(&mut lists);
                *info.list_stats.lock() = faster.stats.clone();
                faster.tags.lock().push(info.clone());
            }
            let mut n = info.elements.lock();
            *n = (*n).max(elements);
            drop(n);
            return Some(info);
        }

        let list = get_list(&mut lists);
        let tag = ParsedTag::parse(string_tag)?;
        let info = Arc::new(TagInfo {
            string_tag: string_tag.to_string(),
            tag,
            elements: Mutex::new(elements),
            data: Mutex::new(TagData::default()),
            listeners: Mutex::new(Vec::new()),
            list_stats: Mutex::new(list.stats.clone()),
        });
        list.tags.lock().push(info.clone());
        Some(info)
    }

    /// Drop every tag's value and clear the write flags, then tell the records.
    ///
    /// C `invalidate_PLC_tags`: after an error we must not write stale data on
    /// reconnect.
    fn invalidate_tags(&self) {
        let lists: Vec<_> = self.scanlists.lock().clone();
        for list in lists {
            let tags: Vec<_> = list.tags.lock().clone();
            for info in tags {
                {
                    let mut d = info.data.lock();
                    // C defect, not copied: "Reset all write flags ... skip
                    // all writes" resets is_writing alone
                    // (drvEtherIP.c:463-466), so a write still in do_write
                    // goes out after the reconnect.
                    d.is_writing = false;
                    d.do_write = false;
                    d.valid_data_size = 0;
                }
                info.notify(WriteEnd::Dropped);
            }
        }
    }

    pub fn reset_statistics(&self) {
        *self.stats.lock() = PlcStats::default();
        // C `reset_ScanList`; a zero `scheduled_time` is due at once.
        for list in self.scanlists.lock().iter() {
            list.enabled.store(true, Ordering::Relaxed);
            *list.stats.lock() = ListStats::default();
            *list.scheduled.lock() = Instant::now();
        }
    }

    pub fn stop(&self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

// ---------------------------------------------------------------------------
// Registry
// ---------------------------------------------------------------------------

/// C's PLC list: definition order, which every diagnostic walks in.
static REGISTRY: Mutex<Vec<Arc<Plc>>> = Mutex::new(Vec::new());

/// `drvEtherIP_define_PLC`: a second definition replaces the address.
pub fn define_plc(name: &str, ip_addr: &str, slot: u8) -> Arc<Plc> {
    let mut reg = REGISTRY.lock();
    if let Some(plc) = reg.iter().find(|p| p.name == name) {
        crate::eip_printf!(1, "Redefining IP address of PLC {name}?\n");
        *plc.addr.lock() = (ip_addr.to_string(), slot);
        return plc.clone();
    }
    let plc = Arc::new(Plc::new(name, ip_addr, slot));
    reg.push(plc.clone());
    plc
}

/// [`define_plc`] for a test's fake PLC on 127.0.0.1:`port`.
#[cfg(test)]
pub(crate) fn define_plc_on_port(name: &str, port: u16) {
    REGISTRY
        .lock()
        .push(Arc::new(Plc::on_port(name, "127.0.0.1", 0, port)));
}

/// `drvEtherIP_find_PLC`.
pub fn find_plc(name: &str) -> Option<Arc<Plc>> {
    REGISTRY.lock().iter().find(|p| p.name == name).cloned()
}

pub fn all_plcs() -> Vec<Arc<Plc>> {
    REGISTRY.lock().clone()
}

/// `drvEtherIP_reset_statistics`.
pub fn reset_statistics() {
    for plc in all_plcs() {
        plc.reset_statistics();
    }
}

/// `drvEtherIP_private.lock` being set: `drvEtherIP_init` has run.
static INITIALIZED: AtomicBool = AtomicBool::new(false);
/// `databaseIsReady`: set at `initHookAfterScanInit`.
static DATABASE_READY: AtomicBool = AtomicBool::new(false);

/// `drvEtherIP_init`.
pub fn init() {
    if INITIALIZED.swap(true, Ordering::SeqCst) {
        crate::eip_printf!(0, "drvEtherIP_init called more than once!\n");
    }
}

/// `drvEtherIP_initialized`.
pub fn initialized() -> bool {
    INITIALIZED.load(Ordering::SeqCst)
}

/// devEtherIP's `driver_started`.
static DRIVER_STARTED: AtomicBool = AtomicBool::new(false);

/// devEtherIP's `init(run)` (devEtherIP.c:1171-1180), every devEtherIP
/// dset's `init`: `finishDevSup`'s `init(1)` starts the driver once, before
/// the database is ready.
pub fn dev_init(after: bool) {
    if after && !DRIVER_STARTED.swap(true, Ordering::SeqCst) {
        restart();
    }
}

/// `drvEtherIP_initHook`: at `initHookAfterScanInit` the database is ready
/// and `drvEtherIP_restart` launches the scan tasks [`dev_init`] delayed.
pub fn init_hook(state: InitHookState) {
    if state == InitHookState::AfterScanInit && initialized() {
        DATABASE_READY.store(true, Ordering::SeqCst);
        restart();
    }
}

/// `drvEtherIP_restart`: drop every PLC's connection (its scan thread
/// reconnects) and start the scan threads not running yet. Returns how many
/// it started; nothing happens before `drvEtherIP_init` or while the
/// database is not ready.
pub fn restart() -> usize {
    if !initialized() {
        return 0;
    }
    if !DATABASE_READY.load(Ordering::SeqCst) {
        for plc in all_plcs() {
            crate::eip_printf!(
                4,
                "drvEtherIP: Delaying launch of scan task for PLC '{}' until database ready\n",
                plc.name
            );
        }
        return 0;
    }
    let mut started = 0;
    for plc in all_plcs() {
        // Held like C's plc->lock: a running pass finishes first.
        let mut conn = plc.conn.lock();
        disconnect(&plc, &mut conn);
        if plc.started.swap(true, Ordering::SeqCst) {
            continue;
        }
        let name: String = format!("EIP{}", plc.name.chars().take(16).collect::<String>());
        let p = plc.clone();
        match std::thread::Builder::new()
            .name(name)
            .spawn(move || scan_loop(p))
        {
            Ok(_) => {
                crate::eip_printf!(5, "drvEtherIP: launch scan task for PLC '{}'\n", plc.name);
                started += 1;
            }
            Err(_) => plc.started.store(false, Ordering::SeqCst),
        }
    }
    started
}

/// C `disconnect_PLC`: close a live connection and invalidate the tags.
fn disconnect(plc: &Plc, conn: &mut Option<Connection>) {
    if let Some(c) = conn.take() {
        crate::eip_printf_time!(4, "EIP disconnecting {}\n", plc.name);
        c.shutdown();
        plc.connected.store(false, Ordering::Relaxed);
        plc.invalidate_tags();
    }
}

/// `drvEtherIP_describe`: describe `type_id` on every PLC, over the
/// connection the scan thread holds between passes.
pub fn describe(type_id: u16) {
    for plc in all_plcs() {
        match plc.conn.lock().as_mut() {
            Some(c) => {
                c.describe_type(type_id);
            }
            // C sends on the closed socket and fails there.
            None => {
                crate::eip_printf!(9, "EIP describe type 0x{type_id:04X}\n");
                crate::eip_printf!(1, "EIP_describe_type: send failed\n");
            }
        }
    }
}

/// `drvEtherIP_read_tag`: a one-off connection that reads `tag_name` and
/// dumps it. -1 when the PLC does not start up, else 0.
pub fn read_tag(ip_addr: &str, slot: u8, tag_name: &str, elements: u16, timeout_ms: u64) -> i32 {
    let limit = BUFFER_LIMIT.load(Ordering::Relaxed) as usize;
    let timeout = Duration::from_millis(timeout_ms);
    let Ok(mut c) = Connection::startup(ip_addr, ETHERIP_PORT, slot, timeout, limit) else {
        return -1;
    };
    if let Some(tag) = ParsedTag::parse(tag_name)
        && let Ok(data) = c.read_tag(&tag, elements)
    {
        crate::eip_printf!(
            0,
            "{}",
            cip::dump_raw_cip_data(&data, usize::from(elements))
        );
    }
    c.shutdown();
    0
}

/// Stop every scan thread (used by the IOC shutdown path and by tests).
pub fn stop_scan_tasks() {
    for plc in all_plcs() {
        plc.stop();
    }
}

// ---------------------------------------------------------------------------
// The scan loop
// ---------------------------------------------------------------------------

fn scan_loop(plc: Arc<Plc>) {
    let _exit = ScanExit(plc.clone());
    while !plc.stop.load(Ordering::Relaxed) {
        // The pass holds the connection the way C's PLC_scan_task holds
        // plc->lock; the sleep comes after it is released.
        let pause = scan_pass(&plc, &mut plc.conn.lock());
        if let Some(pause) = pause {
            std::thread::sleep(pause);
        }
    }
}

/// The scan thread's exit, a panic's included: no write stays pending on
/// a PLC without a scan thread, and `drvEtherIP_restart` may launch one.
struct ScanExit(Arc<Plc>);

impl Drop for ScanExit {
    fn drop(&mut self) {
        let plc = &self.0;
        // Held until `started` is cleared: restart reads it under this lock.
        let mut conn = plc.conn.lock();
        if let Some(c) = conn.take() {
            c.shutdown();
        }
        plc.connected.store(false, Ordering::Relaxed);
        plc.invalidate_tags();
        plc.started.store(false, Ordering::SeqCst);
    }
}

/// One turn of C's `scan_loop:` label. Returns how long to sleep.
fn scan_pass(plc: &Arc<Plc>, conn: &mut Option<Connection>) -> Option<Duration> {
    #[cfg(test)]
    if plc.panic_in_next_pass.swap(false, Ordering::SeqCst) {
        panic!("the scan thread panics, for a test");
    }
    // -- connect ---------------------------------------------------------
    if conn.is_none() {
        let limit = BUFFER_LIMIT.load(Ordering::Relaxed) as usize;
        crate::eip_printf_time!(4, "EIP connecting {}\n", plc.name);
        let (ip_addr, slot) = plc.addr.lock().clone();
        let port = plc.port;
        match Connection::startup(&ip_addr, port, slot, timeout(), limit) {
            Ok(mut c) => {
                *plc.identity.lock() = Some(c.identity.clone());
                if !complete_tag_infos(plc, &mut c) {
                    errlog_vprintf(format_args!(
                        "EIP error during scan list completion for {ip_addr}:{port}\n"
                    ));
                    // C disconnect_PLC: the session is open, so the tags
                    // are invalidated.
                    *conn = Some(c);
                    disconnect(plc, conn);
                    crate::eip_printf_time!(2, "drvEtherIP: PLC '{}' is disconnected\n", plc.name);
                    return Some(timeout());
                }
                plc.connected.store(true, Ordering::Relaxed);
                *conn = Some(c);
            }
            Err(_) => {
                errlog_vprintf(format_args!("EIP connection failed for {ip_addr}:{port}\n"));
                // C's EIP_startup leaves no socket, so disconnect_PLC
                // never runs and the records keep their state.
                crate::eip_printf_time!(2, "drvEtherIP: PLC '{}' is disconnected\n", plc.name);
                plc.connected.store(false, Ordering::Relaxed);
                return Some(timeout());
            }
        }
    }
    let c = conn.as_mut().expect("connected above");
    crate::eip_printf_time!(10, "drvEtherIP scan PLC '{}'\n", plc.name);

    // -- scan every list that is due --------------------------------------
    let lists: Vec<_> = plc.scanlists.lock().clone();
    let start = Instant::now();
    let mut next_due: Option<Instant> = None;
    let mut failed = false;

    for list in &lists {
        if !list.enabled.load(Ordering::Relaxed) {
            continue;
        }
        let due = *list.scheduled.lock();
        if due <= start {
            let t0 = Instant::now();
            let ok = process_scan_list(c, list);
            let elapsed = t0.elapsed().as_secs_f64();

            {
                let mut s = list.stats.lock();
                s.scan_time = epics_now();
                s.last_scan_time = elapsed;
                if elapsed > s.max_scan_time {
                    s.max_scan_time = elapsed;
                }
                if elapsed < s.min_scan_time || s.min_scan_time == 0.0 {
                    s.min_scan_time = elapsed;
                }
                if !ok {
                    s.list_errors += 1;
                }
            }

            if ok {
                // Re-schedule exactly, from the start of this scan.
                *list.scheduled.lock() = t0 + duration_from_secs(list.period);
            } else {
                *list.scheduled.lock() = Instant::now() + timeout();
                plc.stats.lock().plc_errors += 1;
                failed = true;
                break;
            }
        }
        let due = *list.scheduled.lock();
        next_due = Some(match next_due {
            Some(n) if n <= due => n,
            _ => due,
        });
    }

    if failed {
        // Drop the session and reconnect on the next turn.
        disconnect(plc, conn);
        return None;
    }

    // -- sleep until the next list is due ---------------------------------
    //
    // UPSTREAM FIX: the C (`drvEtherIP.c:909-930`) computes this delay from
    // a wall-clock `epicsTimeStamp`, so a backwards clock step yields a
    // huge delay; the recovery branch then dereferences `list`, which the
    // preceding `for` loop has already walked to NULL -- a guaranteed crash
    // exactly when the clock misbehaves. A monotonic `Instant` cannot step
    // backwards, so the whole failure mode is gone by construction, along
    // with the `sched_errors` counter that only ever counted it (it is not
    // reachable from the device support, so no PV disappears).
    let now = Instant::now();
    match next_due {
        None => Some(MIN_TIMEOUT),
        Some(due) if due > now => Some(due - now),
        Some(due) => {
            let delay = -(now - due).as_secs_f64();
            if delay <= -SLEEP_QUANTUM {
                crate::eip_printf!(
                    8,
                    "drvEtherIP scan task slow, {} sec delay\n",
                    CFloat(delay).g()
                );
                plc.stats.lock().slow_scans += 1;
            }
            None
        }
    }
}

fn epics_now() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64() - EPICS_EPOCH_OFFSET)
        .unwrap_or(0.0)
}

/// C `complete_PLC_ScanList_TagInfos`: probe every tag with a single read so we
/// learn its request/response sizes (and hence how many fit in a MultiRequest).
/// A tag that cannot be read is disabled until the next reconnect.
///
/// Returns true if at least one tag answered, or if there are no tags at all.
fn complete_tag_infos(plc: &Arc<Plc>, c: &mut Connection) -> bool {
    let mut tried = 0usize;
    let mut ok = 0usize;

    crate::eip_printf!(5, "complete_PLC_ScanList_TagInfos PLC '{}':\n", plc.name);
    let lists: Vec<_> = plc.scanlists.lock().clone();
    for list in lists {
        crate::eip_printf!(5, "- Scanlist {:.2}\n", CFloat(list.period));
        let tags: Vec<_> = list.tags.lock().clone();
        for info in tags {
            tried += 1;
            let elements = *info.elements.lock() as u16;
            match c.read_tag(&info.tag, elements) {
                Ok(data) => {
                    ok += 1;
                    let mut d = info.data.lock();
                    // The probe response is `4 (MR header) + type + data`, and
                    // that is exactly what the scan pass will get back.
                    d.r_request = cip::read_data_size(&info.tag);
                    d.r_response = 4 + data.len();
                    // Estimate the write sizes from the read, as the C does:
                    // a write request is the read request plus the type+data
                    // block, and its response is a bare MR header. A reply
                    // with no type and data gives none, and no scan reads
                    // the tag.
                    (d.w_request, d.w_response) = if data.is_empty() {
                        (0, 0)
                    } else {
                        (d.r_request + data.len(), 4)
                    };
                    crate::eip_printf!(
                        5,
                        "  tag '{}': req {}, resp {} bytes\n",
                        info.string_tag,
                        d.r_request,
                        d.r_response
                    );
                }
                Err(_) => {
                    crate::eip_printf!(3, "tag '{}': Cannot read!\n", info.string_tag);
                    let mut d = info.data.lock();
                    d.r_request = 0;
                    d.r_response = 0;
                    d.w_request = 0;
                    d.w_response = 0;
                }
            }
        }
    }

    crate::eip_printf!(
        5,
        "complete_PLC_ScanList_TagInfos PLC '{}': tried {tried} tags, got {ok} tags\n",
        plc.name
    );
    ok > 0 || tried == 0
}

/// A tag's contribution to the current MultiRequest.
pub(crate) struct Item {
    info: Arc<TagInfo>,
    /// The write transfer this item sends; `None` for a read.
    write: Option<u64>,
    request: Vec<u8>,
    /// The response size this item was budgeted at.
    response_size: usize,
}

/// C `determine_MultiRequest_count` + the build half of `process_ScanList`,
/// fused: walk the tags from `start`, taking each one's read-or-write request
/// until the next one would push the request or the estimated response past the
/// buffer limit.
///
/// Returns the items and the index to resume the walk from. The two are
/// returned together because a skipped (unusable) tag makes `items.len()` an
/// invalid stride -- the C keeps a separate list cursor for the same reason.
pub(crate) fn build_multi_request(
    limit: usize,
    tags: &[Arc<TagInfo>],
    start: usize,
) -> (Vec<Item>, usize) {
    let mut items: Vec<Item> = Vec::new();
    let mut requests_size = 0usize;
    let mut responses_size = 0usize;
    let mut at = start;

    while at < tags.len() {
        let info = &tags[at];
        let built = {
            let mut d = info.data.lock();
            if d.r_request == 0 || d.w_request == 0 {
                // A tag the PLC would not give us: skip it, permanently.
                at += 1;
                continue;
            }
            let elements = *info.elements.lock() as u16;

            // Take the write half of the handshake here, under the same lock
            // that stages the data, so a record's write cannot be lost between
            // "value staged" and "request built".
            if let Some(seq) = d.take_write() {
                match cip::typecode(&d.buf) {
                    Some(cip_type) => {
                        let mut request = Vec::with_capacity(d.w_request);
                        let raw = &d.buf[cip::TYPECODE_SIZE..];
                        if cip_type == CipType::Struct {
                            cip::encode_write_string(&mut request, &info.tag, elements, raw, limit);
                        } else {
                            cip::encode_write_data(
                                &mut request,
                                &info.tag,
                                cip_type,
                                elements,
                                raw,
                            );
                        }
                        (Some(seq), None, d.w_request, d.w_response, request)
                    }
                    None => {
                        // No value staged -> nothing to write. Fall back to a
                        // read so the tag still gets a value.
                        d.is_writing = false;
                        let mut request = Vec::with_capacity(d.r_request);
                        cip::encode_read_data(&mut request, &info.tag, elements);
                        (None, Some(seq), d.r_request, d.r_response, request)
                    }
                }
            } else {
                let mut request = Vec::with_capacity(d.r_request);
                cip::encode_read_data(&mut request, &info.tag, elements);
                (None, None, d.r_request, d.r_response, request)
            }
        };
        let (write, unsent, req, resp, request) = built;
        if let Some(seq) = unsent {
            info.drop_writes(seq);
        }

        let try_req = requests_size + req;
        let try_resp = responses_size + resp;
        let multi_req = cip::multi_request_size(items.len() + 1, try_req);
        let multi_resp = cip::multi_response_size(items.len() + 1, try_resp);

        if multi_req > limit || multi_resp > limit {
            crate::eip_printf!(
                8,
                " Skipping tag '{}', reached buffer limit at req/resp: {}, {}\n",
                info.string_tag,
                cip::multi_request_size(items.len(), requests_size),
                cip::multi_response_size(items.len(), responses_size)
            );
            if items.is_empty() {
                crate::eip_printf!(
                    2,
                    "Tag '{}' can never be read because it alone exceeds buffer limit of {limit} bytes,\n",
                    info.string_tag
                );
                crate::eip_printf!(3, " Request   size: {try_req:>10} bytes\n");
                crate::eip_printf!(3, " Response  size: {try_resp:>10} bytes\n");
                // Give the write handshake back -- this pass will never send it.
                if let Some(seq) = write {
                    info.data.lock().is_writing = false;
                    info.drop_writes(seq);
                }
            }
            break;
        }

        requests_size = try_req;
        responses_size = try_resp;
        items.push(Item {
            info: info.clone(),
            write,
            request,
            response_size: resp,
        });
        at += 1;
    }
    if at == tags.len() {
        crate::eip_printf!(
            8,
            " End of list, total req/resp: {}, {}\n",
            cip::multi_request_size(items.len(), requests_size),
            cip::multi_response_size(items.len(), responses_size)
        );
    }
    (items, at)
}

/// C `process_ScanList`: transfer every tag of one list, in as few
/// MultiRequests as the buffer limit allows.
fn process_scan_list(c: &mut Connection, list: &Arc<ScanList>) -> bool {
    let tags: Vec<_> = list.tags.lock().clone();
    let limit = c.buffer_limit();
    let mut start = 0usize;

    while start < tags.len() {
        let (items, next) = build_multi_request(limit, &tags, start);
        if items.is_empty() {
            // Nothing from here on fits (or the rest are unusable tags).
            return true;
        }

        let requests: Vec<Vec<u8>> = items.iter().map(|i| i.request.clone()).collect();
        let mut multi = Vec::new();
        cip::encode_multi_request(&mut multi, &requests);

        let t0 = Instant::now();
        let response = match c.send_routed(&multi) {
            Ok(r) => Some(r),
            Err(EipError::Send(_) | EipError::TooLarge { .. }) => {
                crate::eip_printf_time!(2, "EIP process_ScanList: Error while sending request\n");
                release_writes(&items);
                return false;
            }
            Err(EipError::TransactionMismatch { got, want }) => {
                crate::eip_printf_time!(2, "EIP process_ScanList: Mismatch in transaction ID\n");
                crate::eip_printf!(2, "expected {want} received {got}\n");
                release_writes(&items);
                return false;
            }
            Err(EipError::Malformed | EipError::EncapStatus { .. }) => None,
            Err(_) => {
                crate::eip_printf_time!(2, "EIP process_ScanList: No response\n");
                release_writes(&items);
                return false;
            }
        };
        let transfer_time = t0.elapsed().as_secs_f64();

        let Some(response) = response.filter(|r| cip::check_multi_request_response(r)) else {
            crate::eip_printf_time!(2, "EIP process_ScanList: Error in response\n");
            for (i, item) in items.iter().enumerate() {
                crate::eip_printf!(2, "Tag {i}: '{}'\n", item.info.string_tag);
            }
            crate::eip_printf!(
                2,
                "Request size: {} bytes, response size: {}, buffer limit: {limit}\n",
                cip::multi_request_size(items.len(), items.iter().map(|i| i.request.len()).sum()),
                cip::multi_response_size(items.len(), items.iter().map(|i| i.response_size).sum())
            );
            release_writes(&items);
            return false;
        };

        let n = response.len();
        for (i, item) in items.iter().enumerate() {
            let Some(sub) = cip::get_multi_request_response(&response, n, i) else {
                release_writes(&items);
                return false;
            };
            let end = apply_response(item, sub, transfer_time);
            item.info.notify(end);
        }

        start = next;
    }
    true
}

/// Hand a failed pass's write handshakes back so the next pass retries them.
///
/// C leaves `is_writing` set on a transfer error and relies on
/// `invalidate_PLC_tags` to clear it on reconnect -- which also *drops* the
/// staged value. Re-arming `do_write` here would re-send data the operator may
/// have superseded, so we match the C's "drop the write" outcome, but we do it
/// in one place instead of leaving the flag set across an error path.
fn release_writes(items: &[Item]) {
    for item in items {
        if item.write.is_some() {
            item.info.data.lock().is_writing = false;
        }
    }
}

/// `reserve_tag_data`'s refusal of a value that would not fit `EIP_BUFFER_SIZE`.
fn print_rejected(tag: &str, size: usize) {
    crate::eip_printf!(
        2,
        "EIP reserve_tag_data: rejecting tag '{tag}' data size of {size} bytes\n"
    );
}

fn apply_response(item: &Item, sub: &[u8], transfer_time: f64) -> WriteEnd {
    let mut d = item.info.data.lock();
    d.transfer_time = transfer_time;

    if let Some(seq) = item.write {
        d.is_writing = false;
        let taken = cip::check_write_data_response(sub);
        if !taken {
            crate::eip_printf_time!(0, "EIP: CIPWrite failed for '{}'\n", item.info.string_tag);
            d.valid_data_size = 0;
        }
        return WriteEnd::Write { seq, taken };
    }

    match cip::check_read_data_response(sub, sub.len()) {
        Some(data) if !data.is_empty() => {
            if d.do_write {
                // A record staged a write while this read was in flight; keep
                // its data, the next pass sends it (C process_ScanList).
                crate::eip_printf!(
                    8,
                    "EIP '{}': Device support requested write in middle of read cycle.\n",
                    item.info.string_tag
                );
            } else if data.len() < encap::BUFFER_SIZE {
                d.buf.clear();
                d.buf.extend_from_slice(data);
                d.valid_data_size = data.len();
            } else {
                print_rejected(&item.info.string_tag, data.len());
                d.valid_data_size = 0;
            }
        }
        _ => d.valid_data_size = 0,
    }
    WriteEnd::Read
}

// ---------------------------------------------------------------------------
// Diagnostics (`drvEtherIP_report`)
// ---------------------------------------------------------------------------

/// `ETHERIP_MAYOR` / `ETHERIP_MINOR` (drvEtherIP.h).
const ETHERIP_MAYOR: u32 = 3;
const ETHERIP_MINOR: u32 = 10;

/// `epicsTimeToStrftime(.., "%Y/%m/%d %H:%M:%S.%04f", ..)` of seconds past
/// the EPICS epoch, in local time.
fn epics_strftime(epics_secs: f64) -> String {
    let unix = epics_secs + EPICS_EPOCH_OFFSET;
    let secs = unix.floor();
    let nanos = ((unix - secs) * 1e9) as u32;
    match chrono::Local.timestamp_opt(secs as i64, nanos).single() {
        Some(t) => format!(
            "{}.{:04}",
            t.format("%Y/%m/%d %H:%M:%S"),
            t.timestamp_subsec_nanos() / 100_000
        ),
        None => String::new(),
    }
}

/// `dump_TagInfo`.
fn dump_tag_info(info: &TagInfo, list: &ScanList, level: i32) {
    println!(
        "*** Tag '{}' @ 0x{:X}:",
        info.string_tag, info as *const TagInfo as usize
    );
    let d = info.data.lock();
    let elements = *info.elements.lock();
    if level > 3 {
        println!(
            "  scanlist            : 0x{:X}",
            list as *const ScanList as usize
        );
        println!(
            "  compiled tag        : '{}', {elements} elements",
            info.tag
        );
        println!("  cip read requ./resp.: {} / {}", d.r_request, d.r_response);
        println!("  cip write req./resp.: {} / {}", d.w_request, d.w_response);
        println!(
            "  data_lock ID        : 0x{:X}",
            &info.data as *const Mutex<TagData> as usize
        );
        println!(
            "  data_size / valid   : {} / {}",
            d.buf.len(),
            d.valid_data_size
        );
        println!(
            "  do_write/is_writing : {} / {}",
            if d.do_write { "yes" } else { "no" },
            if d.is_writing { "yes" } else { "no" }
        );
    }
    // C writes the label and the value in two `EIP_printf`s
    // (drvEtherIP.c:119-124); one write is a deliberate deviation. With no
    // data the label stays on stderr and `-no data-` on stdout, as C.
    let label = if level > 3 {
        "  data                : "
    } else {
        ""
    };
    if d.valid_data_size > 0 {
        let value = cip::dump_raw_cip_data(&d.buf, elements);
        crate::eip_printf!(0, "{label}{value}");
    } else {
        crate::eip_printf!(0, "{label}");
        println!("-no data-");
    }
    if level > 3 {
        println!(
            "  transfer time       : {} secs",
            CFloat(d.transfer_time).g()
        );
    }
}

/// `dump_ScanList`.
fn dump_scan_list(list: &ScanList, level: i32) {
    let s = list.stats.lock().clone();
    println!(
        "Scanlist {} secs @ 0x{:X}:",
        CFloat(list.period).g(),
        list as *const ScanList as usize
    );
    println!(
        "  Status        : {}",
        if list.enabled.load(Ordering::Relaxed) {
            "enabled"
        } else {
            "DISABLED"
        }
    );
    println!("  Last scan     : {}", epics_strftime(s.scan_time));
    if level > 4 {
        let now = Instant::now();
        let due = *list.scheduled.lock();
        let next = if due >= now {
            epics_now() + (due - now).as_secs_f64()
        } else {
            epics_now() - (now - due).as_secs_f64()
        };
        println!("  Errors        : {}", s.list_errors);
        // The monotonic schedule cannot step back, so C's schedule-error
        // count stays 0 (see `scan_pass`).
        println!("  Schedule Errs : 0");
        println!("  Next scan     : {}", epics_strftime(next));
        println!("  Min. scan time: {} secs", CFloat(s.min_scan_time).g());
        println!("  Max. scan time: {} secs", CFloat(s.max_scan_time).g());
        println!("  Last scan time: {} secs", CFloat(s.last_scan_time).g());
    }
    if level > 5 {
        for info in list.tags.lock().iter() {
            dump_tag_info(info, list, level);
        }
    }
}

/// `drvEtherIP_report`, also the driver's `dbior` report.
pub fn report(level: i32) {
    if level <= 0 {
        println!(
            "drvEtherIP V{ETHERIP_MAYOR}.{ETHERIP_MINOR} - ControlLogix 5000 PLC via EtherNet/IP"
        );
        return;
    }
    println!("drvEtherIP V{ETHERIP_MAYOR}.{ETHERIP_MINOR} report, -*- outline -*-");
    if !initialized() {
        println!(" drvEtherIP lock is 0, did you call drvEtherIP_init?");
        return;
    }
    if level > 1 {
        println!("  Mutex lock: 0x{:X}", &REGISTRY as *const _ as usize);
    }
    for plc in all_plcs() {
        let (ip_addr, _) = plc.addr.lock().clone();
        println!("* PLC '{}', IP '{ip_addr}'", plc.name);
        if level > 1 {
            let ident = plc.identity.lock().clone().unwrap_or_default();
            let s = plc.stats.lock();
            println!("  Interface name        : {}", ident.name);
            println!("  Interface vendor      : 0x{:X}", ident.vendor);
            println!("  Interface type        : 0x{:X}", ident.device_type);
            println!("  Interface revision    : 0x{:X}", ident.revision);
            println!("  Interface serial      : 0x{:X}", ident.serial_number);
            println!("  scan thread slow count: {}", s.slow_scans);
            println!("  connection errors     : {}", s.plc_errors);
        }
        if level > 2 {
            println!(
                "  Mutex lock            : 0x{:X}",
                &plc.conn as *const Mutex<Option<Connection>> as usize
            );
            if plc.started.load(Ordering::SeqCst) {
                println!(
                    "  scan task ID          : 0x{:X} (running)",
                    Arc::as_ptr(&plc) as usize
                );
            } else {
                println!("  scan task ID          : 0x0 (-dead-)");
            }
            println!("  Now                   : {}", epics_strftime(epics_now()));
            if level > 3 {
                print!("** ");
                Connection::dump(
                    plc.conn.lock().as_ref(),
                    BUFFER_LIMIT.load(Ordering::Relaxed) as usize,
                    TIMEOUT_MS.load(Ordering::Relaxed),
                );
            }
            if level > 4 {
                for list in plc.scanlists.lock().iter() {
                    print!("** ");
                    dump_scan_list(list, level);
                }
            }
        }
    }
    println!();
}

/// `drvEtherIP_dump`: every tag and its value.
pub fn dump() {
    for plc in all_plcs() {
        println!("PLC {}", plc.name);
        for list in plc.scanlists.lock().iter() {
            for info in list.tags.lock().iter() {
                // C writes the tag and its value in two calls
                // (drvEtherIP.c:1163-1168); one write is a deliberate deviation.
                let d = info.data.lock();
                if d.valid_data_size > 0 {
                    let value = cip::dump_raw_cip_data(&d.buf, *info.elements.lock());
                    crate::eip_printf!(0, "{} {value}", info.string_tag);
                } else {
                    crate::eip_printf!(0, "{} ", info.string_tag);
                    println!(" - no data -");
                }
            }
        }
    }
    println!();
}

/// `drvEtherIP_list`: every tag each PLC publishes, over the connection
/// the scan thread holds between passes.
pub fn list() {
    for plc in all_plcs() {
        let (ip_addr, slot) = plc.addr.lock().clone();
        println!("Tags on PLC '{}', IP {ip_addr}, slot {slot}", plc.name);
        match plc.conn.lock().as_mut() {
            Some(c) => {
                c.list_tags();
            }
            // C sends on the closed socket and fails there.
            None => {
                crate::eip_printf!(9, "EIP list tags\n");
                crate::eip_printf!(1, "EIP_list_tags: send failed\n");
            }
        }
    }
}

/// `drvEtherIP_help`.
pub fn help() {
    let verbosity = crate::EIP_VERBOSITY.load(Ordering::Relaxed);
    let timeout = TIMEOUT_MS.load(Ordering::Relaxed);
    let limit = BUFFER_LIMIT.load(Ordering::Relaxed);
    let default_limit = encap::DEFAULT_BUFFER_LIMIT;
    print!(
        "drvEtherIP V{ETHERIP_MAYOR}.{ETHERIP_MINOR} diagnostics routines:
    EIP_verbosity(0-10)
    -  define logging detail, currently set to {verbosity}
    -  10: Dump all protocol details
        9: Hexdump each sent/received buffer
        6: show driver details
        5: show write-related operations
        4: DEFAULT: show basic startup plus error messages
        2: show more error info
        1: show severe error messages
        0: keep quiet
    EIP_timeout(<milliseconds>)
    -  define the default timeout for connecting to PLC and reading responses
       (default: {timeout} ms)
    drvEtherIP_default_rate(<seconds>)
    -  define the default scan rate
       (if neither SCAN nor INP/OUT provide one)
    EIP_buffer_limit(<bytes>)
    -  Set buffer limit enforced by driver.
       Currently {limit}, default: {default_limit}
       The actual PLC limit is unknown, it might depend on the PLC or ENET model.
       Can only be set before driver starts up.
    drvEtherIP_define_PLC(<name>, <ip_addr>, <slot>)
    -  define a PLC name (used by EPICS records) as IP
       (DNS name or dot-notation) and slot (0...)
    drvEtherIP_read_tag(<ip>, <slot>, <tag>, <elm.>, <timeout>)
    -  call to test a round-trip single tag read
       ip: IP address (numbers or name known by IOC
       slot: Slot of the PLC controller (not ENET). 0, 1, ...
       timeout: milliseconds
    drvEtherIP_report(<level>)
    -  level = 0..10
    drvEtherIP_dump
    -  dump all tags and values; short version of ..._report
    drvEtherIP_list
    -  list all tags that the PLC publishes
    drvEtherIP_describe(<type ID>)
    -  describe the tag type, used to inspect custom structures
    drvEtherIP_reset_statistics
    -  reset error counts and min/max scan times
    drvEtherIP_restart
    -  in case of communication errors, driver will restart,
       so calling this one directly shouldn't be necessary
       but is possible

"
    );
}

#[cfg(test)]
mod registry_tests {
    use super::*;

    /// devEtherIP `init(run)`: `init(0)` starts nothing, the first
    /// `init(1)` starts the driver and a second does not again.
    #[test]
    fn dev_init_starts_the_driver_once_on_the_after_pass() {
        dev_init(false);
        assert!(!DRIVER_STARTED.load(Ordering::SeqCst));
        dev_init(true);
        assert!(DRIVER_STARTED.load(Ordering::SeqCst));
    }

    /// drvEtherIP.c:494-501: a PLC that never connects leaves no socket, so
    /// disconnect_PLC does not run and no record is told its tag is invalid.
    #[test]
    fn a_failed_connect_leaves_the_records_alone() {
        let plc = Arc::new(Plc::new("noconnect", "", 0));
        let tag = plc.add_tag(1.0, "T", 1).unwrap();
        tag.data.lock().valid_data_size = 4;
        let (tx, mut rx) = tokio::sync::mpsc::channel(1);
        tag.add_listener(tx, OnTransfer::Pulse);
        assert!(scan_pass(&plc, &mut None).is_some());
        assert_eq!(tag.data.lock().valid_data_size, 4);
        assert!(rx.try_recv().is_err(), "no record was processed");
    }

    /// A PLC on a free 127.0.0.1 port, returned with it, that registers a
    /// session and then fails every request, so the scan-list completion
    /// reads no tag.
    fn plc_that_reads_nothing() -> (u16, std::thread::JoinHandle<()>) {
        plc_answering(None)
    }

    /// As [`plc_that_reads_nothing`], but every SendRRData gets `read`, the
    /// CIP response, when there is one.
    fn plc_answering(read: Option<Vec<u8>>) -> (u16, std::thread::JoinHandle<()>) {
        use std::io::{Read, Write};
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let server = std::thread::spawn(move || {
            let (mut s, _) = listener.accept().unwrap();
            let mut header = [0u8; encap::HEADER_SIZE];
            while s.read_exact(&mut header).is_ok() {
                let length = u16::from_le_bytes([header[2], header[3]]) as usize;
                let mut body = vec![0u8; length];
                if s.read_exact(&mut body).is_err() {
                    break;
                }
                let command = u16::from_le_bytes([header[0], header[1]]);
                let tid = encap::TransactionId(header[12..20].try_into().unwrap());
                let (status, data) = match command {
                    encap::EC_LIST_SERVICES => {
                        let mut d = vec![1, 0, 0x00, 0x01, 20, 0, 1, 0, 0x20, 0];
                        d.extend_from_slice(b"Communications\0\0");
                        (0, d)
                    }
                    encap::EC_REGISTER_SESSION => (0, vec![1, 0, 0, 0]),
                    encap::EC_UNREGISTER_SESSION => break,
                    encap::EC_SEND_RR_DATA if read.is_some() => {
                        let reply = encap::encode_send_rr_data(1, tid, read.as_ref().unwrap());
                        if s.write_all(&reply).is_err() {
                            break;
                        }
                        continue;
                    }
                    _ => (1, Vec::new()),
                };
                let mut reply = Vec::new();
                encap::encode_header(&mut reply, command, data.len() as u16, 1, tid, 0);
                reply[8..12].copy_from_slice(&u32::to_le_bytes(status));
                reply.extend_from_slice(&data);
                if s.write_all(&reply).is_err() {
                    break;
                }
            }
        });
        (port, server)
    }

    /// drvEtherIP.c:396-436: the completion's probe read takes the tag's
    /// sizes and nothing else; the data and the records' callbacks wait for
    /// the first scan.
    #[test]
    fn a_completion_probe_stores_no_data_and_calls_no_record() {
        // A DINT 7: CIP_ReadData reply, status 0, no extended status.
        let read = vec![0xCC, 0, 0, 0, 0xC4, 0, 7, 0, 0, 0];
        let (port, server) = plc_answering(Some(read));
        let plc = Arc::new(Plc::on_port("probe", "127.0.0.1", 0, port));
        let tag = plc.add_tag(1.0, "T", 1).unwrap();
        let (tx, mut rx) = tokio::sync::mpsc::channel(1);
        tag.add_listener(tx, OnTransfer::Pulse);
        let mut c = Connection::startup(
            "127.0.0.1",
            port,
            0,
            Duration::from_secs(5),
            encap::DEFAULT_BUFFER_LIMIT,
        )
        .unwrap();
        assert!(complete_tag_infos(&plc, &mut c));
        {
            let d = tag.data.lock();
            assert_eq!(d.r_response, 10);
            assert_eq!(d.valid_data_size, 0);
            assert!(d.buf.is_empty());
        }
        assert!(rx.try_recv().is_err(), "no record was processed");
        drop(c);
        server.join().unwrap();
    }

    /// drvEtherIP.c:417-421: a probe reply without type and data gives the
    /// tag no write sizes, which keeps it out of every scan.
    #[test]
    fn a_probe_reply_without_data_takes_the_tag_out_of_the_scan() {
        let (port, server) = plc_answering(Some(vec![0xCC, 0, 0, 0]));
        let plc = Arc::new(Plc::on_port("probeempty", "127.0.0.1", 0, port));
        let tag = plc.add_tag(1.0, "T", 1).unwrap();
        let mut c = Connection::startup(
            "127.0.0.1",
            port,
            0,
            Duration::from_secs(5),
            encap::DEFAULT_BUFFER_LIMIT,
        )
        .unwrap();
        assert!(complete_tag_infos(&plc, &mut c));
        let d = tag.data.lock();
        assert_eq!((d.r_response, d.w_request, d.w_response), (4, 0, 0));
        drop(d);
        drop(c);
        server.join().unwrap();
    }

    /// drvEtherIP.c:503-510: a scan-list completion failure runs
    /// disconnect_PLC, which invalidates the tags, and counts no PLC error;
    /// only a transfer failure does (:887).
    #[test]
    fn a_completion_failure_invalidates_the_tags_and_counts_nothing() {
        let (port, server) = plc_that_reads_nothing();
        let plc = Arc::new(Plc::on_port("nocomplete", "127.0.0.1", 0, port));
        let tag = plc.add_tag(1.0, "T", 1).unwrap();
        tag.data.lock().is_writing = true;
        let mut conn = None;
        assert!(scan_pass(&plc, &mut conn).is_some());
        assert!(conn.is_none(), "the session is closed");
        assert!(!tag.data.lock().is_writing, "invalidate_PLC_tags ran");
        assert_eq!(plc.stats.lock().plc_errors, 0);
        server.join().unwrap();
    }

    /// drvEtherIP.c:1234: a redefinition keeps the PLC and its place in
    /// the list but takes the new address.
    #[test]
    fn redefining_a_plc_keeps_its_place_and_takes_the_new_address() {
        define_plc("regorder_b", "10.0.0.1", 0);
        define_plc("regorder_a", "10.0.0.2", 0);
        let again = define_plc("regorder_b", "10.0.0.3", 4);
        assert_eq!(*again.addr.lock(), ("10.0.0.3".to_string(), 4));
        let names: Vec<_> = all_plcs()
            .into_iter()
            .map(|p| p.name.clone())
            .filter(|n| n.starts_with("regorder_"))
            .collect();
        assert_eq!(names, ["regorder_b", "regorder_a"]);
    }

    /// drvEtherIP.c:119-124 and :1163-1168 write a label and the value in
    /// two `EIP_printf`s; each is one line here.
    #[cfg(unix)]
    #[test]
    fn a_tag_label_and_its_value_are_one_write() {
        use crate::tests::stderr_writes;
        let plc = define_plc("oneline_plc", "10.0.0.8", 0);
        let tag = plc.add_tag(1.0, "ONELINE", 1).unwrap();
        {
            let mut d = tag.data.lock();
            d.buf = vec![0xC4, 0, 7, 0, 0, 0];
            d.valid_data_size = 6;
        }
        let list = plc.scanlists.lock()[0].clone();
        let writes = stderr_writes(|| dump_tag_info(&tag, &list, 4));
        let line = "  data                : DINT 7\n".to_string();
        assert!(writes.contains(&line), "{writes:?}");

        let writes = stderr_writes(dump);
        assert!(
            writes.contains(&"ONELINE DINT 7\n".to_string()),
            "{writes:?}"
        );
    }

    /// drvEtherIP.c:1278: a tag registered again at a shorter period moves
    /// to that list, the list it left stays, and a longer period leaves it.
    #[test]
    fn a_faster_period_moves_the_tag_and_keeps_the_old_list() {
        let plc = Plc::new("addtag_move", "10.0.0.9", 0);
        let tag = plc.add_tag(1.0, "T", 1).unwrap();
        assert!(Arc::ptr_eq(&plc.add_tag(0.5, "T", 4).unwrap(), &tag));
        assert!(Arc::ptr_eq(&plc.add_tag(2.0, "T", 2).unwrap(), &tag));
        let lists = plc.scanlists.lock();
        let shape: Vec<_> = lists
            .iter()
            .map(|l| (l.period, l.tags.lock().len()))
            .collect();
        assert_eq!(shape, [(1.0, 0), (0.5, 1)]);
        assert!(Arc::ptr_eq(&tag.list_stats(), &lists[1].stats));
        assert_eq!(*tag.elements.lock(), 4);
    }
}
