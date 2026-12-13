//! Safe wrappers over the Andor SDK3 calls: error codes, wide-string feature
//! names, the library's lifetime, an open camera and its frame buffers.

use std::alloc::Layout;
use std::mem::ManuallyDrop;
use std::ops::Range;
use std::os::raw::{c_int, c_void};
use std::ptr::NonNull;
use std::sync::Arc;
#[cfg(test)]
use std::sync::atomic::AtomicBool;
use std::sync::atomic::{AtomicU64, Ordering};

use parking_lot::Mutex;

use ad_core_rs::runtime as rt;

use crate::ffi::{self, AT_64, AT_BOOL, AT_H, AT_WC};
use crate::task::NotWaiting;

/// An SDK return code other than `AT_SUCCESS`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AtError(pub i32);

pub type AtResult<T> = Result<T, AtError>;

impl AtError {
    pub const NOTIMPLEMENTED: AtError = AtError(2);
    /// "Error connecting to or disconnecting from hardware" (SDK manual 2.4).
    pub const CONNECTION: AtError = AtError(10);
    pub const TIMEDOUT: AtError = AtError(13);
    /// "An error has occurred while communicating with hardware".
    pub const COMM: AtError = AtError(17);

    pub fn name(self) -> &'static str {
        match self.0 {
            1 => "AT_ERR_NOTINITIALISED",
            2 => "AT_ERR_NOTIMPLEMENTED",
            3 => "AT_ERR_READONLY",
            4 => "AT_ERR_NOTREADABLE",
            5 => "AT_ERR_NOTWRITABLE",
            6 => "AT_ERR_OUTOFRANGE",
            7 => "AT_ERR_INDEXNOTAVAILABLE",
            8 => "AT_ERR_INDEXNOTIMPLEMENTED",
            9 => "AT_ERR_EXCEEDEDMAXSTRINGLENGTH",
            10 => "AT_ERR_CONNECTION",
            11 => "AT_ERR_NODATA",
            12 => "AT_ERR_INVALIDHANDLE",
            13 => "AT_ERR_TIMEDOUT",
            14 => "AT_ERR_BUFFERFULL",
            15 => "AT_ERR_INVALIDSIZE",
            16 => "AT_ERR_INVALIDALIGNMENT",
            17 => "AT_ERR_COMM",
            18 => "AT_ERR_STRINGNOTAVAILABLE",
            19 => "AT_ERR_STRINGNOTIMPLEMENTED",
            20 => "AT_ERR_NULL_FEATURE",
            21 => "AT_ERR_NULL_HANDLE",
            22 => "AT_ERR_NULL_IMPLEMENTED_VAR",
            23 => "AT_ERR_NULL_READABLE_VAR",
            24 => "AT_ERR_NULL_READONLY_VAR",
            25 => "AT_ERR_NULL_WRITABLE_VAR",
            26 => "AT_ERR_NULL_MINVALUE",
            27 => "AT_ERR_NULL_MAXVALUE",
            28 => "AT_ERR_NULL_VALUE",
            29 => "AT_ERR_NULL_STRING",
            30 => "AT_ERR_NULL_COUNT_VAR",
            31 => "AT_ERR_NULL_ISAVAILABLE_VAR",
            32 => "AT_ERR_NULL_MAXSTRINGLENGTH",
            33 => "AT_ERR_NULL_EVCALLBACK",
            34 => "AT_ERR_NULL_QUEUE_PTR",
            35 => "AT_ERR_NULL_WAIT_PTR",
            36 => "AT_ERR_NULL_PTRSIZE",
            37 => "AT_ERR_NOMEMORY",
            38 => "AT_ERR_DEVICEINUSE",
            39 => "AT_ERR_DEVICENOTFOUND",
            100 => "AT_ERR_HARDWARE_OVERFLOW",
            _ => "unknown SDK error",
        }
    }
}

impl std::fmt::Display for AtError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{} ({})", self.name(), self.0)
    }
}

fn check(code: c_int) -> AtResult<()> {
    if code == ffi::AT_SUCCESS {
        Ok(())
    } else {
        Err(AtError(code))
    }
}

/// A feature name as the SDK takes it: wide, NUL-terminated.
fn wide(name: &str) -> Vec<AT_WC> {
    name.chars()
        .map(|c| c as AT_WC)
        .chain(std::iter::once(0))
        .collect()
}

fn narrow(wide: &[AT_WC]) -> String {
    wide.iter()
        .take_while(|&&c| c != 0)
        .map(|&c| char::from_u32(c as u32).unwrap_or(char::REPLACEMENT_CHARACTER))
        .collect()
}

/// C `MAX_FEATURE_NAME_LEN`, the length C reads enum strings with.
const MAX_FEATURE_NAME_LEN: usize = 64;

/// A handle the SDK accepts: an open camera's, or the system handle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Handle(AT_H);

// SAFETY (every `unsafe` call below): each passes a NUL-terminated wide name
// that outlives the call and out-pointers to live locals of the declared
// type; the SDK documents itself thread safe for any handle.
impl Handle {
    pub const SYSTEM: Handle = Handle(ffi::AT_HANDLE_SYSTEM);

    pub fn is_implemented(self, name: &str) -> AtResult<bool> {
        let mut v: AT_BOOL = 0;
        check(unsafe { ffi::AT_IsImplemented(self.0, wide(name).as_ptr(), &mut v) })?;
        Ok(v != 0)
    }

    pub fn get_int(self, name: &str) -> AtResult<i64> {
        let mut v: AT_64 = 0;
        check(unsafe { ffi::AT_GetInt(self.0, wide(name).as_ptr(), &mut v) })?;
        Ok(v)
    }

    pub fn int_range(self, name: &str) -> AtResult<(i64, i64)> {
        let (mut min, mut max): (AT_64, AT_64) = (0, 0);
        let w = wide(name);
        check(unsafe { ffi::AT_GetIntMin(self.0, w.as_ptr(), &mut min) })?;
        check(unsafe { ffi::AT_GetIntMax(self.0, w.as_ptr(), &mut max) })?;
        Ok((min, max))
    }

    pub fn set_int(self, name: &str, value: i64) -> AtResult<()> {
        check(unsafe { ffi::AT_SetInt(self.0, wide(name).as_ptr(), value) })
    }

    pub fn get_float(self, name: &str) -> AtResult<f64> {
        let mut v = 0.0;
        check(unsafe { ffi::AT_GetFloat(self.0, wide(name).as_ptr(), &mut v) })?;
        Ok(v)
    }

    pub fn float_range(self, name: &str) -> AtResult<(f64, f64)> {
        let (mut min, mut max) = (0.0, 0.0);
        let w = wide(name);
        check(unsafe { ffi::AT_GetFloatMin(self.0, w.as_ptr(), &mut min) })?;
        check(unsafe { ffi::AT_GetFloatMax(self.0, w.as_ptr(), &mut max) })?;
        Ok((min, max))
    }

    pub fn set_float(self, name: &str, value: f64) -> AtResult<()> {
        check(unsafe { ffi::AT_SetFloat(self.0, wide(name).as_ptr(), value) })
    }

    pub fn get_bool(self, name: &str) -> AtResult<bool> {
        let mut v: AT_BOOL = 0;
        check(unsafe { ffi::AT_GetBool(self.0, wide(name).as_ptr(), &mut v) })?;
        Ok(v != 0)
    }

    pub fn set_bool(self, name: &str, value: bool) -> AtResult<()> {
        check(unsafe { ffi::AT_SetBool(self.0, wide(name).as_ptr(), value as AT_BOOL) })
    }

    pub fn get_enum_index(self, name: &str) -> AtResult<i32> {
        let mut v: c_int = 0;
        check(unsafe { ffi::AT_GetEnumIndex(self.0, wide(name).as_ptr(), &mut v) })?;
        Ok(v)
    }

    pub fn set_enum_index(self, name: &str, value: i32) -> AtResult<()> {
        check(unsafe { ffi::AT_SetEnumIndex(self.0, wide(name).as_ptr(), value) })
    }

    pub fn enum_count(self, name: &str) -> AtResult<i32> {
        let mut v: c_int = 0;
        check(unsafe { ffi::AT_GetEnumCount(self.0, wide(name).as_ptr(), &mut v) })?;
        Ok(v)
    }

    pub fn enum_index_implemented(self, name: &str, index: i32) -> AtResult<bool> {
        let mut v: AT_BOOL = 0;
        check(unsafe {
            ffi::AT_IsEnumIndexImplemented(self.0, wide(name).as_ptr(), index, &mut v)
        })?;
        Ok(v != 0)
    }

    pub fn enum_index_available(self, name: &str, index: i32) -> AtResult<bool> {
        let mut v: AT_BOOL = 0;
        check(unsafe { ffi::AT_IsEnumIndexAvailable(self.0, wide(name).as_ptr(), index, &mut v) })?;
        Ok(v != 0)
    }

    pub fn enum_string(self, name: &str, index: i32) -> AtResult<String> {
        let mut buf = [0 as AT_WC; MAX_FEATURE_NAME_LEN];
        check(unsafe {
            ffi::AT_GetEnumStringByIndex(
                self.0,
                wide(name).as_ptr(),
                index,
                buf.as_mut_ptr(),
                (MAX_FEATURE_NAME_LEN - 1) as c_int,
            )
        })?;
        Ok(narrow(&buf))
    }

    /// The string of the enum's current index.
    pub fn enum_current(self, name: &str) -> AtResult<String> {
        self.enum_string(name, self.get_enum_index(name)?)
    }

    pub fn get_string(self, name: &str) -> AtResult<String> {
        let w = wide(name);
        let mut len: c_int = 0;
        check(unsafe { ffi::AT_GetStringMaxLength(self.0, w.as_ptr(), &mut len) })?;
        let len = len.max(0) + 1;
        let mut buf = vec![0 as AT_WC; len as usize];
        check(unsafe { ffi::AT_GetString(self.0, w.as_ptr(), buf.as_mut_ptr(), len) })?;
        Ok(narrow(&buf))
    }

    fn command(self, name: &'static str) -> AtResult<()> {
        let done = check(unsafe { ffi::AT_Command(self.0, wide(name).as_ptr()) });
        #[cfg(test)]
        SDK_CALLS.lock().push((name, done));
        done
    }

    pub fn software_trigger(self) -> AtResult<()> {
        self.command("SoftwareTrigger")
    }

    fn flush(self, _: &NotWaiting) -> AtResult<()> {
        let done = check(unsafe { ffi::AT_Flush(self.0) });
        #[cfg(test)]
        SDK_CALLS.lock().push(("AT_Flush", done));
        done
    }

    pub fn start(self, _: &NotWaiting) -> AtResult<()> {
        self.command("AcquisitionStart")
    }

    /// C disconnectCamera sends "Acquisition Stop"; the feature is
    /// AcquisitionStop.
    pub fn stop(self, _: &NotWaiting) -> AtResult<()> {
        self.command("AcquisitionStop")
    }

    /// `AT_WaitBuffer` for at most `timeout_ms`: the address and size of the
    /// buffer the SDK filled.
    pub fn wait_buffer(self, timeout_ms: u32) -> AtResult<(usize, usize)> {
        let mut ptr: *mut u8 = std::ptr::null_mut();
        let mut size: c_int = 0;
        check(unsafe { ffi::AT_WaitBuffer(self.0, &mut ptr, &mut size, timeout_ms) })?;
        Ok((ptr as usize, size.max(0) as usize))
    }
}

static LIBRARY_USERS: Mutex<usize> = Mutex::new(0);

/// Devices opened, and still open, by the calls logged.
#[cfg(test)]
pub(crate) fn devices_left_open() -> usize {
    let calls = SDK_CALLS.lock();
    let count = |name| calls.iter().filter(|&&c| c == (name, Ok(()))).count();
    count("AT_Open") - count("AT_Close")
}

/// A hold not released.
#[cfg(test)]
pub(crate) fn library_held() -> bool {
    *LIBRARY_USERS.lock() > 0
}

/// No hold left, and AT_FinaliseLibrary logged.
#[cfg(test)]
pub(crate) fn library_finalised() -> bool {
    *LIBRARY_USERS.lock() == 0 && SDK_CALLS.lock().contains(&("AT_FinaliseLibrary", Ok(())))
}

/// A camera's hold on the SDK: `AT_InitialiseLibrary` for the first,
/// `AT_FinaliseLibrary` when the last is released (C's `AtInitialized`).
/// Like every SDK resource here, a hold dropped unreleased leaks: a thread
/// may still be inside AT_WaitBuffer.
pub struct Library(());

impl Library {
    pub fn acquire() -> AtResult<Library> {
        #[cfg(test)]
        crate::support::require();
        let mut users = LIBRARY_USERS.lock();
        if *users == 0 {
            check(unsafe { ffi::AT_InitialiseLibrary() })?;
        }
        *users += 1;
        Ok(Library(()))
    }

    pub fn software_version(&self) -> AtResult<String> {
        Handle::SYSTEM.get_string("SoftwareVersion")
    }

    pub fn device_count(&self) -> AtResult<i64> {
        Handle::SYSTEM.get_int("DeviceCount")
    }

    pub fn release(self, _: &NotWaiting) {
        let mut users = LIBRARY_USERS.lock();
        *users -= 1;
        if *users == 0 {
            let finalised = check(unsafe { ffi::AT_FinaliseLibrary() });
            #[cfg(test)]
            SDK_CALLS.lock().push(("AT_FinaliseLibrary", finalised));
            let _ = finalised;
        }
    }
}

/// What the SDK's feature callbacks leave for the port owner: one bit per
/// feature slot whose value changed, and a wake for the task that drains
/// them when the change came from an SDK thread.
pub struct FeatureSignals {
    pub changed: AtomicU64,
    pub wake: rt::CommandSender<()>,
}

struct CallbackContext {
    signals: Arc<FeatureSignals>,
    bit: u64,
}

unsafe extern "system" fn feature_changed(
    _hndl: AT_H,
    _feature: *const AT_WC,
    context: *mut c_void,
) -> c_int {
    // SAFETY: `context` is a `CallbackContext` the camera frees only after
    // unregistering its callback.
    let context = unsafe { &*(context as *const CallbackContext) };
    context
        .signals
        .changed
        .fetch_or(context.bit, Ordering::AcqRel);
    let _ = context.signals.wake.try_send(());
    ffi::AT_CALLBACK_SUCCESS
}

/// What `AT_RegisterFeatureCallback` was given, for its unregistration.
struct Registration {
    feature: Vec<AT_WC>,
    /// Freed only once its callback is unregistered.
    context: ManuallyDrop<Arc<CallbackContext>>,
}

impl Registration {
    fn context(&self) -> *mut c_void {
        Arc::as_ptr(&*self.context) as *mut c_void
    }
}

/// Devices whose AT_Open fails, and how.
#[cfg(test)]
pub static OPEN_REFUSED: Mutex<Vec<(i64, AtError)>> = Mutex::new(Vec::new());
#[cfg(test)]
pub static QUEUE_REFUSED: Mutex<Option<AtError>> = Mutex::new(None);
/// A feature whose callback registration fails, and how.
#[cfg(test)]
pub static REGISTER_REFUSED: Mutex<Option<(&'static str, AtError)>> = Mutex::new(None);
/// What every SerialNumber read returns instead of the device's own.
#[cfg(test)]
pub static SERIAL_READ: Mutex<Option<AtResult<&'static str>>> = Mutex::new(None);
/// Simulators, by serial number, that `auto` takes for real cameras.
#[cfg(test)]
pub static TAKEN_AS_REAL: Mutex<Vec<&'static str>> = Mutex::new(Vec::new());
/// A device, by serial number, whose CameraModel read fails, and how.
#[cfg(test)]
pub static MODEL_REFUSED: Mutex<Option<(&'static str, AtError)>> = Mutex::new(None);

fn at_open(index: i64) -> AtResult<Handle> {
    #[cfg(test)]
    if let Some(&(_, e)) = OPEN_REFUSED.lock().iter().find(|&&(i, _)| i == index) {
        return Err(e);
    }
    let mut h: AT_H = -1;
    let opened = check(unsafe { ffi::AT_Open(index as c_int, &mut h) });
    #[cfg(test)]
    SDK_CALLS.lock().push(("AT_Open", opened));
    opened.map(|()| Handle(h))
}

fn at_close(h: Handle) {
    let closed = check(unsafe { ffi::AT_Close(h.0) });
    #[cfg(test)]
    SDK_CALLS.lock().push(("AT_Close", closed));
    let _ = closed;
}

/// The device indices of this process's open cameras.
static HELD: Mutex<Vec<i64>> = Mutex::new(Vec::new());

/// The camera serial that opens the only device not a simulator.
const AUTO: &str = "auto";

/// The CameraModel of the SDK's two simulators, which it lists after any
/// real camera (SDK manual, 1.6.2, the listdevices example's output).
const SIMULATOR_MODEL: &str = "SIMCAM CMOS";

fn serial_number(h: Handle) -> AtResult<String> {
    #[cfg(test)]
    if let Some(read) = *SERIAL_READ.lock() {
        return read.map(str::to_owned);
    }
    h.get_string("SerialNumber")
}

/// Device `i` opened and its serial number read, or why not; one that
/// reports an empty serial number is not identified.
fn identify(i: i64) -> Result<(Handle, String), String> {
    let h = at_open(i).map_err(|e| format!("AT_Open: {e}"))?;
    // C compares an uninitialized buffer when this read fails.
    let why = match serial_number(h) {
        Ok(found) if !found.is_empty() => return Ok((h, found)),
        Ok(_) => "SerialNumber empty".to_string(),
        Err(e) => format!("SerialNumber: {e}"),
    };
    at_close(h);
    Err(why)
}

/// Whether an identified device is one of the SDK's simulators, or why that
/// cannot be told.
fn simulated(h: Handle) -> Result<bool, String> {
    let model = h
        .get_string("CameraModel")
        .map_err(|e| format!("CameraModel: {e}"))?;
    Ok(model == SIMULATOR_MODEL)
}

/// `simulated` under the test hooks for the device that reported `serial`.
#[cfg(test)]
fn simulated_in_test(h: Handle, serial: &str) -> Result<bool, String> {
    if let Some((refused, e)) = *MODEL_REFUSED.lock()
        && refused == serial
    {
        return Err(format!("CameraModel: {e}"));
    }
    Ok(simulated(h)? && !TAKEN_AS_REAL.lock().contains(&serial))
}

fn with_reasons(what: String, reasons: &[String]) -> String {
    if reasons.is_empty() {
        what
    } else {
        format!("{what} ({})", reasons.join("; "))
    }
}

/// A device the search opened, and the serial number it reported.
struct Device {
    index: i64,
    handle: Handle,
    serial: String,
}

/// The device whose serial number is `serial`, or whose index is `serial`,
/// of those `identify` identifies.
fn by_serial(serial: &str, devices: Range<i64>, held: &[i64]) -> Result<Device, String> {
    let mut reasons = Vec::new();
    for i in devices {
        if held.contains(&i) {
            reasons.push(format!("device {i}: open in this IOC"));
            continue;
        }
        match identify(i) {
            Ok((h, found)) if found == serial || serial == i.to_string() => {
                return Ok(Device {
                    index: i,
                    handle: h,
                    serial: found,
                });
            }
            Ok((h, _)) => at_close(h),
            Err(e) => reasons.push(format!("device {i}: {e}")),
        }
    }
    // C returns the last AT_Close status here, AT_SUCCESS, and goes on with
    // the closed handle as if connected.
    Err(with_reasons(format!("camera {serial} not found"), &reasons))
}

/// `auto`: the only device that is not a simulator, picked only when every
/// device not held here is identified, since one that is not may be a
/// camera too.
fn only_real(devices: Range<i64>, held: &[i64]) -> Result<Device, String> {
    let mut reasons = Vec::new();
    let mut unidentified = false;
    let mut real = Vec::new();
    for i in devices {
        if held.contains(&i) {
            reasons.push(format!("device {i}: open in this IOC"));
            continue;
        }
        let met = identify(i).and_then(|(h, found)| {
            #[cfg(not(test))]
            let told = simulated(h);
            #[cfg(test)]
            let told = simulated_in_test(h, &found);
            match told {
                Ok(simulated) => Ok((h, found, simulated)),
                Err(e) => {
                    at_close(h);
                    Err(e)
                }
            }
        });
        match met {
            Ok((h, found, true)) => {
                reasons.push(format!("device {i}: simulator {found} skipped"));
                at_close(h);
            }
            Ok((h, found, false)) => {
                reasons.push(format!("device {i}: camera {found}"));
                real.push(Device {
                    index: i,
                    handle: h,
                    serial: found,
                });
            }
            Err(e) => {
                unidentified = true;
                reasons.push(format!("device {i}: {e}"));
            }
        }
    }
    if !unidentified && real.len() <= 1 {
        return real
            .pop()
            .ok_or_else(|| with_reasons("no camera found".to_string(), &reasons));
    }
    for device in &real {
        at_close(device.handle);
    }
    let what = if unidentified {
        "not every device identified".to_string()
    } else {
        format!("{} cameras found", real.len())
    };
    Err(format!(
        "{what} ({}); choose one by its serial (andor3Config cameraSerial; CAMERA in st.cmd)",
        reasons.join("; ")
    ))
}

/// An open camera. Only `close` frees its buffers, undoes its callback
/// registrations, closes its handle and releases its library hold; dropped
/// unclosed, it leaks them.
pub struct Camera {
    library: Library,
    index: i64,
    handle: Handle,
    serial: String,
    registrations: Vec<Registration>,
    /// The frame buffers acquisitions queue on this camera, built from its
    /// handle.
    buffers: Option<BufferSet>,
}

impl Camera {
    /// C `connectCamera`: the device whose serial number is `serial`, or
    /// whose index is `serial` when it reports a serial number at all; with
    /// `auto` (not in C), the only device that is not a simulator. When none
    /// is, the SDK errors met on the way say why: the camera may be there
    /// but not open, held by another process. The hold is released when
    /// none is.
    pub fn open(library: Library, serial: &str, q: &NotWaiting) -> Result<Camera, String> {
        let found = Self::find(&library, serial);
        match found {
            Ok(Device {
                index,
                handle,
                serial,
            }) => Ok(Camera {
                library,
                index,
                handle,
                serial,
                registrations: Vec::new(),
                buffers: None,
            }),
            Err(e) => {
                library.release(q);
                Err(e)
            }
        }
    }

    /// The device found, held in `HELD` from here on. A device held here is
    /// passed over: C opens, reads and closes every device in turn, one
    /// another port of this process holds too, which the SDK then never
    /// fills.
    fn find(library: &Library, serial: &str) -> Result<Device, String> {
        let count = library
            .device_count()
            .map_err(|e| format!("unable to get device count ({e})"))?;
        // Held through the search, so two opens never take one device.
        let mut held = HELD.lock();
        #[cfg(not(test))]
        let devices = 0..count;
        // Unit tests search only the simulators, the last two devices, so a
        // camera attached to the host, free or held, changes nothing.
        #[cfg(test)]
        let devices = (count - 2).max(0)..count;
        let found = if serial == AUTO {
            only_real(devices, &held)
        } else {
            by_serial(serial, devices, &held)
        }?;
        held.push(found.index);
        Ok(found)
    }

    pub fn handle(&self) -> Handle {
        self.handle
    }

    /// The serial number the camera reported when it was found.
    pub fn serial(&self) -> &str {
        &self.serial
    }

    pub fn buffers(&self) -> Option<&BufferSet> {
        self.buffers.as_ref()
    }

    pub fn buffers_mut(&mut self) -> Option<&mut BufferSet> {
        self.buffers.as_mut()
    }

    /// `count` buffers of `len` bytes in place of the camera's own, which go
    /// first, flushed if queued; None when memory runs out.
    pub fn allocate_buffers(
        &mut self,
        count: usize,
        len: usize,
        q: &NotWaiting,
    ) -> Option<&mut BufferSet> {
        if let Some(set) = self.buffers.take() {
            set.release(q);
        }
        self.buffers = BufferSet::new(self.handle, count, len);
        self.buffers.as_mut()
    }

    /// AT_Flush, after which the SDK holds none of this camera's buffers.
    /// When it fails with buffers queued they are leaked, since the SDK may
    /// still write to them, and the next `allocate_buffers` makes new ones.
    pub fn flush(&mut self, q: &NotWaiting) -> AtResult<()> {
        let Some(set) = &mut self.buffers else {
            return self.handle.flush(q);
        };
        let flushed = set.flush(q);
        if flushed.is_err() && set.queued {
            self.buffers = None;
        }
        flushed
    }

    /// Have the SDK set `bit` in `signals` whenever `name` changes. The SDK
    /// calls back once from inside this call.
    pub fn register(
        &mut self,
        name: &str,
        signals: &Arc<FeatureSignals>,
        bit: u64,
    ) -> AtResult<()> {
        let registration = Registration {
            feature: wide(name),
            context: ManuallyDrop::new(Arc::new(CallbackContext {
                signals: signals.clone(),
                bit,
            })),
        };
        let status = unsafe {
            ffi::AT_RegisterFeatureCallback(
                self.handle.0,
                registration.feature.as_ptr(),
                feature_changed,
                registration.context(),
            )
        };
        self.registrations.push(registration);
        #[cfg(test)]
        if let Some((refused, e)) = *REGISTER_REFUSED.lock()
            && refused == name
        {
            return Err(e);
        }
        check(status)
    }

    /// Undo every registration, failed ones included; the first error. A
    /// context is freed once its callback is unregistered, and leaked when
    /// that failed, since the SDK may still call back with it.
    fn unregister_all(&mut self) -> AtResult<()> {
        let mut first = Ok(());
        for r in self.registrations.drain(..) {
            let status = check(unsafe {
                ffi::AT_UnregisterFeatureCallback(
                    self.handle.0,
                    r.feature.as_ptr(),
                    feature_changed,
                    r.context(),
                )
            });
            #[cfg(test)]
            SDK_CALLS
                .lock()
                .push(("AT_UnregisterFeatureCallback", status));
            if status.is_ok() {
                drop(ManuallyDrop::into_inner(r.context));
            }
            first = first.and(status);
        }
        first
    }

    pub fn close(mut self, q: &NotWaiting) {
        // Their flush needs the handle open.
        if let Some(set) = self.buffers.take() {
            set.release(q);
        }
        // The SDK promises no further callback after its unregistration
        // (SDK3 manual 3.1.9), not after AT_Close; C never unregisters.
        let _ = self.unregister_all();
        at_close(self.handle);
        HELD.lock().retain(|&i| i != self.index);
        self.library.release(q);
    }
}

/// One frame buffer, 8-byte aligned as `AT_QueueBuffer` requires.
struct FrameBuffer {
    ptr: NonNull<u8>,
    len: usize,
}

impl FrameBuffer {
    fn layout(len: usize) -> Layout {
        Layout::from_size_align(len.max(1), 8).expect("frame buffer layout")
    }

    fn new(len: usize) -> Option<FrameBuffer> {
        // SAFETY: the layout has a non-zero size.
        let ptr = NonNull::new(unsafe { std::alloc::alloc_zeroed(Self::layout(len)) })?;
        Some(FrameBuffer { ptr, len })
    }

    /// The SDK must not hold it.
    fn free(self) {
        #[cfg(test)]
        FREED.fetch_add(1, Ordering::AcqRel);
        // SAFETY: allocated in `new` with this layout.
        unsafe { std::alloc::dealloc(self.ptr.as_ptr(), Self::layout(self.len)) };
    }
}

/// Frame buffers freed, by any thread.
#[cfg(test)]
pub(crate) static FREED: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

/// The opens, commands, flushes, unregistrations, closes and library
/// finalisations made, with their results, from any thread.
#[cfg(test)]
pub(crate) static SDK_CALLS: Mutex<Vec<(&'static str, AtResult<()>)>> = Mutex::new(Vec::new());

/// What tests change or watch: the simulator cannot be unplugged and has no
/// CameraPresent, and the IOC's exit would end the test.
#[derive(Clone, Default)]
pub struct Seam {
    #[cfg(test)]
    pub faults: Arc<Faults>,
}

#[cfg(test)]
#[derive(Default)]
pub struct Faults {
    /// What CameraPresent reads.
    pub present: Mutex<Option<AtResult<bool>>>,
    /// CameraPresent calls back from inside its registration, as a real
    /// camera's does.
    pub present_registered: AtomicBool,
    /// What AccumulateCount reads; the simulator has none.
    pub accumulate_count: Mutex<Option<i64>>,
    /// What CameraAcquiring reads. The simulator reads true while it runs
    /// but false right after AcquisitionStart, where the driver reads it,
    /// and never calls it back, so its Status stays Idle through a run.
    pub acquiring: Mutex<Option<AtResult<bool>>>,
    /// The status of the IOC exit the driver asked for.
    pub exit: Mutex<Option<i32>>,
    /// The exit waits for this, so a test can look at the port, which the
    /// exit callbacks stop, first.
    pub exit_released: AtomicBool,
    /// The exit callbacks have run.
    pub exited: AtomicBool,
    /// The error lines the driver traced on its port; a failed write's line
    /// goes through the request's asyn user and is not here.
    pub traced: Mutex<Vec<String>>,
}

impl Seam {
    pub fn acquiring(&self, handle: Handle) -> AtResult<bool> {
        #[cfg(test)]
        if let Some(acquiring) = *self.faults.acquiring.lock() {
            return acquiring;
        }
        handle.get_bool("CameraAcquiring")
    }

    pub fn accumulate_count(&self, handle: Handle) -> AtResult<i64> {
        #[cfg(test)]
        if let Some(n) = *self.faults.accumulate_count.lock() {
            return Ok(n);
        }
        handle.get_int("AccumulateCount")
    }

    pub fn present(&self, handle: Handle) -> AtResult<bool> {
        #[cfg(test)]
        if let Some(present) = *self.faults.present.lock() {
            return present;
        }
        handle.get_bool("CameraPresent")
    }

    /// The IOC's exit, from a thread of its own: the exit callbacks join
    /// this driver's tasks and call into its port, so none of their threads
    /// can run them. Nothing when an exit is already under way, andor3's or
    /// the process's: that one ends the process.
    pub fn exit(&self, status: i32) {
        if !crate::exit::claim() {
            return;
        }
        #[cfg(test)]
        let faults = {
            *self.faults.exit.lock() = Some(status);
            self.faults.clone()
        };
        let exit = move || {
            #[cfg(not(test))]
            epics_libcom_rs::runtime::exit::exit(status);
            #[cfg(test)]
            {
                while !faults.exit_released.load(Ordering::Acquire) {
                    std::thread::sleep(std::time::Duration::from_millis(2));
                }
                epics_libcom_rs::runtime::exit::call_at_exits();
                faults.exited.store(true, Ordering::Release);
            }
        };
        let spawned = std::thread::Builder::new()
            .name("andor3-exit".into())
            .spawn(exit);
        // No thread to run the exit callbacks on: end the process without
        // them.
        if spawned.is_err() {
            std::process::exit(status);
        }
    }
}

/// The buffers acquisitions queue on one camera. Only `release` frees them,
/// after a flush took back every one queued; dropped unreleased, or when
/// that flush fails, they leak, since the SDK may still write to them.
pub struct BufferSet {
    handle: Handle,
    buffers: Vec<FrameBuffer>,
    /// A buffer was queued since the last successful flush.
    queued: bool,
    /// Buffers queued, and not returned by AT_WaitBuffer, since then.
    waiting: usize,
}

// SAFETY: the set owns its allocations; the SDK touches a buffer only while it
// is queued, and the owner reads one only after AT_WaitBuffer returned it.
unsafe impl Send for BufferSet {}
unsafe impl Sync for BufferSet {}

impl BufferSet {
    fn new(handle: Handle, count: usize, len: usize) -> Option<BufferSet> {
        let mut set = BufferSet {
            handle,
            buffers: Vec::with_capacity(count),
            queued: false,
            waiting: 0,
        };
        for _ in 0..count {
            match FrameBuffer::new(len) {
                Some(b) => set.buffers.push(b),
                None => {
                    set.free();
                    return None;
                }
            }
        }
        Some(set)
    }

    fn release(mut self, q: &NotWaiting) {
        if !self.queued || self.flush(q).is_ok() {
            self.free();
        }
    }

    /// None of them queued.
    fn free(self) {
        self.buffers.into_iter().for_each(FrameBuffer::free);
    }

    pub fn len_each(&self) -> usize {
        self.buffers.first().map_or(0, |b| b.len)
    }

    /// Queue buffer `i`; the SDK owns it until AT_WaitBuffer returns it or
    /// AT_Flush drops it.
    pub fn queue(&mut self, i: usize, _: &NotWaiting) -> AtResult<()> {
        self.queued = true;
        #[cfg(test)]
        if let Some(e) = *QUEUE_REFUSED.lock() {
            return Err(e);
        }
        let b = &self.buffers[i];
        check(unsafe { ffi::AT_QueueBuffer(self.handle.0, b.ptr.as_ptr(), b.len as c_int) })?;
        self.waiting += 1;
        Ok(())
    }

    fn flush(&mut self, q: &NotWaiting) -> AtResult<()> {
        self.handle.flush(q)?;
        self.queued = false;
        self.waiting = 0;
        Ok(())
    }

    /// Buffers the camera has to fill.
    pub fn waiting(&self) -> usize {
        self.waiting
    }

    pub fn count(&self) -> usize {
        self.buffers.len()
    }

    /// The buffer AT_WaitBuffer returned at `addr`, if it is one of these.
    pub fn returned(&mut self, addr: usize) -> Option<usize> {
        let i = self
            .buffers
            .iter()
            .position(|b| b.ptr.as_ptr() as usize == addr)?;
        self.waiting = self.waiting.saturating_sub(1);
        Some(i)
    }

    /// # Safety
    /// The SDK must not hold the buffer: AT_WaitBuffer returned it and it has
    /// not been queued since.
    pub unsafe fn bytes(&self, i: usize) -> &[u8] {
        let b = &self.buffers[i];
        unsafe { std::slice::from_raw_parts(b.ptr.as_ptr(), b.len) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::support::SIMCAM;

    fn open(serial: &str) -> Result<Camera, String> {
        Camera::open(Library::acquire().unwrap(), serial, &NotWaiting::alone())
    }

    fn device_count() -> i64 {
        let library = Library::acquire().unwrap();
        let count = library.device_count().unwrap();
        library.release(&NotWaiting::alone());
        count
    }

    #[test]
    fn only_the_first_exit_in_the_process_starts_and_later_ones_wait() {
        let (first, second) = (Seam::default(), Seam::default());
        first.exit(1);
        second.exit(1);
        assert_eq!(*first.faults.exit.lock(), Some(1));
        assert_eq!(*second.faults.exit.lock(), None);
        let config = std::thread::spawn(|| crate::exit_ioc(1));
        std::thread::sleep(std::time::Duration::from_millis(200));
        assert!(
            !config.is_finished(),
            "andor3Config's exit waits for the first"
        );
    }

    #[test]
    fn a_camera_that_does_not_open_is_reported_with_the_sdk_error() {
        // The simulators are the last two devices, after any real camera.
        let count = device_count();
        OPEN_REFUSED
            .lock()
            .extend([(count - 2, AtError(38)), (count - 1, AtError(38))]);
        let error = open("VSC-12345").err().unwrap();
        assert!(error.starts_with("camera VSC-12345 not found ("), "{error}");
        for i in [count - 2, count - 1] {
            let entry = format!("device {i}: AT_Open: AT_ERR_DEVICEINUSE (38)");
            assert!(error.contains(&entry), "{error}");
        }
    }

    #[test]
    fn a_camera_whose_serial_number_is_unread_is_reported_with_the_sdk_error() {
        let count = device_count();
        *SERIAL_READ.lock() = Some(Err(AtError(18)));
        SDK_CALLS.lock().clear();
        let error = open("VSC-12345").err().unwrap();
        assert!(error.starts_with("camera VSC-12345 not found ("), "{error}");
        for i in [count - 2, count - 1] {
            let entry = format!("device {i}: SerialNumber: AT_ERR_STRINGNOTAVAILABLE (18)");
            assert!(error.contains(&entry), "{error}");
        }
        assert_eq!(devices_left_open(), 0);
    }

    #[test]
    fn a_camera_not_found_leaves_no_device_open_and_the_library_released() {
        SDK_CALLS.lock().clear();
        let error = open("VSC-12345").err().unwrap();
        assert!(error.starts_with("camera VSC-12345 not found"), "{error}");
        assert_eq!(devices_left_open(), 0);
        assert!(library_finalised());
    }

    #[test]
    fn a_camera_is_found_by_its_index_too() {
        let last = device_count() - 1;
        SDK_CALLS.lock().clear();
        let camera = open(&last.to_string()).unwrap();
        assert_eq!(
            camera.serial(),
            "SFT-1001",
            "the second simulator, the last device"
        );
        assert_eq!(devices_left_open(), 1, "the devices passed over closed");
    }

    #[test]
    fn an_empty_serial_matches_no_device_that_reports_none() {
        let count = device_count();
        *SERIAL_READ.lock() = Some(Ok(""));
        SDK_CALLS.lock().clear();
        assert_eq!(
            open("").err().unwrap(),
            format!(
                "camera  not found (device {}: SerialNumber empty; device {}: SerialNumber empty)",
                count - 2,
                count - 1
            )
        );
        assert_eq!(devices_left_open(), 0);
        assert!(HELD.lock().is_empty());
        assert!(library_finalised());
    }

    #[test]
    fn an_index_matches_no_device_that_reports_no_serial() {
        let last = device_count() - 1;
        *SERIAL_READ.lock() = Some(Ok(""));
        SDK_CALLS.lock().clear();
        let error = open(&last.to_string()).err().unwrap();
        assert!(
            error.starts_with(&format!("camera {last} not found (")),
            "{error}"
        );
        assert!(
            error.contains(&format!("device {last}: SerialNumber empty")),
            "{error}"
        );
        assert_eq!(devices_left_open(), 0);
        assert!(HELD.lock().is_empty());
        assert!(library_finalised());
    }

    #[test]
    fn auto_refuses_while_a_device_reports_no_serial() {
        let count = device_count();
        *SERIAL_READ.lock() = Some(Ok(""));
        SDK_CALLS.lock().clear();
        let error = open(AUTO).err().unwrap();
        assert!(
            error.starts_with("not every device identified ("),
            "{error}"
        );
        for i in [count - 2, count - 1] {
            let entry = format!("device {i}: SerialNumber empty");
            assert!(error.contains(&entry), "{error}");
        }
        assert_eq!(devices_left_open(), 0);
        assert!(library_finalised());
    }

    #[test]
    fn auto_passes_over_the_simulators_and_finds_no_camera() {
        let count = device_count();
        SDK_CALLS.lock().clear();
        let error = open(AUTO).err().unwrap();
        assert!(error.starts_with("no camera found ("), "{error}");
        for (i, serial) in [(count - 2, "SFT-1000"), (count - 1, "SFT-1001")] {
            let entry = format!("device {i}: simulator {serial} skipped");
            assert!(error.contains(&entry), "{error}");
        }
        assert_eq!(devices_left_open(), 0);
        assert!(HELD.lock().is_empty());
        assert!(library_finalised());
    }

    #[test]
    fn auto_opens_the_only_real_camera() {
        let last = device_count() - 1;
        TAKEN_AS_REAL.lock().push("SFT-1001");
        SDK_CALLS.lock().clear();
        let camera = open(AUTO).unwrap();
        assert_eq!(camera.serial(), "SFT-1001");
        assert_eq!(devices_left_open(), 1, "the simulator passed over closed");
        assert_eq!(*HELD.lock(), [last]);
        camera.close(&NotWaiting::alone());
    }

    #[test]
    fn auto_with_two_real_cameras_opens_neither() {
        let count = device_count();
        TAKEN_AS_REAL.lock().extend(["SFT-1000", "SFT-1001"]);
        SDK_CALLS.lock().clear();
        let error = open(AUTO).err().unwrap();
        assert_eq!(
            error,
            format!(
                "2 cameras found (device {}: camera SFT-1000; device {}: camera SFT-1001); \
                 choose one by its serial (andor3Config cameraSerial; CAMERA in st.cmd)",
                count - 2,
                count - 1
            )
        );
        assert_eq!(devices_left_open(), 0);
        assert!(HELD.lock().is_empty());
        assert!(library_finalised());
    }

    #[test]
    fn auto_passes_over_a_camera_this_ioc_holds() {
        let count = device_count();
        TAKEN_AS_REAL.lock().push("SFT-1001");
        let held = open("SFT-1001").unwrap();
        SDK_CALLS.lock().clear();
        let error = open(AUTO).err().unwrap();
        assert_eq!(
            error,
            format!(
                "no camera found (device {}: simulator SFT-1000 skipped; device {}: open in this IOC)",
                count - 2,
                count - 1
            )
        );
        let opens = SDK_CALLS
            .lock()
            .iter()
            .filter(|(c, _)| *c == "AT_Open")
            .count();
        assert_eq!(opens, 1, "the held camera not opened again");
        assert_eq!(devices_left_open(), 0);
        held.close(&NotWaiting::alone());
    }

    /// The first simulator unidentified as `reason`, the second taken for
    /// a real camera: auto refuses and closes both.
    fn assert_auto_refuses_with_one_unidentified(reason: &str) {
        let count = device_count();
        TAKEN_AS_REAL.lock().push("SFT-1001");
        SDK_CALLS.lock().clear();
        let error = open(AUTO).err().unwrap();
        assert_eq!(
            error,
            format!(
                "not every device identified (device {}: {reason}; device {}: camera SFT-1001); \
                 choose one by its serial (andor3Config cameraSerial; CAMERA in st.cmd)",
                count - 2,
                count - 1
            )
        );
        assert_eq!(devices_left_open(), 0);
        assert!(HELD.lock().is_empty());
        assert!(library_finalised());
    }

    #[test]
    fn auto_refuses_while_a_device_fails_its_model_read() {
        *MODEL_REFUSED.lock() = Some(("SFT-1000", AtError(2)));
        assert_auto_refuses_with_one_unidentified("CameraModel: AT_ERR_NOTIMPLEMENTED (2)");
    }

    #[test]
    fn auto_refuses_while_a_device_fails_to_open() {
        let first = device_count() - 2;
        OPEN_REFUSED.lock().push((first, AtError(38)));
        assert_auto_refuses_with_one_unidentified("AT_Open: AT_ERR_DEVICEINUSE (38)");
    }

    #[test]
    fn a_feature_name_round_trips_through_its_wide_form() {
        let w = wide("AOIWidth");
        assert_eq!(w.last(), Some(&0));
        assert_eq!(narrow(&w), "AOIWidth");
    }

    #[test]
    fn an_error_names_its_code() {
        assert_eq!(AtError(100).to_string(), "AT_ERR_HARDWARE_OVERFLOW (100)");
        assert_eq!(AtError(13), AtError::TIMEDOUT);
    }

    #[test]
    fn no_callback_comes_after_the_registrations_are_undone() {
        let mut camera = open(SIMCAM).unwrap();
        let (wake, _woken) = rt::command_channel(1);
        let signals = Arc::new(FeatureSignals {
            changed: AtomicU64::new(0),
            wake,
        });
        camera.register("ExposureTime", &signals, 1).unwrap();
        camera.register("FrameRate", &signals, 2).unwrap();
        let context = Arc::downgrade(&camera.registrations[0].context);
        let h = camera.handle();
        signals.changed.store(0, Ordering::Release);
        h.set_float("ExposureTime", 0.02).unwrap();
        assert_ne!(signals.changed.swap(0, Ordering::AcqRel) & 1, 0);

        assert_eq!(camera.unregister_all(), Ok(()));
        h.set_float("ExposureTime", 0.03).unwrap();
        assert_eq!(signals.changed.load(Ordering::Acquire), 0);
        assert!(context.upgrade().is_none(), "freed once unregistered");
    }

    #[test]
    fn a_context_whose_unregistration_failed_is_never_freed() {
        let mut camera = open(SIMCAM).unwrap();
        let (wake, _woken) = rt::command_channel(1);
        let signals = Arc::new(FeatureSignals {
            changed: AtomicU64::new(0),
            wake,
        });
        camera.register("ExposureTime", &signals, 1).unwrap();
        let context = Arc::downgrade(&camera.registrations[0].context);
        // A handle the SDK no longer knows refuses the unregistration.
        unsafe { ffi::AT_Close(camera.handle.0) };
        camera.close(&NotWaiting::alone());
        assert!(context.upgrade().is_some(), "leaked");
    }

    #[test]
    fn a_refused_registration_is_unregistered_at_close_too() {
        let mut camera = open(SIMCAM).unwrap();
        let (wake, _woken) = rt::command_channel(1);
        let signals = Arc::new(FeatureSignals {
            changed: AtomicU64::new(0),
            wake,
        });
        *REGISTER_REFUSED.lock() = Some(("ExposureTime", AtError(2)));
        assert_eq!(
            camera.register("ExposureTime", &signals, 1),
            Err(AtError(2))
        );
        let context = Arc::downgrade(&camera.registrations[0].context);
        SDK_CALLS.lock().clear();
        camera.close(&NotWaiting::alone());
        let unregistered = SDK_CALLS
            .lock()
            .iter()
            .filter(|&&(c, _)| c == "AT_UnregisterFeatureCallback")
            .count();
        assert_eq!(unregistered, 1);
        assert!(context.upgrade().is_none(), "freed once unregistered");
    }

    #[test]
    fn a_camera_unregisters_its_callbacks_before_it_closes() {
        let mut camera = open(SIMCAM).unwrap();
        let (wake, _woken) = rt::command_channel(1);
        let signals = Arc::new(FeatureSignals {
            changed: AtomicU64::new(0),
            wake,
        });
        camera.register("ExposureTime", &signals, 1).unwrap();
        camera.register("FrameRate", &signals, 2).unwrap();
        let context = Arc::downgrade(&camera.registrations[0].context);
        SDK_CALLS.lock().clear();
        camera.close(&NotWaiting::alone());
        let unregistered = ("AT_UnregisterFeatureCallback", Ok(()));
        assert!(library_finalised(), "its library hold released");
        assert_eq!(
            std::mem::take(&mut *SDK_CALLS.lock()),
            [
                unregistered,
                unregistered,
                ("AT_Close", Ok(())),
                ("AT_FinaliseLibrary", Ok(()))
            ]
        );
        assert!(
            context.upgrade().is_none(),
            "a context whose unregistration succeeded is freed"
        );
    }

    #[test]
    fn a_buffer_is_found_by_its_start_address() {
        let mut set = BufferSet::new(Handle(-1), 3, 13).unwrap();
        assert_eq!(set.count(), 3);
        let addr = set.buffers[2].ptr.as_ptr() as usize;
        assert_eq!(set.returned(addr), Some(2));
        assert_eq!(set.returned(addr + 1), None);
        let freed = FREED.load(Ordering::Acquire);
        set.release(&NotWaiting::alone());
        assert_eq!(
            FREED.load(Ordering::Acquire) - freed,
            3,
            "never queued, so freed unflushed"
        );
    }

    fn frame_size(camera: &Camera) -> usize {
        camera.handle().get_int("ImageSizeBytes").unwrap() as usize
    }

    fn queue_all(set: &mut BufferSet) {
        let q = NotWaiting::alone();
        for i in 0..set.count() {
            set.queue(i, &q).unwrap();
        }
    }

    #[test]
    fn a_search_leaves_the_cameras_of_this_process_alone() {
        let q = NotWaiting::alone();
        // A simulator closed, then reopened after the library was finalised,
        // is not found.
        let _kept = Library::acquire().unwrap();
        let mut held = open("SFT-1001").unwrap();
        let size = frame_size(&held);
        queue_all(held.allocate_buffers(2, size, &q).unwrap());
        SDK_CALLS.lock().clear();
        let error = open("SFT-1001").err().unwrap();
        assert!(error.starts_with("camera SFT-1001 not found ("), "{error}");
        let last = device_count() - 1;
        let entry = format!("device {last}: open in this IOC");
        assert!(error.contains(&entry), "{error}");
        assert_eq!(devices_left_open(), 0);
        held.handle().start(&q).unwrap();
        assert!(held.handle().wait_buffer(2000).is_ok(), "frames still come");
        held.handle().stop(&q).unwrap();
        held.close(&q);
        assert!(open("SFT-1001").is_ok(), "a closed camera is free again");
    }

    #[test]
    fn a_camera_frees_its_queued_buffers_before_it_closes() {
        let mut camera = open(SIMCAM).unwrap();
        let size = frame_size(&camera);
        queue_all(
            camera
                .allocate_buffers(2, size, &NotWaiting::alone())
                .unwrap(),
        );
        let q = NotWaiting::alone();
        camera.handle().start(&q).unwrap();
        camera.handle().wait_buffer(2000).unwrap();
        camera.handle().stop(&q).unwrap();
        let freed = FREED.load(Ordering::Acquire);
        camera.close(&q);
        assert_eq!(FREED.load(Ordering::Acquire) - freed, 2);
    }

    #[test]
    fn a_camera_whose_flush_fails_leaks_its_buffers_and_keeps_none() {
        let mut camera = open(SIMCAM).unwrap();
        let size = frame_size(&camera);
        queue_all(
            camera
                .allocate_buffers(2, size, &NotWaiting::alone())
                .unwrap(),
        );
        unsafe { ffi::AT_Close(camera.handle().0) };
        let freed = FREED.load(Ordering::Acquire);
        assert!(camera.flush(&NotWaiting::alone()).is_err());
        assert!(camera.buffers().is_none());
        assert_eq!(FREED.load(Ordering::Acquire), freed);
    }

    #[test]
    fn a_camera_whose_flush_fails_with_nothing_queued_keeps_its_buffers() {
        let mut camera = open(SIMCAM).unwrap();
        let size = frame_size(&camera);
        camera
            .allocate_buffers(2, size, &NotWaiting::alone())
            .unwrap();
        unsafe { ffi::AT_Close(camera.handle().0) };
        assert!(camera.flush(&NotWaiting::alone()).is_err());
        assert_eq!(camera.buffers().map(BufferSet::count), Some(2));
        let freed = FREED.load(Ordering::Acquire);
        camera.buffers.take().unwrap().release(&NotWaiting::alone());
        assert_eq!(FREED.load(Ordering::Acquire) - freed, 2);
    }

    #[test]
    fn queued_buffers_whose_flush_fails_are_never_freed() {
        let camera = open(SIMCAM).unwrap();
        let mut set = BufferSet::new(camera.handle(), 2, frame_size(&camera)).unwrap();
        queue_all(&mut set);
        unsafe { ffi::AT_Close(camera.handle().0) };
        let freed = FREED.load(Ordering::Acquire);
        set.release(&NotWaiting::alone());
        assert_eq!(FREED.load(Ordering::Acquire), freed);
    }

    #[test]
    fn a_buffer_the_sdk_refuses_is_not_waiting() {
        let library = Library::acquire().unwrap();
        let mut set = BufferSet::new(Handle(-1), 2, 16).unwrap();
        assert!(set.queue(0, &NotWaiting::alone()).is_err());
        assert_eq!(set.waiting(), 0);
        library.release(&NotWaiting::alone());
    }

    #[test]
    fn a_camera_dropped_unclosed_leaves_the_sdk_alone() {
        let mut camera = open(SIMCAM).unwrap();
        let (wake, _woken) = rt::command_channel(1);
        let signals = Arc::new(FeatureSignals {
            changed: AtomicU64::new(0),
            wake,
        });
        camera.register("ExposureTime", &signals, 1).unwrap();
        let context = Arc::downgrade(&camera.registrations[0].context);
        let size = frame_size(&camera);
        queue_all(
            camera
                .allocate_buffers(2, size, &NotWaiting::alone())
                .unwrap(),
        );
        SDK_CALLS.lock().clear();
        let freed = FREED.load(Ordering::Acquire);
        drop(camera);
        assert_eq!(*SDK_CALLS.lock(), []);
        assert_eq!(FREED.load(Ordering::Acquire), freed);
        assert!(context.upgrade().is_some());
        assert!(library_held());
    }
}
